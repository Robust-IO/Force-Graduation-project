"""Return the FR5 via ServoJ to the lab start pose, then close the EPG40 until contact or full closure. Default: calculate and check only."""
import argparse
from collections import deque
from contextlib import closing
import http.client
import json
import math
from pathlib import Path
import signal
import struct
import threading
from time import monotonic, sleep
import xmlrpc.client

from internal import gripper
from internal.servo_joint import JointPath, MAX_JOINT_STEP, wrap
from internal.fr5 import IP, read_packet, decode
from internal.feedback_stream import feedback_socket
from internal.relative_control import feedback, preflight, call, run_gripper, ready_gripper
from internal.servo_control import PERIOD, FEEDBACK_TIMEOUT, PROGRESS_WINDOW, clamp_length, tracking_gap

START = Path(__file__).resolve().parent / "internal/start_pose.json"


MAX_SPEED = 25.0       # mm/s
MAX_ANGULAR = 5.0      # degrees/s


def difference(a, b):
    return (a - b + 180) % 360 - 180


def angle_error(a, b):
    return math.hypot(*(difference(x, y) for x, y in zip(a[3:], b[3:])))


def vector(values):
    if len(values) != 6 or not all(type(x) in (int, float) and math.isfinite(x) for x in values):
        raise ValueError("无效的六维数据")
    return tuple(values)


def snapshot(stream):
    pose, count = preflight(stream, base_pose=True)
    packet = read_packet(stream)
    frame, (q, tcp, raw, _), active = decode(packet)
    if (frame == count or not feedback(packet)[1] or struct.unpack_from("<ii",packet,432) != (0,0)
            or math.dist(pose[:3], tcp[:3]) > 0.05
            or angle_error(pose, tcp) > 0.05 or not active or not any(raw)):
        raise RuntimeError("状态不稳定或力反馈不可用")
    return tcp, q, raw, frame


def read_start():
    with feedback_socket(IP) as sock, sock.makefile("rb") as stream:
        return snapshot(stream)


def continuous_target(start, goal, *, tilt_return=False):
    # The controller may flip +180 to -180 between planning and rechecking.
    tilt = tuple(math.copysign(180., x) if abs(y) == 180 else y
                 for x, y in zip(start[3:5], goal[3:5]))
    roll, pitch = tilt
    if abs(pitch) > 180 or abs(pitch-start[4]) > 180:
        raise ValueError("Ry 跨越欧拉角边界")
    # The repeatability check can return to a taught tilt on either side of ±180°.
    # Keep the default reset/set-start tolerance unchanged.
    if abs(roll) > 180 or abs(roll-start[3]) > 180:
        window = 30. if tilt_return else .3
        if abs(wrap(start[3]-180)) > window or abs(wrap(roll-180)) > window:
            raise ValueError("Rx 跨越欧拉角边界")
        roll = start[3] + difference(roll, start[3])
    # Keep yaw continuous until the IK query, including on the return across ±180°.
    return (*goal[:3], roll, pitch, start[5] + difference(goal[5], start[5]))


def motion_time(start, target):
    distance = math.dist(start[:3], target[:3])
    # Sum bounds the rotation rate even when the Euler axes are not orthogonal.
    turn = sum(abs(a-b) for a, b in zip(start[3:], target[3:]))
    # Cubic smoothstep has peak slope 1.5 and peak second derivative 6.
    return max(.8, 1.5*distance/MAX_SPEED, 1.5*turn/MAX_ANGULAR,
               math.sqrt(6*distance/50), math.sqrt(6*turn/10))


def solve_path(start, joints, goal, robot, *, tilt_return=False):
    goal = vector(goal)
    target = continuous_target(start, goal, tilt_return=tilt_return)
    distance, angle = math.dist(start[:3], target[:3]), angle_error(start, target)
    version = robot.GetSoftwareVersion()
    if version[:3] != [0, 'FR5-V1-002(V6.0)', 'v3.9.3']:
        raise RuntimeError(f"控制器型号或版本不匹配 {version}")
    code, *limits = robot.GetJointSoftLimitDeg(1)
    if code or len(limits) != 12 or not all(map(math.isfinite, limits)):
        raise RuntimeError("无法确认关节软限位")
    n = max(1, math.ceil(distance), math.ceil(angle / .15))
    q = joints
    duration = motion_time(start, target)
    for i in range(1, n+1):
        point = [a + (b-a)*i/n for a,b in zip(start,target)]
        if abs(point[3]) > 180:
            point[3] = wrap(point[3])
        point[5] = wrap(point[5])
        code, *solution = robot.GetInverseKinRef(0, point, list(q))
        if code:
            raise RuntimeError(f"路径逆解失败 {code}")
        solution = vector(solution)
        if any(abs(x-y) > 1 or not limits[2*k]+3 < x < limits[2*k+1]-3
               for k,(x,y) in enumerate(zip(solution,q))):
            raise RuntimeError("逆解跳变或接近关节限位")
        # Budget for the steepest joint slope and the peak of the cubic ramp.
        joint_step = max(abs(x-y) for x,y in zip(solution,q))
        duration = max(duration, 1.5 * joint_step * n * PERIOD / MAX_JOINT_STEP)
        q = solution
        code, *fk = robot.GetForwardKin(list(q))
        if code or math.dist(vector(fk)[:3],point[:3]) > .05 or angle_error(fk,point) > .05:
            raise RuntimeError("正解回算与目标不一致")
    return target, duration, q


def plan(start, joints, goal, reference, robot, *, tilt_return=False):
    reference = vector(reference)
    target, duration, q = solve_path(start, joints, goal, robot, tilt_return=tilt_return)
    if max(abs(a-b) for a,b in zip(q,reference)) > .1:
        raise RuntimeError("逆解与记录的关节构型不符")
    return target, duration


def check_sample(packet, target, raw, count, previous=None):
    pose, idle = feedback(packet, moving=True)
    current, (_, _, force, _), active = decode(packet)
    if current == count or struct.unpack_from("<ii", packet, 432) != (0,0):
        raise RuntimeError("反馈重复或坐标系变化")
    if not active or not any(force) or math.dist(force[:3],raw[:3]) > 4 or math.dist(force[3:],raw[3:]) > .4:
        raise RuntimeError(f"力反馈异常或负载变化 {force}")
    # Allow only measured progress to account for feedback latency at higher speeds.
    previous = pose if previous is None else previous
    progress = clamp_length(tuple(x-y for x,y in zip(pose[:3], previous[:3])), MAX_SPEED*.1)
    rotation = clamp_length(tuple(difference(x,y) for x,y in zip(pose[3:], previous[3:])), MAX_ANGULAR*.1)
    remaining = tuple(difference(x,y) for x,y in zip(target[3:], pose[3:]))
    if (tracking_gap(target[:3], pose[:3], progress) > .5
            or tracking_gap(remaining, (0.,0.,0.), rotation) > .35):
        raise RuntimeError(f"轨迹偏差超限 {pose}")
    return pose, idle, current


def verify_unchanged(initial, current):
    start, joints, raw, _ = current
    if (math.dist(initial[0][:3], start[:3]) > .05 or angle_error(initial[0], start) > .05
            or math.dist(initial[1], joints) > .1 or math.dist(initial[2][:3], raw[:3]) > 1):
        raise RuntimeError("预检后机器人或负载变化，请重新检查")


def cubic_point(start, target, t):
    return tuple(a + (b-a)*t*t*(3-2*t) for a,b in zip(start,target))


def execute(initial, target, duration, *, tilt_return=False, prepared=None):
    with feedback_socket(IP) as sock, sock.makefile("rb") as stream, \
            closing(http.client.HTTPConnection(IP, 20003, timeout=.1)) as conn:
        sock.settimeout(FEEDBACK_TIMEOUT)
        start, joints, raw, count = snapshot(stream)
        verify_unchanged(initial, (start, joints, raw, count))
        target = continuous_target(start, target, tilt_return=tilt_return)
        duration = max(duration, motion_time(start, target))
        path = JointPath(conn, start, joints)
        if prepared is not None:
            if prepared.limits != path.limits or len(prepared.steps) < 2:
                raise RuntimeError("预计算后控制器软限位变化或轨迹为空")
            first, first_q = prepared.steps[0]
            last, _ = prepared.steps[-1]
            if (math.dist(first[:3], start[:3]) > .05 or angle_error(first, start) > .05
                    or math.dist(last[:3], target[:3]) > 1e-6 or angle_error(last, target) > 1e-6):
                raise RuntimeError("预计算轨迹的起止位姿与当前任务不一致")
            path.check_next(vector(first_q), .03)
        command = start
        stopped = threading.Event()
        finished = threading.Event()
        error = None
        latest = monotonic()
        end = None
        peak = 0.
        pose = start

        def observe():
            nonlocal error, latest, peak, count, pose
            stable = []
            history = deque([(latest, start)])
            try:
                while not stopped.is_set():
                    packet = read_packet(stream)
                    now = monotonic()
                    if now - latest > FEEDBACK_TIMEOUT:
                        raise TimeoutError("反馈超时")
                    while len(history) > 1 and now - history[0][0] > PROGRESS_WINDOW:
                        history.popleft()
                    pose, idle, count = check_sample(packet, command, raw, count, history[0][1])
                    history.append((now, pose))
                    path.check_joints(struct.unpack_from("<6d", packet, 16))
                    peak = max(peak, math.dist(pose[:3], command[:3]))
                    latest = now
                    if end is not None and now > end:
                        if idle and math.dist(pose[:3],target[:3]) <= .08 and angle_error(pose,target) < .03:
                            stable.append(pose)
                            stable = stable[-15:]
                            if len(stable) == 15 and all(math.dist(p[:3], pose[:3]) < .015 and
                                                         angle_error(p,pose) < .01 for p in stable):
                                return
                        else:
                            stable.clear()
            except Exception as exc:
                error = exc
            finally:
                finished.set()

        def guard():
            if error:
                raise error
            if monotonic() - latest > FEEDBACK_TIMEOUT:
                raise TimeoutError("反馈失效")

        worker = threading.Thread(target=observe)
        worker.start()
        try:
            guard()
            try:
                call(conn, "ServoMoveStart")
                ticks = math.ceil(duration / PERIOD) if prepared is None else len(prepared.steps) - 1
                due = monotonic()
                for i in range(ticks + 1):
                    sleep(max(0, due - monotonic()))
                    guard()
                    now = monotonic()
                    if now - due > 2 * PERIOD:
                        raise TimeoutError("伺服周期超时")
                    if prepared is None:
                        command = cubic_point(start, target, i/ticks)
                        path.send(command, PERIOD, guard)
                    else:
                        command, q = prepared.steps[i]
                        path.send_verified(q, PERIOD, guard, due + PERIOD)
                    due = now + PERIOD
            except BaseException:
                conn.close()
                raise
            finally:
                try:
                    call(conn, "ServoMoveEnd")
                except Exception as exc:
                    raise RuntimeError(f"无法确认伺服结束，立即检查设备！{exc}") from exc
            end = monotonic()
            if not finished.wait(1.5):
                raise TimeoutError(f"未确认收敛，末帧 {pose}")
            guard()
            print(f"确认静止，最大位置跟踪差 {peak:.4f} mm，末帧 {pose}")
        finally:
            stopped.set()
            worker.join()


def move_to_target(initial, target, duration):
    if math.dist(initial[0][:3],target[:3]) < .02 and angle_error(initial[0],target) < .01:
        print("已在起点容差内")
    else:
        execute(initial, target, duration)


def reset_live(initial, target, duration, *, fixed_tool=False):
    # Fail before moving if the gripper is unavailable. Never enable or home it here.
    with gripper.connect() as port:
        ready_gripper(port)
    move_to_target(initial, target, duration)
    with gripper.connect() as port:
        state = ready_gripper(port)
        pose, _, _, _ = read_start()
        if math.dist(pose[:3],target[:3]) > .08 or angle_error(pose,target) > .03:
            raise RuntimeError("机械臂未保持在起点，未发送夹爪指令")
        if fixed_tool:
            print("固定夹具模式，已确认到位，未发送夹爪运动指令")
            return
        # gOBJ=2 means closing contact. Do not squeeze again after contact.
        if state.status >> 6 != 2 and state.position != 255:
            state = run_gripper(port, 255, threading.Event(), timeout=6., force=gripper.CLOSE_FORCE)
        if state.ready and not state.moving:
            if state.status >> 6 == 2:
                print(f"夹爪闭合接触，复位完成，位置码 {state.position}，gCU {state.current_raw}")
                return
            if state.status >> 6 != 1 and state.position >= 254:
                print(f"夹爪已闭合，位置码 {state.position}")
                return
        raise RuntimeError(f"未确认夹爪闭合 {state}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="沿已确认净空的路径复位，停稳后闭合夹爪，接触即完成")
    parser.add_argument("--fixed-tool", action="store_true", help="仍检查夹爪就绪和静止状态，停稳后不闭合")
    args = parser.parse_args()
    goal = json.loads(START.read_text())
    initial = read_start()
    with xmlrpc.client.ServerProxy(f"http://{IP}:20003") as robot:
        target, duration = plan(*initial[:2], goal['tcp'], goal['joints'], robot)
    print("ServoJ 当前", initial[0], "\n目标", target, f"\n预计指令时间 {duration:.2f} 秒", flush=True)
    end = "固定夹具，只检查夹爪状态，不闭合" if args.fixed_tool else f"停稳后以力码 {gripper.CLOSE_FORCE} 闭合夹爪，接触即完成"
    if not args.live:
        print(f"仅预检机械臂路径，未发送运动命令。实机复位时{end}。")
    else:
        print(f"实机复位，{end}", flush=True)
        reset_live(initial, target, duration, fixed_tool=args.fixed_tool)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    main()
