"""Shared FR5 feedback, RPC and EPG40 gripper control."""
import math
import struct
import time
import xmlrpc.client

from internal.fr5 import IP, read_packet
from internal.feedback_stream import feedback_socket
from internal import gripper


def request(conn, method, *args):
    body = xmlrpc.client.dumps(args, methodname=method).encode()
    conn.request("POST", "/RPC2", body, {"Content-Type": "text/xml"})
    response = conn.getresponse()
    if response.status != 200:
        raise OSError(f"{method} HTTP {response.status}")
    result, _ = xmlrpc.client.loads(response.read())
    if len(result) != 1:
        raise RuntimeError(f"{method} 响应结构异常")
    return result[0]


def call(conn, method, *args):
    result = request(conn, method, *args)
    if type(result) is not int or result != 0:
        raise RuntimeError(f"{method} 返回 {result}")


def feedback(packet, *, moving=False):
    # FR V3.9.3 RobotStatePkg offsets, from the start of the 5A5A header.
    if len(packet) < 775:
        raise ValueError("控制器状态包过短")
    program, state, main, sub, mode = struct.unpack_from("<BBiiB", packet, 5)
    estop, done, _, queue, collision, _, si0, si1 = struct.unpack_from("<BiBiBiBB", packet, 549)
    enabled, = struct.unpack_from("<i", packet, 771)
    pose = struct.unpack_from("<6d", packet, 64)
    if not all(map(math.isfinite, pose)):
        raise ValueError("TCP 位姿无效")
    if main or sub or estop or collision or si0 or si1:
        raise RuntimeError(f"故障 {main}/{sub}，急停 {estop}，碰撞 {collision}，安全停止 {si0}/{si1}")
    problems = []
    if mode != 1:
        problems.append(f"robot_mode={mode}（要求手动 1）")
    if enabled != 1:
        problems.append(f"rbtEnableState={enabled}（要求使能 1）")
    if program != 1 and not (moving and program == 2):
        expected = "停止 1 或运行 2" if moving else "程序停止 1"
        problems.append(f"program_state={program}（要求{expected}）")
    if state not in (1, 2):
        problems.append(f"robot_state={state}（要求停止 1 或运行 2）")
    if done not in (0, 1):
        problems.append(f"motion_done={done}（应为 0 或 1）")
    if problems:
        phase = "伺服中" if moving else "发令前"
        raise RuntimeError(f"{phase} · 帧 {packet[2]} · " + "，".join(problems))
    return pose, program == 1 and state == 1 and done == 1 and queue == 0


def preflight(stream, *, base_pose=False):
    first = read_packet(stream)
    previous, idle = feedback(first)
    second = read_packet(stream)
    pose, stopped = feedback(second)
    if first[2] == second[2] or not idle or not stopped or math.dist(previous[:3], pose[:3]) > 0.05:
        raise RuntimeError("机械臂未静止或反馈未更新")
    if base_pose:
        for packet, tcp in ((first, previous), (second, pose)):
            flange = struct.unpack_from("<6d", packet, 112)
            if (struct.unpack_from("<ii", packet, 432) != (0, 0)
                    or not all(map(math.isfinite, flange))
                    or math.dist(tcp[:3], flange[:3]) > 0.05
                    or any(abs((a-b+180) % 360-180) > 0.05 for a, b in zip(tcp[3:], flange[3:]))):
                raise RuntimeError("绝对伺服要求工具号和工件号均为 0，TCP 与法兰位姿一致")
    return pose, second[2]


def gripper_target(state, step):
    if type(step) not in (int, float) or not .2 <= abs(step) <= 1:
        raise ValueError("夹爪单步应为 0.2 至 1 mm")
    if not state.ready or state.moving:
        raise RuntimeError(f"夹爪未就绪或运动中，状态 0x{state.status:02x}，故障 0x{state.fault:02x}")
    target = state.position - round(step * 255 / 40)
    if not 0 <= target <= 255:
        raise ValueError("夹爪步长超出剩余行程")
    return target


def check_cancel(cancel):
    if cancel.is_set():
        raise InterruptedError("已取消")


def check_robot(ip):
    with feedback_socket(ip) as sock, sock.makefile("rb") as stream:
        return preflight(stream)


def ready_gripper(port):
    gripper.read(port)  # The first response after inactivity may report a prior communication fault.
    state = gripper.read(port)
    if not state.ready or state.moving:
        raise RuntimeError(f"夹爪未就绪或运动中，检查使能及故障 {state}")
    return state


def run_gripper(port, target, cancel, timeout=2., *, force=gripper.OPEN_FORCE):
    if type(target) is not int or not 0 <= target <= 255:
        raise ValueError("夹爪目标位置码越界")
    params = gripper.motion_word(force)
    check_cancel(cancel)
    try:
        gripper.write(port, 9, target << 8, params)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            cancel.wait(0.03)
            check_cancel(cancel)
            state = gripper.read(port)
            if not state.ready:
                raise RuntimeError(f"夹爪失去使能或故障 0x{state.fault:02x}")
            if state.status >> 6 in (1, 2) and not state.moving:
                return state
            if not state.moving and abs(state.position - target) <= (0 if target == 0 else 1):
                return state
        raise TimeoutError("夹爪未确认到位")
    except BaseException:
        # Never send rACT to a reset device: it could initiate a homing cycle.
        if gripper.read(port).ready:
            gripper.write(port, 1)
        raise


def move_gripper(step, cancel, ip, *, close_force=gripper.CLOSE_FORCE):
    with gripper.connect() as port:
        target = gripper_target(ready_gripper(port), step)
        check_robot(ip)
        force = close_force if step < 0 else gripper.OPEN_FORCE
        state = run_gripper(port, target, cancel, force=force)
        if state.status >> 6 in (1, 2):
            cancel.set()
            return f"检测到接触，位置码 {state.position}，力码 {force}，gCU {state.current_raw}"
        return f"夹爪位置码 {state.position}，估计开度 {state.opening:.2f} mm"
