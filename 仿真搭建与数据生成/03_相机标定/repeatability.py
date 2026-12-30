"""FR5 往返复拍。默认只读取起点与当前状态、双向预检，--live 也须逐段输入 A 或 B。"""

from __future__ import annotations

import argparse
import http.client
import json
import math
import signal
import sys
import tempfile
import termios
import time
import xmlrpc.client
from contextlib import ExitStack, closing, contextmanager
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path

import cv2
import numpy as np

# calibration_capture adds the existing FR5 driver directory to sys.path.
import reset
from internal.fr5 import IP, decode
from internal.relative_control import feedback

from calibration_capture import (
    RobotHistory,
    board_stable,
    check_frames,
    device_info,
    start_camera,
)
from calibration_core import BOARD, CAMERAS, detect, write_json

HERE = Path(__file__).resolve().parent
RESOLUTIONS = {"camera_0": (640, 480), "camera_1": (640, 480), "camera_2": (1280, 720)}
LINEAR_MM_S = 10.0
ANGULAR_DEG_S = 3.0


class ReadTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.0
        return connection


def endpoints(current):
    saved = json.loads(reset.START.read_text())
    a = (reset.vector(saved["tcp"]), reset.vector(saved["joints"]))
    b = (reset.vector(current[0]), reset.vector(current[1]))
    delta = math.dist(a[0][:3], b[0][:3])
    angle = reset.angle_error(a[0], b[0])
    if delta < 0.2 and angle < 0.1:
        raise ValueError("当前位姿与实验起点几乎重合。请先在示教器上选取一个不同的 B 点，退出拖动并停稳。")
    return {"A": a, "B": b}


def require_endpoint(actual, expected):
    tcp, joints = actual[:2]
    goal, reference = expected
    distance = math.dist(reset.vector(tcp)[:3], goal[:3])
    rotation = reset.angle_error(tcp, goal)
    joint = max(abs(x - y) for x, y in zip(reset.vector(joints), reference))
    if distance > 0.08 or rotation > 0.03 or joint > 0.1:
        raise RuntimeError(
            f"偏离锁定端点，位置 {distance:.4f} mm、姿态 {rotation:.4f}°、最大关节差 {joint:.4f}°"
        )
    return {"translation_mm": distance, "angle_deg": rotation, "max_joint_deg": joint}


def plan_leg(start, goal, robot):
    target, duration = reset.plan(*start[:2], *goal, robot, tilt_return=True)
    travel = math.dist(start[0][:3], target[:3])
    rotation = sum(abs(x - y) for x, y in zip(start[0][3:], target[3:]))
    # The cubic ramp used by reset.execute has a peak slope of 1.5.
    return target, max(duration, 1.5 * travel / LINEAR_MM_S, 1.5 * rotation / ANGULAR_DEG_S)


def precheck(points):
    longest = 0.0
    with xmlrpc.client.ServerProxy(f"http://{IP}:20003", transport=ReadTransport()) as robot:
        for src, dst in (("B", "A"), ("A", "B")):
            target, duration = plan_leg(points[src], points[dst], robot)
            longest = max(longest, duration)
            print(f"{src} → {dst}  预计 {duration:.2f} s，连续姿态目标 {np.round(target, 3)}", flush=True)
    return longest


@dataclass(frozen=True)
class CheckedRoute:
    limits: tuple
    steps: tuple


def prepare(start, goal, duration):
    """Resolve every sample with controller IK and FK while the servo is OFF."""
    target = reset.continuous_target(start[0], goal[0], tilt_return=True)
    ticks = math.ceil(max(duration, reset.motion_time(start[0], target)) / reset.PERIOD)
    steps = []
    with closing(http.client.HTTPConnection(IP, 20003, timeout=1.0)) as connection:
        path = reset.JointPath(connection, *start[:2])
        for i in range(ticks + 1):
            pose = reset.cubic_point(start[0], target, i / ticks)
            path.q = path.solve(pose)
            steps.append((pose, path.q))
            if i and i % 1000 == 0:
                print(f"静止预计算 {i}/{ticks}，尚未发令", flush=True)
    require_endpoint(steps[-1], goal)
    return CheckedRoute(path.limits, tuple(steps))


def move(src, dst, points, route):
    current = reset.read_start()
    require_endpoint(current, points[src])
    # Same checked TCP/joint pairs in both directions. Blend the measured residual
    # back to the nominal endpoint instead of jumping to the first cached sample.
    steps = route.steps if src == "B" else route.steps[::-1]
    require_endpoint(steps[0], points[src])
    require_endpoint(steps[-1], points[dst])
    entry = prepare(current, steps[0], 0.8)
    if entry.limits != route.limits or max(abs(a - b) for a, b in zip(entry.steps[-1][1], steps[0][1])) > 0.03:
        raise RuntimeError("起步衔接关节构型或控制器限位与预计算轨迹不符")
    prepared = CheckedRoute(route.limits, entry.steps + steps)
    duration = (len(prepared.steps) - 1) * reset.PERIOD
    print(f"执行 {src} → {dst}  预计指令 {duration:.2f} 秒。Ctrl+C 中止。", flush=True)
    # execute checks the fresh state again and closes ServoJ even on interruption.
    # reset_live would also close the gripper, which would change the camera experiment.
    reset.execute(current, points[dst][0], duration, tilt_return=True, prepared=prepared)


class StillHistory(RobotHistory):
    @staticmethod
    def decode_row(packet, stamp):
        _, idle = feedback(packet)
        _, (_, _, raw, reference), active = decode(packet)
        if not idle or not active or not any(raw):
            raise RuntimeError("拍照期间机械臂并非空闲或力反馈不可用")
        return dict(
            RobotHistory.decode_row(packet, stamp),
            wrench_raw=list(raw),
            wrench_reference=list(reference),
            ft_active=True,
        )


@contextmanager
def cameras():
    import pyrealsense2 as rs

    context = rs.context()
    devices = [(d, device_info(d, rs)) for d in context.query_devices()]
    pipes, profiles = {}, {}
    with ExitStack() as stack:
        for key, (width, height) in RESOLUTIONS.items():
            pipe, profile = start_camera(rs, context, devices, key, width, height, 30)
            stack.callback(pipe.stop)
            pipes[key], profiles[key] = pipe, profile
        yield pipes, profiles


def frames(pipes):
    group = {}
    for name, pipe in pipes.items():
        frame = pipe.wait_for_frames(1500).get_color_frame()
        stamp = time.monotonic_ns()
        if not frame:
            raise RuntimeError(f"{name} 缺少彩色帧")
        timestamp = float(frame.get_timestamp())
        if not math.isfinite(timestamp):
            raise ValueError(f"{name} 设备时间无效")
        domain = str(frame.get_frame_timestamp_domain())
        pixels = np.asanyarray(frame.get_data()).copy()
        width, height = RESOLUTIONS[name]
        if pixels.dtype != np.uint8 or pixels.shape != (height, width, 3):
            raise ValueError(f"{name} 图像尺寸或格式异常")
        group[name] = {
            "pixels": pixels,
            "frame_number": int(frame.get_frame_number()),
            "host_monotonic_ns": stamp,
            "host_unix_ns": time.time_ns(),
            "device_timestamp_ms": timestamp,
            "timestamp_domain": domain,
        }
    return group


def snapshot(pipes, target):
    """Only own the feedback socket while stationary. Do not run detection in ServoJ."""
    history = StillHistory(IP, reconnect=False)
    history.thread.start()
    try:
        started = time.monotonic_ns()
        first = None
        # Drain the RealSense queues after motion, then inspect two new camera groups.
        while True:
            last = frames(pipes)
            if history.error:
                raise RuntimeError(f"静止反馈失败，{history.error}")
            oldest = min(r["host_monotonic_ns"] for r in last.values())
            if oldest - started > 4_000_000_000:
                raise TimeoutError("停稳后未等到新图像")
            if first is None:
                if oldest - started >= 550_000_000:
                    first = last
            elif oldest - max(r["host_monotonic_ns"] for r in first.values()) >= 500_000_000:
                break
        lo, hi = check_frames(first, last)
        # Require a robot packet on the far side of the last host image timestamp.
        while time.monotonic_ns() < hi + 100_000_000:
            with history.lock:
                if history.rows and history.rows[-1]["host_monotonic_ns"] >= hi:
                    break
            time.sleep(0.003)
        else:
            raise TimeoutError("照片后缺少新鲜机器人反馈")
        robot = history.stationary(lo, hi)
        robot["target_error"] = require_endpoint((robot["tcp_mm_deg"], robot["joint_positions_deg"]), target)
        with history.lock:
            window = [r for r in history.rows if lo - 500_000_000 <= r["host_monotonic_ns"] <= hi + 50_000_000]
        if not window or window[-1]["host_monotonic_ns"] < hi:
            raise RuntimeError("照片与反馈未能配对")
        for row in window:
            require_endpoint((row["tcp_mm_deg"], row["joint_positions_deg"]), target)
    finally:
        history.stop.set()
        history.thread.join(timeout=1.0)
        if history.thread.is_alive():
            raise RuntimeError("反馈线程尚未释放，禁止开始下一段")
    for key, sample in last.items():
        old = first[key]
        sample["observation"] = detect(sample["pixels"])
        sample["board_stable"] = board_stable(
            [(old["host_monotonic_ns"], detect(old["pixels"]))],
            sample["observation"],
            sample["host_monotonic_ns"],
        )
        sample["previous_frame_number"] = old["frame_number"]
        sample["previous_device_timestamp_ms"] = old["device_timestamp_ms"]
    return robot, last, window


def save_shot(folder, samples, endpoint, visit, target, shot):
    robot, images, window = shot
    sid = f"sample_{len(samples):04d}"
    data = {
        "sample_id": sid,
        "endpoint": endpoint,
        "visit": visit,
        "target_tcp_mm_deg": target[0],
        "target_joints_deg": target[1],
        "robot": robot,
        "cameras": {},
    }
    with tempfile.TemporaryDirectory(dir=folder, prefix=".pending-") as temporary:
        temp = Path(temporary)
        for key in CAMERAS:
            image = images[key]
            if not cv2.imwrite(str(temp / f"{key}.png"), image["pixels"]):
                raise OSError(f"{key} 照片未写入")
            item = {k: v for k, v in image.items() if k != "pixels"}
            item["image"] = f"{sid}/{key}.png"
            data["cameras"][key] = item
        write_json(temp / "feedback.json", window)
        write_json(temp / "sample.json", data)
        dest = folder / sid
        if dest.exists():
            raise FileExistsError(dest)
        temp.rename(dest)
    samples.append(sid)
    status = []
    for key, item in data["cameras"].items():
        n = len(item["observation"]["ids"]) if item["observation"] else 0
        status.append(f"{key} {n} 角点" + ("" if item["board_stable"] else "（仅原图）"))
    print(f"已保存 {sid} · {endpoint} 第 {visit + 1} 次到访 · " + " | ".join(status), flush=True)
    if not any(images[k]["board_stable"] for k in ("camera_0", "camera_1")):
        print("注意，两台腕相机都没有稳定板角点。检查原图，如需移动标定板请退出后另开会话。", flush=True)


def next_command(current):
    other = "A" if current == "B" else "B"
    # Discard input typed during a move. A held key must not enqueue another leg.
    termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
    return input(f"当前 {current} | {other} 回车移动并拍照，S 原地复拍，Q 退出 > ").strip().upper()


def session(folder, points, pipes, profiles, route):
    samples = []
    manifest = {
        "schema_version": 1,
        "mode": "repeatability",
        "created_utc": datetime.now(UTC).isoformat(),
        "cameras": profiles,
        "board": BOARD,
        "robot_frame": "base_to_tool0_flange",
        "transform_convention": "T_parent_child, column vectors, metres",
        "points": {k: {"tcp_mm_deg": v[0], "joint_positions_deg": v[1]} for k, v in points.items()},
        "samples": samples,
        "linear_limit_mm_s": LINEAR_MM_S,
        "angular_limit_deg_s": ANGULAR_DEG_S,
        "path": {
            "kind": "controller_verified_reversible_servoj",
            "period_s": reset.PERIOD,
            "samples": len(route.steps),
        },
    }
    folder.mkdir(parents=True, exist_ok=False)
    write_json(folder / "manifest.json", manifest)
    current = "B"
    visit = {"A": -1, "B": 0}
    state = "interrupted"
    failure = None
    phase = "starting"
    print(f"采集目录 {folder}，先保存当前位置 B。", flush=True)
    try:
        while True:
            phase = f"capture_{current}"
            save_shot(
                folder, samples, current, visit[current], points[current], snapshot(pipes, points[current])
            )
            while True:
                phase = f"waiting_at_{current}"
                command = next_command(current)
                if command == "Q":
                    state = "closed"
                    return
                if command == "S":
                    break
                if command in points and command != current:
                    phase = "check_cameras"
                    frames(pipes)  # Refuse to leave if a camera has disappeared while waiting.
                    phase = f"move_{current}_to_{command}"
                    move(current, command, points, route)
                    current = command
                    visit[current] += 1
                    break
                print("没有移动。每次只接受一个新的端点字母，原地拍照请用 S。")
    except BaseException as exc:
        failure = {"phase": phase, "type": type(exc).__name__, "message": str(exc)}
        raise
    finally:
        write_json(
            folder / "session_end.json",
            {
                "state": state,
                "samples": samples,
                "failure": failure,
                "closed_utc": datetime.now(UTC).isoformat(),
            },
        )
        print(f"本次已完整保存 {len(samples)} 组。", flush=True)


def run(live, folder):
    if live and not sys.stdin.isatty():
        raise ValueError("实机往返必须在交互终端逐段选择，拒绝管道或预先排队的指令")
    current = reset.read_start()
    points = endpoints(current)
    for name, (tcp, joints) in points.items():
        print(
            f"{name} {'实验起点' if name == 'A' else '锁定当前位置'} TCP {np.round(tcp, 3)} 关节 {np.round(joints, 3)}"
        )
    duration = precheck(points)
    print("预检仅检查运动学，不能判断扫掠空间。请核对人员、标定板、支架和线缆净空及急停。")
    if not live:
        print("只读双向路径预检完成，未发运动命令、未打开相机。")
        return
    with cameras() as (pipes, profiles):
        print("正在逐帧预计算整条路线，可能需几十秒。请保持 B 点静止，等到拍照并出现提示后再操作。", flush=True)
        route = prepare(points["B"], points["A"], duration)
        reset.verify_unchanged(current, reset.read_start())
        session(folder, points, pipes, profiles, route)
    from repeatability_report import summarize

    report = summarize(folder)
    write_json(folder / "repeatability.json", report)
    for name, result in report["endpoints"].items():
        if result["status"] != "measured":
            print(f"{name} 缺少再次到访数据，无法比较。")
            continue
        pose = result["robot"]["maxima"]
        values = [result["cameras"][key]["maxima"]["corner_rms_px"] for key in ("camera_0", "camera_1")]
        pixels = " / ".join("缺证" if v is None else f"{v:.3f}" for v in values)
        print(
            f"{name} 到访 {result['visits']} 次，最大反馈差 {pose['translation_mm']:.4f} mm、"
            f"{pose['rotation_deg']:.4f}°，双腕公共角点最大 RMS {pixels} px"
        )
    if report["global_fixed_board"]["status"] == "insufficient_evidence":
        print("D405 暂无足够公共角点，已保留全局原图，未判定标定板稳定。")
    print("已生成复拍分析", folder / "repeatability.json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="启动后先拍 B，逐段输入 A 或 B 后才实机移动")
    parser.add_argument("--output", type=Path, help="新建目录，默认 recordings/repeatability_时间")
    args = parser.parse_args()
    folder = args.output or HERE / "recordings" / datetime.now().strftime("repeatability_%Y%m%d_%H%M%S_%f")
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP):
        signal.signal(sig, signal.default_int_handler)
    try:
        run(args.live, folder.resolve())
    except (KeyboardInterrupt, EOFError):
        raise SystemExit("已中止，无后续自动运动。若在运动中中止，请立即现场确认已停稳。") from None
    except (OSError, RuntimeError, TimeoutError, ValueError, KeyError, xmlrpc.client.Error, cv2.error) as exc:
        raise SystemExit(f"已终止，未安排后续运动。{exc}。若在运动中发生，请立即现场确认停稳。") from None


if __name__ == "__main__":
    main()
