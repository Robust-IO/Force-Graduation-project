"""Save manually triggered, stationary RGB calibration samples. Sends no robot commands."""

import argparse
import itertools
import json
import math
import shutil
import struct
import sys
import tempfile
import threading
import time
from collections import deque
from datetime import UTC, datetime
from pathlib import Path

import cv2
import numpy as np

from calibration_core import (
    BOARD,
    CAMERAS,
    board,
    detect,
    mean_pose,
    pose_error,
    tcp_transform,
    write_json,
)
from handeye_live import WINDOW, annotate_sample, check_new_pose, coverage
from handeye_live import preview as handeye_preview

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "机械臂运动控制"))

from internal.feedback_stream import feedback_socket
from internal.fr5 import IP, decode, read_packet


class RobotHistory:
    def __init__(self, ip, *, reconnect=True):
        self.ip, self.error = ip, None
        self.reconnect = reconnect
        self.rows = deque(maxlen=300)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.read, daemon=True)

    def read(self):
        while not self.stop.is_set():
            try:
                with feedback_socket(self.ip) as sock, sock.makefile("rb") as stream:
                    sock.settimeout(0.5)
                    while not self.stop.is_set():
                        packet = read_packet(stream)
                        row = self.decode_row(packet, time.monotonic_ns())
                        with self.lock:
                            self.rows.append(row)
                            self.error = None
            except (OSError, ValueError, RuntimeError, struct.error, cv2.error) as exc:
                with self.lock:
                    self.rows.clear()
                    self.error = str(exc)
                if not self.reconnect:
                    return
                self.stop.wait(0.5)

    @staticmethod
    def decode_row(packet, stamp):
        count, (joints, tcp, raw, reference), active = decode(packet)
        program, state, main, sub = struct.unpack_from("<BBii", packet, 5)
        estop, done, _, queue, collision, _, si0, si1 = struct.unpack_from("<BiBiBiBB", packet, 549)
        tool, workpiece = struct.unpack_from("<ii", packet, 432)
        flange = struct.unpack_from("<6d", packet, 112)
        transform = tcp_transform(tcp)
        dt, da = pose_error(transform, tcp_transform(flange))
        return {
            "host_monotonic_ns": stamp,
            "frame": count,
            "idle_without_fault": program == state == done == 1
            and not any((queue, main, sub, estop, collision, si0, si1)),
            "wrench_raw": list(raw),
            "wrench_reference": list(reference),
            "ft_active": bool(active),
            "tcp_mm_deg": list(tcp),
            "flange_mm_deg": list(flange),
            "tcp_flange_error_mm_deg": [dt * 1000, da],
            "joint_positions_deg": list(joints),
            "tool": tool,
            "workpiece": workpiece,
            "T_base_tool": transform.tolist(),
        }

    def stationary(self, start_ns, end_ns, *, web=False, feedback=None):
        span = 1_000_000_000 if web else 500_000_000
        with self.lock:
            if self.error:
                raise RuntimeError(f"机器人反馈不可用，正在重连 {self.error}")
            rows = [
                r for r in self.rows if start_ns - span <= r["host_monotonic_ns"] <= end_ns + 50_000_000
            ]
        if (
            len(rows) < 10
            or rows[0]["host_monotonic_ns"] > start_ns - span + 100_000_000
            or rows[-1]["host_monotonic_ns"] < end_ns - 50_000_000
        ):
            raise ValueError(f"需要新鲜反馈和约 {span / 1e9:g} 秒静止记录")
        if any(
            b["host_monotonic_ns"] - a["host_monotonic_ns"] > 100_000_000
            or ("frame" in a and a["frame"] == b["frame"])
            for a, b in itertools.pairwise(rows)
        ):
            raise ValueError("反馈中断或帧计数未更新，停稳后重试")
        nearest = min(rows, key=lambda r: abs(r["host_monotonic_ns"] - (start_ns + end_ns) // 2))
        reference = np.asarray(nearest["T_base_tool"])
        errors = [pose_error(reference, np.asarray(r["T_base_tool"])) for r in rows]
        if max(e[0] for e in errors) > 0.0001 or max(e[1] for e in errors) > 0.05:
            raise ValueError("机器人仍在运动，请静止后再保存")
        # TCP and flange can describe slightly different instants during teaching.
        # Validate the stationary capture window, never terminate the receiver on motion.
        if any(r.get("tool", 0) != 0 or r.get("workpiece", 0) != 0 for r in rows):
            raise ValueError("标定要求工具 0、工件 0，确认后等待静止反馈刷新")
        mm, deg = np.max([r.get("tcp_flange_error_mm_deg", (0.0, 0.0)) for r in rows], axis=0)
        if mm > 0.05 or deg > 0.05:
            raise ValueError(f"静止窗口 TCP 与法兰不一致，最大 {mm:.4f} mm / {deg:.4f}°，等停稳后重试")
        result = dict(nearest)
        if web:
            if not all(r["idle_without_fault"] for r in rows):
                raise ValueError("控制器仍在执行、队列未空或有故障，请先确认停稳")
            q = np.asarray([r["joint_positions_deg"] for r in rows])
            if np.abs((q - q[0] + 180) % 360 - 180).max() > 0.05:
                raise ValueError("关节尚未稳定，请等待停稳")
            # Preserve both original six-vectors. A rotation mean handles +/-180 degree crossings.
            result["T_base_tool"] = mean_pose([tcp_transform(r["flange_mm_deg"]) for r in rows]).tolist()
            result["pose_source"] = "mean_stationary_flange"
            if feedback is not None:
                if rows[-1]["host_monotonic_ns"] < end_ns:
                    raise ValueError("最后一张图片之后尚无新鲜机器人反馈，请重试")
                feedback.extend(rows)
        result["stationarity"] = {
            "samples": len(rows),
            "max_tcp_flange_error_mm_deg": [float(mm), float(deg)],
            "max_translation_mm": max(e[0] for e in errors) * 1000,
            "max_rotation_deg": max(e[1] for e in errors),
        }
        return result


def check_frames(first, last):
    if set(first) != set(CAMERAS) or set(last) != set(CAMERAS):
        raise ValueError("需要三路彩色帧")
    stamps = [s["host_monotonic_ns"] for s in last.values()]
    if max(stamps) - min(stamps) > 150_000_000:
        raise ValueError("三机取帧相差超过 150 ms")
    for key, sample in last.items():
        previous = first[key]
        delta = sample["device_timestamp_ms"] - previous["device_timestamp_ms"]
        elapsed = (sample["host_monotonic_ns"] - previous["host_monotonic_ns"]) / 1e6
        domain = sample["timestamp_domain"]
        if (
            sample["frame_number"] <= previous["frame_number"]
            or not 400 <= elapsed <= 900
            or domain != previous["timestamp_domain"]
            or not delta > 0
            or abs(delta - elapsed) > 150
        ):
            raise ValueError(f"{key} 帧号或时间没有稳定前进，拒绝旧图")
        if domain.endswith((".global_time", ".system_time")):
            age = sample["host_unix_ns"] / 1e6 - sample["device_timestamp_ms"]
            if not -100 <= age <= 250:
                raise ValueError(f"{key} 设备时刻与主机相差 {age:.0f} ms，请检查时钟")
    return min(stamps), max(stamps)


def web_profiles(manifest):
    """Freeze the previously held-out wrist intrinsics, never a rejected hand-eye estimate."""
    from calibration_solve import session_cameras

    calibrated = session_cameras(manifest, Path(__file__).with_name("双腕重估_20261229.json"))
    if set(calibrated) != set(CAMERAS) or any(
        calibrated[k].get("intrinsics_source") != "charuco" for k in ("camera_0", "camera_1")
    ):
        raise ValueError("网页示教模式需要两台已标定的腕相机与 D405")
    manifest["factory_cameras"] = manifest["cameras"]
    manifest["cameras"] = calibrated
    manifest["capture_method"] = "web_teach_static_v1"
    manifest["wrist_intrinsics_file"] = "双腕重估_20261229.json"


def web_burst(buffer, current):
    """Two earlier RGB groups help diagnose image motion. Only current enters the fit."""
    mid = max(v["host_monotonic_ns"] for v in current.values())
    selected = []
    for delay in (0.58, 0.27):
        if not buffer:
            raise ValueError("等待三机缓存就绪")
        group = min(
            buffer, key=lambda g: abs(mid - max(v["host_monotonic_ns"] for v in g.values()) - delay * 1e9)
        )
        if any(
            abs((current[k]["host_monotonic_ns"] - v["host_monotonic_ns"]) / 1e9 - delay) > 0.17
            for k, v in group.items()
        ):
            raise ValueError("三机静止片段不完整，请等待新帧")
        selected.append(group)
    check_frames(selected[0], current)
    for key in current:
        triplet = [g[key] for g in (*selected, current)]
        if any(
            a["frame_number"] >= b["frame_number"]
            or a["timestamp_domain"] != b["timestamp_domain"]
            or not a["device_timestamp_ms"] < b["device_timestamp_ms"]
            for a, b in itertools.pairwise(triplet)
        ):
            raise ValueError(f"{key} 帧号或设备时钟没有前进")
    return selected


def save_group(output, sid, robot_row, samples, earlier=(), feedback=()):
    """Publish a complete sample in one rename so live offline checks see only finished groups."""
    with tempfile.TemporaryDirectory(prefix=".pending-", dir=output) as pending:
        tmp = Path(pending)

        def write_images(group, prefix):
            saved = {}
            for name, sample in group.items():
                filename = f"{prefix}{name}.png"
                if not cv2.imwrite(str(tmp / filename), sample["pixels"]):
                    raise OSError(f"图片写入失败 {filename}")
                saved[name] = {k: v for k, v in sample.items() if k != "pixels"}
                saved[name]["image"] = f"{sid}/{filename}"
            return saved

        row = {"sample_id": sid, "robot": robot_row, "cameras": write_images(samples, "")}
        if earlier:
            row["before"] = [write_images(g, f"before_{i}_") for i, g in enumerate(earlier)]
            write_json(tmp / "feedback.json", feedback)
        write_json(tmp / "sample.json", row)
        if (output / sid).exists():
            raise FileExistsError(output / sid)
        tmp.rename(output / sid)


def device_info(device, rs):
    def get(field):
        return device.get_info(field) if device.supports(field) else None

    return {
        "name": get(rs.camera_info.name),
        "sdk_serial": get(rs.camera_info.serial_number),
        "asic_serial": get(rs.camera_info.asic_serial_number),
        "firmware": get(rs.camera_info.firmware_version),
    }


def start_camera(rs, context, devices, name, width, height, fps):
    matches = [
        (d, info)
        for d, info in devices
        if CAMERAS[name]["serial"] in (info["asic_serial"], info["sdk_serial"])
    ]
    if len(matches) != 1:
        raise ValueError(f"无法唯一匹配 {name} {CAMERAS[name]['serial']}，先运行 --list")
    _, info = matches[0]
    config, pipeline = rs.config(), rs.pipeline(context)
    config.enable_device(info["sdk_serial"])
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    profile = pipeline.start(config)
    try:
        intrinsic = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        model = str(intrinsic.model).split(".")[-1]
        metadata = {
            **CAMERAS[name],
            **info,
            "image_size": [intrinsic.width, intrinsic.height],
            "K": [[intrinsic.fx, 0, intrinsic.ppx], [0, intrinsic.fy, intrinsic.ppy], [0, 0, 1]],
            "D": list(intrinsic.coeffs),
            "distortion_model": model,
            "intrinsics_source": "factory",
            "fps": fps,
            "image_format": "bgr8_png",
            "optical_frame": "x_right_y_down_z_forward",
        }
        return pipeline, metadata
    except BaseException:
        pipeline.stop()
        raise


def board_stable(history, current, stamp):
    previous = next((o for t, o in history if 400_000_000 <= stamp - t <= 900_000_000), None)
    if not previous or not current:
        return False
    old = dict(zip(previous["ids"], previous["corners"]))
    common = [(old[i], p) for i, p in zip(current["ids"], current["corners"]) if i in old]
    if len(common) < 12:
        return False
    displacement = np.asarray([np.subtract(a, b) for a, b in common])
    return bool(np.sqrt(np.mean(np.sum(displacement**2, axis=1))) < 0.7)


def continue_handeye(source, output, manifest, accepted, badges, saved_poses):
    """Copy complete samples into a new session without touching the source or old results."""
    from calibration_solve import load_session

    old, rows = load_session(source)
    if old["mode"] != "handeye" or manifest["mode"] != "handeye":
        raise ValueError("只允许同一固定板的手眼会话续采")
    if old["cameras"] != manifest["cameras"] or old.get("robot_frame") != manifest.get("robot_frame"):
        raise ValueError("续采需要相同的相机、流配置和机器人工具坐标")
    if old.get("capture_method") != manifest.get("capture_method"):
        raise ValueError("网页示教与原手眼会话不可混合续采")
    for i, row in enumerate(rows):
        sid = f"sample_{i:04d}"
        if row["sample_id"] != sid or set(row["cameras"]) != set(accepted):
            raise ValueError("续采源样本编号或设备不匹配")
        current = np.asarray(row["robot"]["T_base_tool"])
        dest = output / sid
        dest.mkdir(exist_ok=False)
        for name, item in row["cameras"].items():
            rel = f"{sid}/{name}.png"
            if item["image"] != rel or not (source / rel).resolve().is_relative_to(source.resolve()):
                raise ValueError("原始相机文件路径与样本不符")
            shutil.copyfile(source / rel, output / rel)
            if item.get("board_stable") and item.get("observation") and not item.get("rejection"):
                accepted[name].append(current)
        if row.get("before"):
            for j, group in enumerate(row["before"]):
                for name in accepted:
                    rel = f"{sid}/before_{j}_{name}.png"
                    if group[name]["image"] != rel or not (source / rel).resolve().is_relative_to(
                        source.resolve()
                    ):
                        raise ValueError("历史帧路径与样本不符")
                    shutil.copyfile(source / rel, output / rel)
            shutil.copyfile(source / sid / "feedback.json", dest / "feedback.json")
        write_json(dest / "sample.json", row)
        manifest["samples"].append(sid)
        saved_poses.append(current)
    for name in badges:
        badges[name] = coverage(accepted[name])
    manifest["continued_from"] = str(source.resolve())
    print(f"已复制 {len(rows)} 个原有样本。仅在标定板、相机及支架未移动时继续。", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("intrinsics", "rigid", "handeye"), default="rigid")
    parser.add_argument("--cameras", nargs="+", choices=tuple(CAMERAS), default=list(CAMERAS))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--robot-ip", default=IP)
    parser.add_argument(
        "--continue-from", type=Path, help="固定板和相机安装未变时，复制旧手眼样本并在新目录续采"
    )
    parser.add_argument("--d405-hd", action="store_true", help="仅 D405 使用 1280×720，腕部保持原始分辨率")
    parser.add_argument(
        "--solve-on-exit", action="store_true", help="正常退出且有记录时自动求解，保留所有原始记录"
    )
    parser.add_argument(
        "--probe-seconds", type=float, default=0, help="只检查此秒数的板可见性，不保存数据或读取机器人"
    )
    parser.add_argument(
        "--web-teach", action="store_true", help="手眼固定板网页点动，1秒静止窗、多帧和双腕实测内参"
    )
    parser.add_argument("--list", action="store_true", help="只枚举相机，不打开视频流")
    args = parser.parse_args()
    if args.web_teach and (
        args.mode != "handeye"
        or not args.d405_hd
        or set(args.cameras) != set(CAMERAS)
        or (args.width, args.height) != (640, 480)
    ):
        parser.error("请使用 handeye-web 任务的三机手眼配置")
    burst = deque(maxlen=7)
    prefix = "web_" if args.web_teach else ""
    import pyrealsense2 as rs

    context = rs.context()
    devices = [(d, device_info(d, rs)) for d in context.query_devices()]
    if args.list:
        print(json.dumps([info for _, info in devices], ensure_ascii=False, indent=2))
        return
    if len(set(args.cameras)) != len(args.cameras) or min(args.width, args.height, args.fps) <= 0:
        parser.error("相机不可重复，分辨率与帧率应为正数")
    guided = args.mode == "handeye"
    if guided and not args.probe_seconds and not any(CAMERAS[n]["mount"] == "tool" for n in args.cameras):
        parser.error("手眼标定至少需要一台腕部相机")
    accepted = {name: [] for name in args.cameras}
    badges = {name: "MORE POSES" for name in args.cameras if CAMERAS[name]["mount"] == "tool"}
    saved_poses = []
    notice, large, robot_status, checked_at = "", False, "FR5 WAIT", 0.0
    output = args.output or Path(__file__).resolve().parent / "recordings" / datetime.now().strftime(
        prefix + "%Y%m%d_%H%M%S_%f"
    )
    if not math.isfinite(args.probe_seconds) or args.probe_seconds < 0:
        parser.error("探测时长须为非负有限数")
    if not args.probe_seconds:
        output.mkdir(parents=True, exist_ok=False)
    pipelines = {}
    robot = RobotHistory(args.robot_ip) if args.mode != "intrinsics" else None
    manifest = {
        "schema_version": 1,
        "mode": args.mode,
        "board": BOARD,
        "cameras": {},
        "created_utc": datetime.now(UTC).isoformat(),
        "robot_frame": "base_to_tool0_flange",
        "transform_convention": "T_parent_child, column vectors, metres",
        "samples": [],
        "sampling": "manual stationary snapshots, independent unsynchronised device clocks",
    }
    histories = {name: deque(maxlen=40) for name in args.cameras}
    rigid_reference = None
    try:
        for name in args.cameras:
            width, height = (
                (1280, 720) if args.d405_hd and name == "camera_2" else (args.width, args.height)
            )
            pipelines[name], manifest["cameras"][name] = start_camera(
                rs, context, devices, name, width, height, args.fps
            )
        if args.probe_seconds:
            report = {name: {"frames": 0, "max_markers": 0, "max_charuco_corners": 0} for name in pipelines}
            deadline = time.monotonic() + args.probe_seconds
            detector = cv2.aruco.CharucoDetector(board())
            while time.monotonic() < deadline:
                for name, pipeline in pipelines.items():
                    frame = pipeline.wait_for_frames(2000).get_color_frame()
                    _, ids, _, marker_ids = detector.detectBoard(np.asanyarray(frame.get_data()))
                    item = report[name]
                    item["frames"] += 1
                    item["max_markers"] = max(
                        item["max_markers"], 0 if marker_ids is None else len(marker_ids)
                    )
                    item["max_charuco_corners"] = max(
                        item["max_charuco_corners"], 0 if ids is None else len(ids)
                    )
            print(
                json.dumps(
                    {"cameras": manifest["cameras"], "visibility": report}, ensure_ascii=False, indent=2
                )
            )
            return
        if args.web_teach:
            web_profiles(manifest)
            print("网页示教对照 · 沿用已验证双腕内参。按 S 保存停稳前后证据，先采 6–8 个不同姿态。")
        if args.continue_from:
            continue_handeye(args.continue_from, output, manifest, accepted, badges, saved_poses)
        write_json(output / "manifest.json", manifest)
        if robot:
            robot.thread.start()
        print(
            f"采样目录 {output}\nS 保存，Q/Esc 退出。每次按 S 前请保持板与机器人静止至少 1 秒。", flush=True
        )
        print(
            "固定机器人，移动标定板。"
            if args.mode != "handeye"
            else "整个会话中固定标定板。手动改变机械臂姿态后，静止再保存。",
            flush=True,
        )
        if guided:
            print(
                "双腕独立计数，至少一台 READY 才能保存。D405 允许 IMAGE ONLY，按 G 查看原图。只采静止画面，不控制机器人。",
                flush=True,
            )
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WINDOW, 1280, 914)
        while True:
            samples = {}
            for name, pipeline in pipelines.items():
                frame = pipeline.wait_for_frames(2000).get_color_frame()
                stamp = time.monotonic_ns()
                if not frame:
                    raise RuntimeError(f"{name} 没有彩色帧")
                host_unix = time.time_ns()
                pixels = np.asanyarray(frame.get_data()).copy()
                observation = detect(pixels)
                stable = board_stable(histories[name], observation, stamp)
                histories[name].append((stamp, observation))
                samples[name] = {
                    "pixels": pixels,
                    "host_monotonic_ns": stamp,
                    "host_unix_ns": host_unix,
                    "device_timestamp_ms": frame.get_timestamp(),
                    "timestamp_domain": str(frame.get_frame_timestamp_domain()),
                    "frame_number": frame.get_frame_number(),
                    "observation": observation,
                    "board_stable": stable,
                }
                if guided:
                    if stable:
                        annotate_sample(samples[name], manifest["cameras"][name])
                    continue
                preview = pixels.copy()
                if observation:
                    cv2.aruco.drawDetectedCornersCharuco(
                        preview,
                        np.float32(observation["corners"]).reshape(-1, 1, 2),
                        np.int32(observation["ids"]).reshape(-1, 1),
                    )
                label = f"{name} {'STILL' if stable else 'HOLD'} corners={len(observation['ids']) if observation else 0} saved={len(manifest['samples'])}"
                cv2.putText(
                    preview,
                    label,
                    (8, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 210, 0) if stable else (0, 160, 255),
                    1,
                )
                cv2.imshow(name, preview)
            if args.web_teach and (
                not burst or stamp - max(v["host_monotonic_ns"] for v in burst[-1].values()) >= 130_000_000
            ):
                burst.append(samples)
            if guided:
                if time.monotonic() - checked_at > 0.2:
                    checked_at = time.monotonic()
                    try:
                        stamps = [v["host_monotonic_ns"] for v in samples.values()]
                        robot.stationary(min(stamps), max(stamps), web=args.web_teach)
                        robot_status = "FR5 STILL"
                    except (ValueError, RuntimeError):
                        robot_status = "FR5 ERROR" if robot.error else "FR5 WAIT"
                pane = handeye_preview(
                    samples, accepted, badges, len(saved_poses), robot_status, notice, large
                )
                cv2.imshow(WINDOW, pane)
            key = cv2.waitKey(20) & 0xFF
            if guided and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if guided and key in (ord("G"), ord("g")):
                large = not large
                continue
            if key in (ord("q"), ord("Q"), 27):
                break
            if key not in (ord("s"), ord("S")):
                continue
            try:
                valid = {
                    name: sample
                    for name, sample in samples.items()
                    if sample["observation"] and sample["board_stable"]
                }
                if guided:
                    valid = {n: v for n, v in valid.items() if "reprojection_rms_px" in v}
                    if not set(valid).intersection(badges):
                        raise ValueError("至少需要一台腕部相机识别 12 个非共线角点并通过静止与重投影检查")
                if not valid:
                    raise ValueError("没有稳定且至少 12 个有效角点的相机")
                stamps = [v["host_monotonic_ns"] for v in samples.values()]
                if max(stamps) - min(stamps) > 150_000_000:
                    raise ValueError("三机取帧间隔超过 150 ms，请减低分辨率或检查 USB")
                earlier = web_burst(burst, samples) if args.web_teach else ()
                feedback = []
                if args.web_teach:
                    while time.monotonic_ns() < max(stamps) + 100_000_000:
                        with robot.lock:
                            if robot.rows and robot.rows[-1]["host_monotonic_ns"] >= max(stamps):
                                break
                        time.sleep(0.002)
                robot_row = (
                    robot.stationary(min(stamps), max(stamps), web=args.web_teach, feedback=feedback)
                    if robot
                    else None
                )
                if guided:
                    current = np.asarray(robot_row["T_base_tool"])
                    check_new_pose(saved_poses, current)
                if args.mode == "rigid":
                    current = np.asarray(robot_row["T_base_tool"])
                    if rigid_reference is None:
                        rigid_reference = current
                    dt, da = pose_error(rigid_reference, current)
                    if dt > 0.0002 or da > 0.1:
                        raise ValueError("rigid 模式机器人在会话内移动，退出并新建会话")
                sample_id = f"sample_{len(manifest['samples']):04d}"
                save_group(output, sample_id, robot_row, samples, earlier, feedback)
                manifest["samples"].append(sample_id)
                if guided:
                    saved_poses.append(current)
                    for name in valid:
                        accepted[name].append(current)
                        if name in badges:
                            badges[name] = coverage(accepted[name])
                    notice = f"Saved {sample_id}   " + "  ".join(valid)
                    print(
                        " | ".join(f"{n} 有效 {len(accepted[n])} 组 {badges.get(n, '')}" for n in accepted),
                        flush=True,
                    )
                print(f"已保存 {sample_id}，稳定可见 {', '.join(valid)}", flush=True)
                if args.web_teach and len(saved_poses) in (6, 8):
                    from handeye_pilot import pilot, summary_lines

                    try:
                        report = pilot(output)
                        print("\n".join(summary_lines(report)), flush=True)
                        print("小批诊断已就绪。请保留窗口与板位，核对结果后再补拍。", flush=True)
                    except (OSError, ValueError, KeyError, cv2.error) as exc:
                        print(f"样本已保存，暂不能做小批诊断 {exc}", flush=True)
            except (ValueError, RuntimeError) as exc:
                notice = "Not saved. See terminal for details."
                print(f"未保存 {exc}", flush=True)
    finally:
        if robot:
            robot.stop.set()
            if robot.thread.is_alive():
                robot.thread.join(timeout=1)
        for pipeline in pipelines.values():
            pipeline.stop()
        cv2.destroyAllWindows()
        if not args.probe_seconds and (output / "manifest.json").exists():
            write_json(
                output / "session_end.json",
                {"samples": manifest["samples"], "closed_utc": datetime.now(UTC).isoformat()},
            )
    print(f"完成 {len(manifest['samples'])} 组。样本列表以 sample_*/sample.json 为准。", flush=True)

    if args.web_teach and manifest["samples"] and max(len(accepted[k]) for k in badges) < 15:
        print("小批诊断采样已保留。每腕满 15 个有效姿态后再做正式求解，当前没有更新外参。")
        return
    if args.solve_on_exit and manifest["samples"]:
        from calibration_solve import solve

        try:
            result = solve(output)
            write_json(output / "calibration.json", result)
            print("求解结果", output / "calibration.json", flush=True)
            for name, cam in result["cameras"].items():
                print(name, cam["status"], flush=True)
            for issue in result["failures"]:
                print("待核对", issue, flush=True)
        except (ValueError, RuntimeError, OSError, cv2.error) as exc:
            print(f"离线求解未通过，原始数据已保留。{exc}", file=sys.stderr, flush=True)
            raise SystemExit(2) from exc
        if result["failures"]:
            raise SystemExit(2)


if __name__ == "__main__":
    main()
