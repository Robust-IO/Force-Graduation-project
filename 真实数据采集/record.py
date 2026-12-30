"""Record independent FR5, EPG and color streams without issuing motion commands."""
import argparse
from contextlib import closing, nullcontext
from datetime import datetime
import json
import math
from pathlib import Path
import shutil
import socket
import struct
import sys
import threading
import time

import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst

# Share the hardware drivers when launched directly from the recording directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "机械臂运动控制"))
from internal import gripper
from internal.cameras import CAPS, SIZE, video_nodes
from internal.fr5 import IP, decode, read_packet
from internal.feedback_stream import relay
from internal.heartbeat import CAMERAS, mark


def robot_samples(*, share_feedback=False):
    # Claim the local relay before opening the controller's feedback connection.
    with relay(IP) if share_feedback else nullcontext() as send, \
            socket.create_connection((IP, 20004), timeout=2) as sock, sock.makefile("rb") as stream:
        while True:
            packet = read_packet(stream)
            stamp = time.monotonic_ns()
            count, (joints, tcp, raw, reference), active = decode(packet)
            if send is not None:
                send(packet + (sum(packet) % 65536).to_bytes(2, "little"))
            # Year through milliseconds in the packed V3.9.3 status frame.
            clock = struct.unpack_from("<H5BH", packet, 871) if len(packet) >= 880 else None
            mark("joints")
            if active:
                mark("ft")
            yield {"timestamp": stamp, "frame": count, "controller_time": clock,
                   "joint_positions": joints, "tcp_pose": tcp, "wrench_raw": raw,
                   "wrench_reference": reference, "ft_active": bool(active)}


def gripper_samples():
    with gripper.connect() as port:
        while True:
            state = gripper.read(port)
            stamp = time.monotonic_ns()
            if state.ready:
                mark("gripper")
            yield {"timestamp": stamp, "gripper_state": {
                "position": state.position, "status": state.status, "fault": state.fault,
                "current_raw": state.current_raw,
                "opening_mm": state.opening if state.ready else None}}


def camera_samples(serial, node):
    if not node:
        raise OSError(f"未找到彩色相机 {serial}")
    pipe = Gst.parse_launch(f"v4l2src device={node} ! {CAPS} ! appsink name=sink sync=false max-buffers=4")
    sink = pipe.get_by_name("sink")
    try:
        pipe.set_state(Gst.State.PLAYING)
        while True:
            sample = sink.emit("try-pull-sample", 2 * Gst.SECOND)
            stamp = time.monotonic_ns()
            if sample is None:
                msg = pipe.get_bus().pop_filtered(Gst.MessageType.ERROR)
                raise OSError(msg.parse_error()[0].message if msg else f"{node} 取帧超时")
            buf = sample.get_buffer()
            if buf.get_size() != SIZE or buf.has_flags(Gst.BufferFlags.CORRUPTED):
                raise ValueError(f"{node} 彩色帧损坏")
            mark(serial)
            yield {"timestamp": stamp, "pts_ns": buf.pts, "sequence": buf.offset,
                   "pixels": buf.extract_dup(0, SIZE)}
    finally:
        pipe.set_state(Gst.State.NULL)


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0 or seconds * 1e9 < 1 or not math.isfinite(seconds * 1e9):
        raise ValueError("录制时长须为正有限秒数，至少 1 ns")
    return seconds


def check_space(folder, seconds, camera_count):
    seconds = positive_seconds(seconds)
    video_bytes = math.ceil(seconds * 30) * SIZE * camera_count
    required = video_bytes + max(64 * 1024**2, video_bytes // 10)
    existing = folder.resolve().parent
    while not existing.exists():
        existing = existing.parent
    free = shutil.disk_usage(existing).free
    if free < required:
        raise OSError(f"可用空间不足，原始图像预计 {video_bytes / 1e9:.2f} GB，含余量需 {required / 1e9:.2f} GB，可用 {free / 1e9:.2f} GB")
    return dict(estimated_video_bytes=video_bytes, required_free_bytes=required, free_bytes_at_start=free)


def record(folder, sources, seconds=10, *, share_feedback=False, held_force_code=None, fixed_tool=False,
           progress=None, stop_on_error=False):
    if fixed_tool and held_force_code is not None:
        raise ValueError("固定夹具不能同时备注闭合力码")
    if held_force_code is not None and (type(held_force_code) is not int
                                        or held_force_code not in gripper.TRIAL_FORCES):
        raise ValueError("无效的录制前夹持力码备注")
    seconds = positive_seconds(seconds)
    space = check_space(folder, seconds, sum(name.startswith("camera_") for name in sources))
    folder.mkdir(parents=True, exist_ok=False)
    ready = {name: threading.Event() for name in sources}
    start = wall = None
    interrupted = False
    duration = int(seconds * 1e9)
    stop = threading.Event()
    failed = threading.Event()
    results = {}

    def save(name, samples):
        count = invalid = 0
        first = last = error = None
        raw_count = 0
        first_ty = None
        ty_changed, same_torque = False, True
        try:
            with closing(samples), (folder / f"{name}.jsonl").open("x") as index:
                video_file = (folder / f"{name}.yuy2").open("xb") if name.startswith("camera_") else nullcontext()
                with video_file as video:
                    for row in samples:
                        ready[name].set()
                        stamp = row["timestamp"]
                        if stop.is_set() or (start is not None and stamp >= start + duration):
                            break
                        if start is None or stamp < start:
                            continue
                        if video is not None:
                            video.write(row.pop("pixels"))
                            row[name] = count
                        if row.get("ft_active") is False or ("gripper_state" in row and row["gripper_state"]["opening_mm"] is None):
                            invalid += 1
                        if name == "robot" and row.get("ft_active"):
                            ty, tz = row["wrench_raw"][4:6]
                            if first_ty is None:
                                first_ty = ty
                            raw_count += 1
                            ty_changed |= ty != first_ty
                            same_torque &= ty == tz
                        index.write(json.dumps(row, allow_nan=False) + "\n")
                        if first is None:
                            first = stamp
                        last = stamp
                        count += 1
                    else:
                        error = "数据流提前结束"
        except Exception as exc:
            error = str(exc)
            print(f"{name} 读取或写入失败：{error}", flush=True)
        finally:
            if error:
                failed.set()
            ready[name].set()
            hz = (count-1)*1e9/(last-first) if count > 1 and last > first else 0.
            results[name] = dict(count=count, hz=round(hz, 2), invalid=invalid, error=error)
            if name == "robot":
                # Static equality alone cannot establish a duplicated, independent or failed channel.
                repeated = same_torque if raw_count >= 2 and ty_changed else None
                results[name].update(raw_ty_tz_repeated=repeated, raw_tz_independence="unverified",
                                     reference_frame="controller_configuration_unknown")
                if repeated:
                    print("Warning · 整段原始 Ty 与 Tz 同步重复，保留原始值和参考值，请核实通道", flush=True)

    workers = [threading.Thread(target=save, args=item) for item in sources.items()]
    for worker in workers:
        worker.start()
    try:
        for event in ready.values():
            event.wait()
        if (share_feedback or stop_on_error) and failed.is_set():
            print("采集启动失败，未开始计时。", flush=True)
        else:
            start = time.monotonic_ns()
            wall = time.time_ns()
            print(f"开始采集 {seconds:g} 秒 · {folder}", flush=True)
            if share_feedback:
                print("反馈共享模式。确认各路没有报错后再启动键盘。录制期间勿按 J/K，到时结束前松键并停稳。", flush=True)
            warn = share_feedback and seconds > 10
            while any(worker.is_alive() for worker in workers):
                if stop_on_error and failed.is_set():
                    print("采集源异常，停止记录并保留已写数据。", flush=True)
                    break
                if progress is not None:
                    progress((time.monotonic_ns() - start) / 1e9)
                if warn and time.monotonic_ns() >= start + duration - 10_000_000_000:
                    print("共享录制剩余约 10 秒，请松开运动键并确认机械臂停稳。", flush=True)
                    warn = False
                time.sleep(.05)
    except KeyboardInterrupt:
        interrupted = True
        print("收到中断，正在关闭数据流并保存已有记录。", flush=True)
    finally:
        stop.set()
        for worker in workers:
            worker.join()
    metadata = dict(start_monotonic_ns=start, start_unix_ns=wall, duration_ns=duration,
                    camera_format=CAPS, cameras={f"camera_{i}": s for i, s in enumerate(CAMERAS)},
                    streams=results, frame_bytes=SIZE, timestamp_unit="monotonic_ns",
                    interrupted=interrupted, feedback_shared=share_feedback,
                    operator_reported_grip_force_code=held_force_code,
                    operator_reported_mount="fixture" if fixed_tool else None, **space)
    (folder / "manifest.json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + "\n")
    for name, info in sorted(results.items()):
        print(f"{name:10} {info['count']:5} 条  {info['hz']:6.2f} Hz  无效状态 {info['invalid']}  {info['error'] or ''}")
    return not interrupted and all(r["count"] and not r["error"] and not r["invalid"] for r in results.values())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10, help="录制秒数，默认 10")
    parser.add_argument("--share-feedback", action="store_true", help="向同用户的一个键盘控制进程转发机器人反馈")
    mount = parser.add_mutually_exclusive_group()
    mount.add_argument("--held-force-code", type=int, choices=gripper.TRIAL_FORCES,
                       help="仅备注录制前夹持时使用的力码，不读取或改写夹爪参数")
    mount.add_argument("--fixed-tool", action="store_true",
                       help="仅备注使用固定夹具，仍记录滑块反馈，不能锁住其他进程")
    args = parser.parse_args(argv)
    try:
        positive_seconds(args.seconds)
    except ValueError as exc:
        parser.error(str(exc))
    output = Path(__file__).resolve().parent / "recordings" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    space = check_space(output, args.seconds, len(CAMERAS))
    print(f"预计三路原始图像 {space['estimated_video_bytes'] / 1e9:.2f} GB · 录制 {args.seconds:g} 秒", flush=True)
    Gst.init(None)
    nodes = video_nodes()
    sources = {"robot": robot_samples(share_feedback=args.share_feedback), "gripper": gripper_samples()}
    for i, serial in enumerate(CAMERAS):
        sources[f"camera_{i}"] = camera_samples(serial, nodes.get(serial))
    if not record(output, sources, args.seconds, share_feedback=args.share_feedback,
                  held_force_code=args.held_force_code, fixed_tool=args.fixed_tool):
        raise SystemExit("录制未完整通过，已有数据已保留，请查看 manifest.json 的中断和错误字段")


if __name__ == "__main__":
    main()
