"""Record independent FR5, EPG and color streams for ten seconds, without motion."""
from contextlib import closing, nullcontext
from datetime import datetime
import json
from pathlib import Path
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
from internal.heartbeat import CAMERAS, mark


def robot_samples():
    with socket.create_connection((IP, 20004), timeout=2) as sock, sock.makefile("rb") as stream:
        while True:
            packet = read_packet(stream)
            stamp = time.monotonic_ns()
            count, (joints, tcp, raw, reference), active = decode(packet)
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


def record(folder, sources, seconds=10):
    folder.mkdir(parents=True, exist_ok=False)
    ready = {name: threading.Event() for name in sources}
    start = None
    duration = int(seconds * 1e9)
    stop = threading.Event()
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
        start = time.monotonic_ns()
        wall = time.time_ns()
        print(f"开始采集 {seconds} 秒 · {folder}", flush=True)
        for worker in workers:
            worker.join()
    finally:
        stop.set()
        for worker in workers:
            worker.join()
    metadata = dict(start_monotonic_ns=start, start_unix_ns=wall, duration_ns=duration,
                    camera_format=CAPS, cameras={f"camera_{i}": s for i, s in enumerate(CAMERAS)},
                    streams=results, frame_bytes=SIZE, timestamp_unit="monotonic_ns")
    (folder / "manifest.json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + "\n")
    for name, info in sorted(results.items()):
        print(f"{name:10} {info['count']:5} 条  {info['hz']:6.2f} Hz  无效状态 {info['invalid']}  {info['error'] or ''}")
    return all(r["count"] and not r["error"] and not r["invalid"] for r in results.values())


if __name__ == "__main__":
    Gst.init(None)
    nodes = video_nodes()
    sources = {"robot": robot_samples(), "gripper": gripper_samples()}
    for i, serial in enumerate(CAMERAS):
        sources[f"camera_{i}"] = camera_samples(serial, nodes.get(serial))
    output = Path(__file__).resolve().parent / "recordings" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    if not record(output, sources):
        raise SystemExit("存在缺失或无效数据，已保留可用记录，请查看 manifest.json")
