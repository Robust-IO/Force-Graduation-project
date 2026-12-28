"""Read-only SO-101 hand-motion recording. No follower or clutch."""
import argparse
import csv
import math
import signal
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from internal import so101

DIRECTORY = Path(__file__).resolve().parent / "so101_speeds"
PERIOD = .01
HEADER = (
    "t_s", "elapsed_s", "dt_s", "master_x", "master_y", "master_z", "master_yaw",
    "yaw_segment", "tilt_deg", "j5_deg", "j1", "j2", "j3", "j4", "j5", "j6",
    "window_s", "vx_mm_s", "vy_mm_s", "vz_mm_s", "speed_mm_s", "rz_deg_s",
)


def speed(history):
    """Six sample intervals, using actual elapsed time and continuous heading."""
    if len(history) < 7:
        return (None,) * 6
    first, last = history[0], history[-1]
    dt = last.stamp - first.stamp
    velocity = tuple((b-a)/dt for a, b in zip(first.xyz, last.xyz))
    yaw_rate = None
    if all(s.tcp_yaw is not None for s in history):
        yaw_rate = (last.tcp_yaw - first.tcp_yaw) / dt
    return dt, *velocity, math.hypot(*velocity), yaw_rate


def record(stream, read, seconds, stopped):
    writer = csv.writer(stream)
    writer.writerow(HEADER)
    history = deque(maxlen=7)
    count = invalid = gaps = segment = 0
    start = due = report = time.monotonic()
    while not stopped() and due < start + seconds:
        time.sleep(max(0., due - time.monotonic()))
        if stopped() or time.monotonic() >= start + seconds:
            break
        sample = read()
        dt = sample.stamp - history[-1].stamp if history else None
        if dt is not None and dt <= 0:
            raise ValueError("采样时间未递增")
        if dt is not None and dt > 3 * PERIOD:
            history.clear()
            gaps += 1
        if sample.tcp_yaw is None:
            invalid += 1
        elif not history or history[-1].tcp_yaw is None:
            segment += 1
        history.append(sample)
        rates = speed(history)
        elapsed = sample.stamp - start
        writer.writerow((sample.stamp, elapsed, dt, *sample.xyz, sample.tcp_yaw,
                         segment if sample.tcp_yaw is not None else None, sample.tilt,
                         sample.degrees[4], *sample.raw, *rates))
        count += 1
        if sample.stamp >= report:
            stream.flush()
            xyz = ", ".join(f"{x:.1f}" for x in sample.xyz)
            yaw = "无效，请调回竖直向下" if sample.tcp_yaw is None else f"{sample.tcp_yaw:.1f}°"
            print(f"{elapsed:5.1f}/{seconds:g} s · {count} 帧 · XYZ ({xyz}) mm · Rz {yaw} · 倾角 {sample.tilt:.1f}°",
                  flush=True)
            report += 1.
        due += PERIOD
        if due < sample.stamp:
            due = sample.stamp + PERIOD
    stream.flush()
    print(f"已记录 {count} 帧 · Rz 无效 {invalid} 帧 · 超过 30 ms 的采样间隔 {gaps} 次", flush=True)


def main():
    parser = argparse.ArgumentParser(description="只读幻尔 SO-101 虚拟 TCP 和 Rz，不连接 FR5 或夹爪")
    parser.add_argument("--seconds", type=float, default=60., help="记录时长，默认 60 秒，可按 Ctrl+C 提前结束")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds 必须是正的有限数")
    stop = False

    def finish(*_):
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, finish)

    try:
        calibration = so101.load_calibration()
        decoder = so101.Decoder(calibration)
        with so101.leader(calibration) as (port, bus):
            DIRECTORY.mkdir(parents=True, exist_ok=True)
            path = DIRECTORY / datetime.now().strftime("so101_%Y%m%d_%H%M%S_%f.csv")
            with path.open("x", encoding="utf-8", newline="") as stream:
                print(f"只读 SO-101 · 开始记录，无需按 F · Ctrl+C 提前保存\n{path}", flush=True)
                record(stream, lambda: decoder.decode(so101.positions(port, bus)), args.seconds, lambda: stop)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f"SO-101 记录中断 · {exc}\n")
    print(f"已保存 · {path}")


if __name__ == "__main__":
    main()
