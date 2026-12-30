"""FR5 Tz response check. Read feedback and three RGB cameras, never send commands."""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path

import wrench_check

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from 真实数据采集 import record

SECONDS = 30


def robot_rows():
    """Keep the two arrays and pose from the same 20004 packet."""
    source = wrench_check.samples(wrench_check.IP)
    try:
        for row in source:
            wrench_check.validate_row(row)
            row["timestamp"] = row["timestamp_monotonic_ns"]
            yield row
    finally:
        source.close()


def capture(folder: Path) -> bool:
    space = record.check_space(folder, SECONDS, 3)
    print(f"只读测试 · 三路 RGB 和 FR5 反馈 · 预计 {space['estimated_video_bytes'] / 1e9:.2f} GB")
    print("不控制机器人或夹爪，不写零点。软件不能锁定设备或代替现场安全措施。")
    print("正在等待相机与静止反馈，请保持无外部接触……", flush=True)
    record.Gst.init(None)
    nodes = record.video_nodes()
    cameras = list(record.CAMERAS)
    missing = [s for s in cameras if not nodes.get(s)]
    if missing:
        raise OSError("未找到彩色相机 " + ", ".join(missing))
    sources = {"robot": robot_rows()}
    for i, serial in enumerate(cameras):
        sources[f"camera_{i}"] = record.camera_samples(serial, nodes[serial])

    last = -1

    def countdown(elapsed):
        nonlocal last
        second = int(elapsed)
        if last == second or second >= SECONDS:
            return
        last = second
        if second < 4:
            cue = "基线 · 暂不接触"
        elif second < 26:
            cue = "自由记录 · 两个方向顺序不限，中间留出卸载段，无需赶时间"
        else:
            cue = "收尾 · 解除外载，保留静止段"
        print(f"  剩余 {SECONDS - second:2d} s  |  {cue}", flush=True)

    ok = record.record(folder, sources, SECONDS, progress=countdown, stop_on_error=True)
    print(f"原始记录保留于 {folder}", flush=True)
    return ok


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="默认只读录制 30 秒三机图像和 FR5 双路六维力，自动离线复盘。"
    )
    parser.add_argument("--review", type=Path, help="只复盘指定的 Tz 录制目录，不访问设备")
    parser.add_argument(
        "--baseline",
        nargs=2,
        type=float,
        metavar=("START", "END"),
        help="复盘时选择无接触基线，单位秒，默认 0.3 到 2.5",
    )
    args = parser.parse_args(argv)
    if args.baseline and not args.review:
        parser.error("--baseline 只用于 --review，避免意外启动录制")
    folder = args.review
    if folder is None:
        folder = HERE / "recordings" / datetime.now().strftime("tz_%Y%m%d_%H%M%S_%f")
        if not capture(folder):
            raise SystemExit("录制未完整通过。可用 --review 离线检查已有部分，不会自动重录。")
    from tz_report import review

    review(folder.resolve(), args.baseline or (0.3, 2.5))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        raise SystemExit(f"Tz 检查未完成 · {exc}") from exc
