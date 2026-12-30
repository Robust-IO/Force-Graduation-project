"""Read indexed host timestamps and encode 640×480 YUY2 without forcing a shared device clock."""

import json
import subprocess

import numpy as np

CAMERAS = ("camera_0", "camera_1", "camera_2")


def read_stream(folder, manifest, name):
    with (folder / f"{name}.jsonl").open() as file:
        data = [json.loads(line) for line in file]
    stat = manifest["streams"][name]
    if len(data) < 2 or len(data) != stat["count"] or stat["invalid"] or stat["error"]:
        raise ValueError(f"{name} 数据缺失、无效或条数不匹配")
    times = (
        np.array([r["timestamp"] for r in data], dtype=np.int64) - manifest["start_monotonic_ns"]
    ) / 1e9
    gaps = np.diff(times)
    if (gaps <= 0).any() or times[0] < 0 or times[-1] > manifest["duration_ns"] / 1e9:
        raise ValueError(f"{name} 时间顺序或区间错误")
    audit = {
        "count": len(data),
        "hz": float((len(times) - 1) / (times[-1] - times[0])),
        "max_gap_ms": float(gaps.max() * 1000),
        "first_s": float(times[0]),
        "last_s": float(times[-1]),
    }
    if name in CAMERAS:
        if (
            any(row[name] != i for i, row in enumerate(data))
            or (folder / f"{name}.yuy2").stat().st_size != len(data) * 614400
        ):
            raise ValueError(f"{name} 帧索引或视频大小错误")
        audit["nonconsecutive_sequences"] = int(
            np.count_nonzero(np.diff([r["sequence"] for r in data]) != 1)
        )
    return times, data, audit


def encode_video(source, target):
    subprocess.run(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-nostdin",
            "-n",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "yuyv422",
            "-video_size",
            "640x480",
            "-framerate",
            "30",
            "-i",
            str(source),
            "-c:v",
            "libx264",
            "-threads",
            "3",
            "-preset",
            "veryfast",
            "-g",
            "30",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "15",
            "-an",
            "-movflags",
            "+faststart",
            str(target),
        ],
        check=True,
    )
