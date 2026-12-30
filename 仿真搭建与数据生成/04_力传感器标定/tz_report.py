"""Offline Tz response screening. Signal polarity never labels the operator's motion."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime
from pathlib import Path

import numpy as np
import wrench_check as wc

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from 真实数据采集.review_streams import CAMERAS, encode_video, read_stream


def segments(t, delta, threshold):
    """Find sustained excursions of either sign, allowing short dips into the noise band."""
    z = delta[:, 5]
    radius = min(12, max(1, round(0.04 / np.median(np.diff(t)))))
    window = np.lib.stride_tricks.sliding_window_view(np.pad(z, radius, mode="edge"), 2 * radius + 1)
    smooth = np.median(window, axis=1)
    ids = np.flatnonzero(abs(smooth) >= threshold)
    edges = (np.diff(t[ids]) > 0.12) | (np.diff(np.sign(smooth[ids])) != 0)
    events = []
    for run in np.split(ids, np.flatnonzero(edges) + 1):
        if len(run) < 4 or t[run[-1]] - t[run[0]] < 0.18:
            continue
        peak = run[abs(smooth[run]).argmax()]
        events.append(
            {
                "start_s": float(t[run[0]]),
                "end_s": float(t[run[-1]]),
                "peak_s": float(t[peak]),
                "peak_delta_Nm": float(smooth[peak]),
                "median_delta_wrench": np.median(delta[run], axis=0).tolist(),
                "peak_force_delta_N": float(np.linalg.norm(delta[run, :3], axis=1).max()),
            }
        )
    for i, event in enumerate(events):
        end = events[i + 1]["start_s"] if i + 1 < len(events) else t[-1]
        idx = (t > event["end_s"]) & (t <= end) & (abs(smooth) <= 0.6 * threshold)
        rest = t[idx]
        event["returned"] = any(
            len(chunk) > 1 and chunk[-1] - chunk[0] >= 0.3
            for chunk in np.split(rest, np.flatnonzero(np.diff(rest) > 0.05) + 1)
        )
    return events


def analyze(t, rows, baseline):
    if len(rows) != len(t) or len(t) < 30 or not np.isfinite(t).all() or (np.diff(t) <= 0).any():
        raise ValueError("机器人时序无效或样本太少")
    a, b = baseline
    sel = (t >= a) & (t < b)
    if not (0 <= a < b <= t[-1]) or b - a < 1 or sel.sum() < 20:
        raise ValueError("请在已有记录内选至少 1 秒的静止、无外载区间作为基线")
    warnings = []
    previous = None
    for row in rows:
        if row["timestamp"] != row["timestamp_monotonic_ns"]:
            raise ValueError("主机时间戳不一致")
        try:
            wc.validate_row(row, previous)
        except ValueError as exc:
            wc.validate_row(row)  # Reject invalid samples but retain valid samples after a time gap.
            if str(exc) not in warnings:
                warnings.append(str(exc))
        previous = row
    controller_dt = wc.controller_seconds(rows[-1]["controller_time"]) - wc.controller_seconds(
        rows[0]["controller_time"]
    )
    if abs(controller_dt - (t[-1] - t[0])) > 0.1:
        warnings.append("控制器与主机时间跨度相差超过 100 ms")
    raw = np.array([row["wrench_raw"] for row in rows], float)
    ref = np.array([row["wrench_reference"] for row in rows], float)
    tcp, flange, joints = [
        np.asarray([r[k] for r in rows])
        for k in ("tcp_pose_mm_deg", "flange_pose_mm_deg", "joint_positions_deg")
    ]
    mm = max(float(np.linalg.norm(p[:, :3] - p[0, :3], axis=1).max()) for p in (tcp, flange))
    deg = max(float(np.abs(wc.wrapped_deg(p - p[0])).max()) for p in (tcp[:, 3:], flange[:, 3:], joints))
    if mm > wc.LIMITS["tcp_motion_mm"] or deg > wc.LIMITS["angle_motion_deg"]:
        warnings.append(f"姿态有变化，最大位移 {mm:.3f} mm，角度 {deg:.3f}°，需排查运动影响")
    zero = np.median(ref[sel], axis=0)
    delta = ref - zero
    base = delta[sel, 5]
    sigma = float(1.4826 * np.median(abs(base)))
    threshold = max(0.025, 5 * sigma)
    if np.ptp(base) > max(0.04, 6 * sigma) or np.std(base) > wc.LIMITS["torque_std_Nm"]:
        warnings.append("基线 Tz 波动偏大，建议从录像另选一段无接触基线")
    drift = float(np.median(delta[t >= t[-1] - 1, 5]))
    if abs(drift) >= threshold:
        warnings.append("末秒未回到基线附近，检查是否已卸载、是否漂移")
    events = segments(t, delta, threshold)
    pos = sum(e["peak_delta_Nm"] > 0 for e in events)
    neg = len(events) - pos
    raw_same, ref_same = [
        int(np.count_nonzero(x[:, 4].view("uint64") == x[:, 5].view("uint64"))) for x in (raw, ref)
    ]
    if ref_same == len(rows):
        warnings.append("参考 Ty 和 Tz 全程相同，不能作为独立响应证据")
    elif events and np.std(delta[:, 4]) > 1e-6 and abs(np.corrcoef(delta[:, 4:6].T)[0, 1]) > 0.995:
        warnings.append("参考 Ty 与 Tz 高度相关，需排查耦合或重复")
    if any(not e["returned"] for e in events):
        warnings.append("部分响应后未检出持续 0.3 秒的回零段，请对照录像")
    if not pos or not neg:
        result = "仅检出单向响应" if events else "未检出持续响应"
    elif min(pos, neg) < 2:
        result = "检出双向响应，重复性证据有限"
    else:
        result = "检出重复的双向响应"
    return {
        "result": result,
        "warnings": warnings,
        "baseline_s": [a, b],
        "baseline": zero.tolist(),
        "baseline_sigma_Nm": sigma,
        "threshold_Nm": threshold,
        "last_second_delta_Nm": drift,
        "events": events,
        "positive": pos,
        "negative": neg,
        "raw_ty_tz_equal_count": raw_same,
        "reference_ty_tz_equal_count": ref_same,
        "reference_range_Nm": [float(ref[:, 5].min()), float(ref[:, 5].max())],
        "max_motion_mm": mm,
        "max_motion_deg": deg,
        "tool_user": rows[0]["tool_user"],
        "web_ft_frame_reported": "Tool",
        "reference_frame_verified": False,
        "direction_verified": False,
        "absolute_gain_verified": False,
    }


def review(folder: Path, baseline, *, out_root=None) -> Path:
    meta = json.loads((folder / "manifest.json").read_text())
    if set(meta.get("streams", {})) != {"robot", *CAMERAS}:
        raise ValueError("请选择 tz-test 生成的 FR5 和三机目录")
    if (
        meta.get("start_monotonic_ns") is None
        or meta.get("frame_bytes") != 614400
        or "format=YUY2,width=640,height=480" not in meta.get("camera_format", "")
    ):
        raise ValueError("未开始录制或不是对应的 YUY2 格式")
    stats = {}
    t, rows, stats["robot"] = read_stream(folder, meta, "robot")
    result = analyze(t, rows, baseline)
    result.update(session=folder.name, streams=stats, interrupted=bool(meta.get("interrupted")))
    warnings = result["warnings"]
    if stats["robot"]["max_gap_ms"] > 100 or t[0] > 0.1:
        warnings.append("机器人反馈有超过 100 ms 的空档，请核对时间轴")
    if result["interrupted"] or t[-1] < meta["duration_ns"] / 1e9 - 0.25:
        warnings.append("录制提前结束，只分析已保存部分")
    cams = []
    for name in CAMERAS:
        axis, _, stat = read_stream(folder, meta, name)
        stats[name] = stat
        cams.append(axis.tolist())
        if (
            stat["max_gap_ms"] > 120
            or stat["nonconsecutive_sequences"]
            or axis[0] > 0.25
            or axis[-1] < t[-1] - 0.25
        ):
            warnings.append(name + " 帧号或时序存在缺口，核对视频")
    out_root = Path(out_root or HERE / "outputs")
    out_root.mkdir(exist_ok=True, parents=True)
    dest = out_root / f"{folder.name}_review_{datetime.now():%Y%m%d_%H%M%S_%f}"
    ref = np.asarray([r["wrench_reference"] for r in rows])
    raw = np.asarray([r["wrench_raw"] for r in rows])
    print(f"参考 Tz · {result['result']} · 正 {result['positive']} 段，负 {result['negative']} 段")
    for event in result["events"]:
        print(f"  {event['start_s']:.2f}–{event['end_s']:.2f} s  ΔTz {event['peak_delta_Nm']:+.3f} N·m")
    print("符号来自传感器。对应手的方向和实际卸载时刻需看录像，绝对增益未标定。", flush=True)
    with tempfile.TemporaryDirectory(dir=out_root) as tmp:
        stage = Path(tmp)
        videos = bool(shutil.which("ffmpeg"))
        if videos:
            print("原始数据已保存，正在生成三机回放……", flush=True)
            try:
                for name in CAMERAS:
                    encode_video(folder / f"{name}.yuy2", stage / f"{name}.mp4")
            except (OSError, subprocess.CalledProcessError):
                videos = False
        if not videos:
            warnings.append("FFmpeg 未找到或编码失败，仅生成曲线，原始 YUY2 保留")
        np.savetxt(
            stage / "wrench.csv",
            np.column_stack((t, raw, ref, ref - result["baseline"])),
            delimiter=",",
            comments="",
            fmt="%.10g",
            header="time_s,"
            + ",".join(
                f"{kind}_{axis}"
                for kind in ("raw", "reference", "delta")
                for axis in ("fx", "fy", "fz", "tx", "ty", "tz")
            ),
        )
        data = dict(
            result,
            cameras=cams,
            hasVideo=videos,
            duration=float(t[-1]),
            robot={"t": t.tolist(), "raw": raw.tolist(), "reference": ref.tolist()},
        )
        template = (HERE / "tz_view.html.in").read_text()
        encoded = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        )
        if template.count("__PAYLOAD__") != 1:
            raise ValueError("回放模板缺少数据占位符")
        (stage / "index.html").write_text(template.replace("__PAYLOAD__", encoded))
        (stage / "summary.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        )
        stage.rename(dest)
    for msg in warnings:
        print("注意 ·", msg)
    print("离线回放", dest / "index.html", flush=True)
    return dest
