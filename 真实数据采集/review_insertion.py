"""Offline review of a red USB-A trial. Original YUY2 and JSONL streams stay untouched."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np
from review_streams import CAMERAS, encode_video, read_stream
from usb_slip import THRESHOLDS, track

HERE = Path(__file__).resolve().parent


def loads(t, force):
    """Mark sustained loads only. The 1 N segmentation rule is not a robot safety setting."""
    ids = np.flatnonzero(force > 1.0)
    intervals = []
    for part in np.split(ids, np.flatnonzero(np.diff(t[ids]) > 0.04) + 1):
        if len(part) < 2 or t[part[-1]] - t[part[0]] < 0.25:
            continue
        i = part[force[part].argmax()]
        intervals.append(
            {
                "start_s": float(t[part[0]]),
                "end_s": float(t[part[-1]]),
                "peak_s": float(t[i]),
                "peak_N": float(force[i]),
            }
        )
    return intervals


def export_video(source, target, expected):
    encode_video(source, target)
    cap = cv2.VideoCapture(str(target))
    try:
        if not cap.isOpened() or abs(cap.get(cv2.CAP_PROP_FPS) - 30) > 0.001:
            raise ValueError(f"视频无法按 30 fps 读取 {target}")
        count = 0
        while cap.grab():
            count += 1
        if count != expected:
            raise ValueError(f"{target} 视频帧数异常")
    finally:
        cap.release()


def calculate(folder: Path, baseline, window, drop, code, *, allow_interrupted=False, skip_slip=False):
    meta = json.loads((folder / "manifest.json").read_text())
    if (
        (meta.get("interrupted") and not allow_interrupted)
        or meta["frame_bytes"] != 614400
        or meta.get("start_monotonic_ns") is None
        or "format=YUY2,width=640,height=480" not in meta["camera_format"]
    ):
        raise ValueError("需要完整的 640×480 YUY2 录制，中断录制须显式 --allow-interrupted")
    if code is not None and meta.get("operator_reported_grip_force_code") not in (None, code):
        raise ValueError("指定的力码与录制备注不一致")
    code = code if code is not None else meta.get("operator_reported_grip_force_code")
    fixed = meta.get("operator_reported_mount") == "fixture"
    if fixed and code is not None:
        raise ValueError("固定夹具不能同时备注闭合力码")
    if fixed:
        skip_slip = True
    stats = {}
    t, r, stats["robot"] = read_stream(folder, meta, "robot")
    gt, g, stats["gripper"] = read_stream(folder, meta, "gripper")
    cam = []
    for name in CAMERAS:
        axis, _, stats[name] = read_stream(folder, meta, name)
        cam.append(axis)
    requested_duration = meta["duration_ns"] / 1e9
    # All five native streams are retained. Playback ends at their common recorded boundary.
    duration = min(values["last_s"] for values in stats.values())
    if window is None:
        if not skip_slip:
            raise ValueError("滑移估计需要明确 --window，无法可靠估计时使用 --skip-slip")
        window = (0.0, duration)
    if not 0 <= window[0] <= baseline[0] < baseline[1] <= window[1] <= duration:
        raise ValueError("视觉窗口和静止基线超出本次录制时间")
    if drop is not None and not (0 <= drop < duration and (skip_slip or window[1] <= drop)):
        raise ValueError("只能跟踪掉落前的清晰画面")
    raw = np.array([x["wrench_raw"] for x in r], float)
    ref = np.array([x["wrench_reference"] for x in r], float)
    tcp = np.array([x["tcp_pose"] for x in r], float)
    if not all(x["ft_active"] for x in r) or not all(
        z.shape == (len(t), 6) and np.isfinite(z).all() for z in (ref, raw, tcp)
    ):
        raise ValueError("缺少激活的双路六维力或合法位姿")
    idx = (t >= baseline[0]) & (t < baseline[1])
    if (
        idx.sum() < 10
        or np.ptp(tcp[idx, :3], axis=0).max() > 0.1
        or np.ptp(np.unwrap(tcp[idx, 3:], period=360, axis=0), axis=0).max() > 0.05
    ):
        raise ValueError("基线至少需要 10 个静止样本")
    zero = np.median(ref[idx], axis=0)
    delta = ref - zero
    force = np.linalg.norm(delta[:, :3], axis=1)
    torque = np.linalg.norm(delta[:, 3:], axis=1)
    after = t >= baseline[1]
    windows = loads(t[after], force[after])
    if not windows:
        raise ValueError("未检出持续受力区间，请核对本次基线或任务")
    first = windows[0]["start_s"]
    advance = tcp[np.searchsorted(t, first), 0] - tcp[:, 0]
    states = np.array([x["gripper_state"]["status"] for x in g], int)
    position = np.array([x["gripper_state"]["position"] for x in g], int)
    changes = np.r_[0, np.flatnonzero((np.diff(states) != 0) | (np.diff(position) != 0)) + 1]
    events = [{"t": first, "label": "首次持续受力"}, {"t": float(t[force.argmax()]), "label": "合力峰值"}]
    for k, w in enumerate(windows[1:], 2):
        events.append({"t": w["start_s"], "label": f"第 {k} 段受力"})
    changed = np.flatnonzero(position != position[0])
    if len(changed):
        events.append({"t": float(gt[changed[0]]), "label": "位置码变化"})
    if drop is not None:
        events.extend(
            [
                {"t": drop - 0.5, "label": "掉落前"},
                {"t": drop, "label": "掉落画面"},
                {"t": min(drop + 1, duration), "label": "掉落后"},
            ]
        )
    if skip_slip:
        trace = np.full((2, 13), np.nan)
        trace[:, 0] = [0.0, duration]
    else:
        trace = track(folder, meta["cameras"], cam, baseline, window)
    good = np.isfinite(trace[:, 4])
    if not skip_slip and good.sum() < 10:
        raise ValueError("双腕红色交界有效帧过少")
    shifted = np.flatnonzero((trace[:, 0] >= first) & (trace[:, 4] >= 1.0))
    if len(shifted):
        events.append({"t": float(trace[shifted[0], 0]), "label": "相对位移达 1 mm"})
    for w in windows:
        i = np.searchsorted(t, w["peak_s"])
        w["peak_delta"] = delta[i].tolist()
        w["peak_torque_Nm"] = float(torque[(t >= w["start_s"]) & (t <= w["end_s"])].max())
        w["tcp_minus_x_mm_at_end"] = float(advance[np.searchsorted(t, w["end_s"])])
        nearby = trace[abs(trace[:, 0] - w["end_s"]) < 0.055, 4]
        w["seam_shift_at_end_mm"] = float(np.nanmedian(nearby)) if np.isfinite(nearby).any() else None
    pre_3 = t < 3.0
    metrics = {
        "session": folder.name,
        "interrupted": bool(meta.get("interrupted")),
        "requested_duration_s": requested_duration,
        "common_recorded_duration_s": duration,
        "longest_recorded_duration_s": max(values["last_s"] for values in stats.values()),
        "actual_outcome": "not_automatically_classified",
        "streams": stats,
        "operator_reported_grip_force_code": code,
        "operator_reported_mount": meta.get("operator_reported_mount"),
        "baseline_s": baseline,
        "baseline_reference": zero.tolist(),
        "baseline_tcp_span_mm": np.ptp(tcp[idx, :3], axis=0).tolist(),
        "force_peak_N": float(force.max()),
        "force_peak_s": float(t[force.argmax()]),
        "torque_peak_Nm": float(torque.max()),
        "first_3s_baseline_peak_N": float(
            np.linalg.norm(ref[:, :3] - np.median(ref[pre_3, :3], axis=0), axis=1).max()
        ),
        "contact_definition": "norm of reference force change > 1 N, gap <= 40 ms, duration >= 250 ms; offline marker only",
        "intervals": windows,
        "raw_ty_tz_identical": int(np.count_nonzero(raw[:, 4].view("uint64") == raw[:, 5].view("uint64"))),
        "reference_ty_tz_identical": int(np.count_nonzero(ref[:, 4] == ref[:, 5])),
        "reference_tz_range_Nm": [float(ref[:, 5].min()), float(ref[:, 5].max())],
        "gripper_fault_samples": sum(x["gripper_state"]["fault"] != 0 for x in g),
        "gDropSta_samples": int(np.count_nonzero(states & 2)),
        "current_raw_samples": sum("current_raw" in x["gripper_state"] for x in g),
        "current_raw_range": (
            [
                min(x["gripper_state"]["current_raw"] for x in g),
                max(x["gripper_state"]["current_raw"] for x in g),
            ]
            if all("current_raw" in x["gripper_state"] for x in g)
            else None
        ),
        "gripper_changes": [
            {"t": float(gt[i]), "position": int(position[i]), "status": hex(states[i])} for i in changes
        ],
        "visual_window_s": window,
        "manual_drop_s": drop,
        "valid_stereo_count": int(good.sum()),
        "track_count": len(trace),
        "stereo_status": (
            "disabled_fixed_tool"
            if fixed
            else "disabled_by_operator_rotation_or_occlusion"
            if skip_slip
            else "measured"
        ),
        "wrist_pair_max_gap_ms": None if skip_slip else 1000 * float(np.nanmax(abs(trace[:, 3]))),
        "max_housing_shift_px": [
            float(np.nanmax(a)) if np.isfinite(a).any() else None for a in trace[:, 7:9].T
        ],
        "seam_shift_last_200ms_mm": [
            float(np.nanmedian(col)) if np.isfinite(col).any() else None
            for col in trace[trace[:, 0] > window[1] - 0.2, 9:].T
        ],
        "last_tcp_minus_x_mm": float(advance[np.searchsorted(t, window[1], side="right") - 1]),
        "cautions": [
            "Controller reference axes and payload not independently validated",
            "The tape boundary shift is an apparent relative displacement, not insertion depth",
            "Three independent host reception clocks; no hardware exposure synchronization",
            "A deliberate interruption only shortens the recording; it does not prove task success",
        ],
    }
    payload = {
        "session": folder.name,
        "duration": duration,
        "interrupted": bool(meta.get("interrupted")),
        "requestedDuration": requested_duration,
        "stereoDisabled": skip_slip,
        "fixedTool": fixed,
        "gripForceCode": code,
        "rawDuplicate": metrics["raw_ty_tz_identical"] == len(r),
        "start": float(t[force.argmax()]),
        "cameras": [axis.tolist() for axis in cam],
        "robot": {
            "t": t.tolist(),
            "force": force.round(5).tolist(),
            "advance": advance.round(5).tolist(),
            "tcp": tcp.tolist(),
            "raw": raw.round(7).tolist(),
            "reference": ref.round(7).tolist(),
        },
        "grip": {
            "t": gt.tolist(),
            "code": position.tolist(),
            "status": states.tolist(),
            "current": [x["gripper_state"].get("current_raw") for x in g],
        },
        "slip": {
            "t": trace[:, 0].tolist(),
            "mm": [round(x, 4) if np.isfinite(x) else None for x in trace[:, 4]],
        },
        "events": sorted(events, key=lambda e: e["t"]),
        "bands": [[x["start_s"], x["end_s"]] for x in windows],
    }
    return metrics, trace, payload


def publish(target, metrics, trace, payload):
    (target / "summary.json").write_text(
        json.dumps(metrics, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    )
    header = (
        "time_s,camera0_frame,camera1_frame,pair_skew_s,shift_mm,front_edge_dy_px,rear_edge_dy_px,front_tool_px,rear_tool_px,"
        + ",".join(f"shift_threshold_{k}_mm" for k in THRESHOLDS)
    )
    np.savetxt(target / "stereo.csv", trace, delimiter=",", header=header, comments="", fmt="%.9g")
    if "robot" in payload:
        robot = payload["robot"]
        np.savetxt(
            target / "robot_review.csv",
            np.column_stack(
                [robot["t"], robot["force"], robot["advance"], robot["tcp"], robot["raw"], robot["reference"]]
            ),
            delimiter=",",
            comments="",
            fmt="%.9g",
            header="time_s,force_delta_N,tcp_minus_x_mm,x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg,"
            "raw_fx_N,raw_fy_N,raw_fz_N,raw_tx_Nm,raw_ty_Nm,raw_tz_Nm,"
            "ref_fx_N,ref_fy_N,ref_fz_N,ref_tx_Nm,ref_ty_Nm,ref_tz_Nm",
        )
        grip = payload["grip"]
        np.savetxt(
            target / "gripper_review.csv",
            np.column_stack(
                [
                    grip["t"],
                    grip["code"],
                    grip["status"],
                    [np.nan if v is None else v for v in grip["current"]],
                ]
            ),
            delimiter=",",
            comments="",
            fmt="%.9g",
            header="time_s,position_code,status,current_raw",
        )
    template = (HERE / "review_template.html").read_text()
    encoded = (
        json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        .replace("<", "\\u003c")
        .replace(">", "\\u003e")
        .replace("&", "\\u0026")
    )
    if template.count("__PAYLOAD__") != 1:
        raise ValueError("回放模板数据占位错误")
    (target / "index.html").write_text(template.replace("__PAYLOAD__", encoded))


def main():
    sys.path.insert(0, str(HERE.parent / "机械臂运动控制"))
    from internal.gripper import TRIAL_FORCES

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--baseline", type=float, nargs=2, required=True, help="接触前静止区间，秒")
    parser.add_argument("--window", type=float, nargs=2, help="双腕红胶带交界清晰可见的时间段，含基线")
    parser.add_argument("--drop", type=float, help="从画面确认的近似掉落时刻，秒")
    parser.add_argument(
        "--held-force-code", type=int, choices=TRIAL_FORCES, help="操作员确认的闭合力码"
    )
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--allow-interrupted", action="store_true", help="显式分析已中断但文件与时间轴完整的部分"
    )
    parser.add_argument(
        "--skip-slip", action="store_true", help="转动或遮挡使旧交界模型失效时，保留空白滑移曲线"
    )
    args = parser.parse_args()
    folder = args.session.resolve()
    dest = (args.output or HERE / "outputs" / folder.name).resolve()
    if dest.exists():
        raise FileExistsError(f"请选择新的输出路径 {dest}")
    if dest.is_relative_to(folder):
        raise ValueError("分析结果不能写入原始录制目录")
    cv2.setNumThreads(1)
    metrics, trace, payload = calculate(
        folder,
        args.baseline,
        args.window,
        args.drop,
        args.held_force_code,
        allow_interrupted=args.allow_interrupted,
        skip_slip=args.skip_slip,
    )
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as temp:
        stage = Path(temp) / "review"
        stage.mkdir()
        for key in CAMERAS:
            export_video(folder / f"{key}.yuy2", stage / f"{key}.mp4", metrics["streams"][key]["count"])
        publish(stage, metrics, trace, payload)
        if dest.exists():
            raise FileExistsError(dest)
        stage.rename(dest)
    print(f"已校验数据，合力峰值 {metrics['force_peak_N']:.2f} N，持续受力 {len(metrics['intervals'])} 段")
    print(dest / "index.html")


if __name__ == "__main__":
    main()
