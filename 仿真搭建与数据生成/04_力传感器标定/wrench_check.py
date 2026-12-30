"""Read-only FR5 force snapshots and same-pose comparisons. No robot RPC calls."""

import argparse
import json
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "机械臂运动控制"))
from internal.feedback_stream import feedback_socket
from internal.fr5 import IP, decode, read_packet

LIMITS = {
    "max_gap_s": 0.25,
    "tcp_motion_mm": 0.2,
    "angle_motion_deg": 0.1,
    "force_std_N": 0.2,
    "torque_std_Nm": 0.02,
    "force_drift_N": 0.3,
    "torque_drift_Nm": 0.03,
}


def wrapped_deg(a):
    return (np.asarray(a) + 180) % 360 - 180


def controller_seconds(clock):
    if len(clock) != 7 or not 0 <= clock[6] < 1000:
        raise ValueError("控制器时钟格式无效")
    date = datetime(*clock[:6], microsecond=clock[6] * 1000)
    return (date - datetime(2000, 1, 1)).total_seconds()


def decode_row(packet, stamp_ns, unix_ns):
    if len(packet) < 880:
        raise ValueError("需要 FR5 V3.9.3 完整状态帧")
    count, (joints, tcp, raw, reference), active = decode(packet)
    program, state, main, sub, mode = struct.unpack_from("<BBiiB", packet, 5)
    estop, done, _, queue, collision, _, si0, si1 = struct.unpack_from("<BiBiBiBB", packet, 549)
    return {
        "timestamp_monotonic_ns": stamp_ns,
        "timestamp_unix_ns": unix_ns,
        "controller_time": list(struct.unpack_from("<H5BH", packet, 871)),
        "frame": count,
        "joint_positions_deg": list(joints),
        "tcp_pose_mm_deg": list(tcp),
        "flange_pose_mm_deg": list(struct.unpack_from("<6d", packet, 112)),
        "tool_user": list(struct.unpack_from("<ii", packet, 432)),
        "wrench_raw": list(raw),
        "wrench_reference": list(reference),
        "ft_active": bool(active),
        "robot_mode": mode,
        "robot_stopped": program == 1 and state == 1 and done == 1 and queue == 0,
        "robot_fault": bool(main or sub or estop or collision or si0 or si1),
    }


def samples(ip):
    with feedback_socket(ip) as sock:
        sock.settimeout(LIMITS["max_gap_s"])
        with sock.makefile("rb") as stream:
            # shortcut: discard the initial 0.5 s backlog; source/host timing checks follow.
            ready_at = time.monotonic() + 0.5
            while True:
                packet = read_packet(stream)
                stamp, wall = time.monotonic_ns(), time.time_ns()
                if stamp / 1e9 >= ready_at:
                    yield decode_row(packet, stamp, wall)


def validate_row(row, previous=None):
    for name in (
        "joint_positions_deg",
        "tcp_pose_mm_deg",
        "flange_pose_mm_deg",
        "wrench_raw",
        "wrench_reference",
    ):
        values = np.asarray(row[name], dtype=float)
        if values.shape != (6,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{name} 应包含六个有限数值")
    if not row["ft_active"] or not row["robot_stopped"] or row["robot_fault"]:
        raise ValueError("要求力传感器激活，机器人停止且无故障")
    current_clock = controller_seconds(row["controller_time"])
    if previous is not None:
        gap = (row["timestamp_monotonic_ns"] - previous["timestamp_monotonic_ns"]) / 1e9
        source_gap = current_clock - controller_seconds(previous["controller_time"])
        if not 0 < gap <= LIMITS["max_gap_s"] or not 0 < source_gap <= LIMITS["max_gap_s"]:
            raise ValueError("反馈时间重复、倒退或中断超过 250 ms")
        if row["frame"] == previous["frame"]:
            raise ValueError("反馈帧计数未更新")
        if row["tool_user"] != previous["tool_user"]:
            raise ValueError("工具号或工件号在记录中改变")


def stats(values):
    a = np.asarray(values, dtype=float)
    edge = max(1, len(a) // 5)
    return {
        "mean": a.mean(axis=0).tolist(),
        "std": a.std(axis=0).tolist(),
        "min": a.min(axis=0).tolist(),
        "max": a.max(axis=0).tolist(),
        "last_minus_first": (a[-edge:].mean(axis=0) - a[:edge].mean(axis=0)).tolist(),
    }


def summarize(rows):
    if len(rows) < 30:
        raise ValueError("至少需要 30 个有效样本")
    previous = None
    for row in rows:
        validate_row(row, previous)
        previous = row
    duration = (rows[-1]["timestamp_monotonic_ns"] - rows[0]["timestamp_monotonic_ns"]) / 1e9
    if duration < 1.5:
        raise ValueError("至少需要 1.5 秒的稳定记录")
    source_duration = controller_seconds(rows[-1]["controller_time"]) - controller_seconds(
        rows[0]["controller_time"]
    )
    if abs(source_duration - duration) > 0.1:
        raise ValueError("控制器与主机经过时间不一致，可能存在积压数据")
    tcp = np.asarray([r["tcp_pose_mm_deg"] for r in rows])
    flange = np.asarray([r["flange_pose_mm_deg"] for r in rows])
    joints = np.asarray([r["joint_positions_deg"] for r in rows])
    motion = max(float(np.max(np.linalg.norm(a[:, :3] - a[0, :3], axis=1))) for a in (tcp, flange))
    angle = max(float(np.max(np.abs(wrapped_deg(a - a[0])))) for a in (tcp[:, 3:], flange[:, 3:], joints))
    if motion > LIMITS["tcp_motion_mm"] or angle > LIMITS["angle_motion_deg"]:
        raise ValueError(f"记录中检测到运动，最大位移 {motion:.3f} mm / 角度 {angle:.3f} 度")
    raw = stats([r["wrench_raw"] for r in rows])
    reference = stats([r["wrench_reference"] for r in rows])
    moments = np.array([r["wrench_raw"][4:] for r in rows])
    same = bool(np.array_equal(moments[:, 0], moments[:, 1]))
    warnings = []
    for prefix, data in (("", raw), ("reference ", reference)):
        for i, name in enumerate(("Fx", "Fy", "Fz", "Tx", "Ty", "Tz")):
            kind, unit = ("force", "N") if i < 3 else ("torque", "Nm")
            if data["std"][i] > LIMITS[f"{kind}_std_{unit}"]:
                warnings.append(f"{prefix}{name} 波动过大")
            if abs(data["last_minus_first"][i]) > LIMITS[f"{kind}_drift_{unit}"]:
                warnings.append(f"{prefix}{name} 首尾漂移过大")
    mean_pose = tcp.mean(axis=0)
    mean_pose[3:] = wrapped_deg(tcp[0, 3:] + wrapped_deg(tcp[:, 3:] - tcp[0, 3:]).mean(axis=0))
    return {
        "valid_baseline": not warnings,
        "warnings": warnings,
        "count": len(rows),
        "raw_ty_tz_identical": same,
        "raw_ty_changes": int(np.count_nonzero(np.diff(moments[:, 0]))),
        "channel_warning": "整段 raw Ty 与 Tz 相同，不能据此确认独立六轴" if same else None,
        "duration_s": duration,
        "feedback_hz": (len(rows) - 1) / duration,
        "controller_duration_s": source_duration,
        "max_motion_mm": motion,
        "max_angle_motion_deg": angle,
        "tool_user": rows[0]["tool_user"],
        "tcp_pose_mm_deg": mean_pose.tolist(),
        "wrench_raw": raw,
        "wrench_reference": reference,
    }


def capture(folder, source, seconds, label):
    if not np.isfinite(seconds) or not 2 <= seconds <= 60:
        raise ValueError("采样时长应在 2 到 60 秒之间")
    if not label.strip():
        raise ValueError("请填写本次负载和夹持状态的 label")
    folder.mkdir(parents=True, exist_ok=False)
    rows, error, report = [], None, {}
    try:
        with (folder / "samples.jsonl").open("x") as stream:
            for row in source:
                stream.write(json.dumps(row, allow_nan=False) + "\n")
                rows.append(row)
                validate_row(row, rows[-2] if len(rows) > 1 else None)
                if (row["timestamp_monotonic_ns"] - rows[0]["timestamp_monotonic_ns"]) / 1e9 >= seconds:
                    break
            else:
                raise ValueError("反馈流提前结束")
        report = summarize(rows)
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, struct.error, KeyboardInterrupt) as exc:
        error = str(exc) or type(exc).__name__
    finally:
        if hasattr(source, "close"):
            source.close()
    report.update(
        {
            "schema": 1,
            "label": label,
            "error": error,
            "valid_baseline": report.get("valid_baseline", False) and error is None,
            "limits": LIMITS,
            "sample_count": len(rows),
            "units": ["N", "N", "N", "Nm", "Nm", "Nm"],
            "raw_frame": "sensor_axes_unverified",
            "reference_frame": "controller_configuration_unknown",
            "hardware_zero_written": False,
        }
    )
    (folder / "summary.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    )
    return report


def load_snapshot(folder):
    saved = json.loads((folder / "summary.json").read_text())
    if saved.get("schema") != 1 or not saved.get("valid_baseline") or saved.get("error"):
        raise ValueError(f"{folder} 未通过基线质量检查")
    rows = [json.loads(line) for line in (folder / "samples.jsonl").read_text().splitlines()]
    fresh = summarize(rows)
    if not fresh["valid_baseline"]:
        raise ValueError(f"{folder} 原始数据未通过重新验证")
    return fresh


def compare(before, after, expected_force=None, expected_moment=None, source="raw"):
    if source not in ("raw", "reference"):
        raise ValueError("必须指定 raw 或 reference")
    if not before["valid_baseline"] or not after["valid_baseline"]:
        raise ValueError("只能比较通过质量检查的记录")
    a, b = np.asarray(before["tcp_pose_mm_deg"]), np.asarray(after["tcp_pose_mm_deg"])
    pose_mm = float(np.linalg.norm(a[:3] - b[:3]))
    pose_deg = float(np.max(np.abs(wrapped_deg(a[3:] - b[3:]))))
    if before["tool_user"] != after["tool_user"] or pose_mm > 0.5 or pose_deg > 0.2:
        raise ValueError("比较要求工具/工件号一致且位姿差不超过 0.5 mm / 0.2 度")
    channel = "wrench_" + source
    noise = np.hypot(before[channel]["std"], after[channel]["std"])
    result = {
        "response_source": source,
        "delta_raw": (np.asarray(after["wrench_raw"]["mean"]) - before["wrench_raw"]["mean"]).tolist(),
        "difference_noise_std": noise.tolist(),
        "delta_reference": (
            np.asarray(after["wrench_reference"]["mean"]) - before["wrench_reference"]["mean"]
        ).tolist(),
        "pose_difference_mm": pose_mm,
        "pose_difference_deg": pose_deg,
        "interpretation": "after_minus_before_at_same_pose",
    }
    if before["raw_ty_tz_identical"] and after["raw_ty_tz_identical"]:
        result["channel_warning"] = "两段原始 Ty 与 Tz 均完全相同，需先核实独立力矩通道"
        if source == "raw" and expected_moment is not None:
            raise ValueError(result["channel_warning"])
    delta = np.asarray(result["delta_" + source])
    for key, expected, sl in (
        ("force_response", expected_force, slice(0, 3)),
        ("moment_response", expected_moment, slice(3, 6)),
    ):
        if expected is None:
            continue
        expected = np.asarray(expected, dtype=float)
        if expected.shape != (3,) or not np.all(np.isfinite(expected)) or np.linalg.norm(expected) <= 0:
            raise ValueError("预期向量需为选定坐标系下的三个有限数值且非零")
        actual = delta[sl]
        magnitude = float(np.linalg.norm(actual))
        expected_size = float(np.linalg.norm(expected))
        detectable = magnitude > max(3 * float(np.linalg.norm(noise[sl])), 1e-9)
        angle = (
            float(np.degrees(np.arccos(np.clip(actual @ expected / (magnitude * expected_size), -1, 1))))
            if magnitude
            else None
        )
        gain = magnitude / expected_size
        result[key] = {
            "expected": expected.tolist(),
            "measured": actual.tolist(),
            "detectable": detectable,
            "angle_deg": angle,
            "magnitude_ratio": gain,
            "consistent_with_expected": bool(detectable and angle <= 15 and 0.8 <= gain <= 1.2),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("capture", help="只读记录固定姿态六维力基线")
    record.add_argument("--label", required=True, help="负载、夹持、线缆状态，如 empty_open / usb_12mm")
    record.add_argument("--seconds", type=float, default=5.0)
    record.add_argument("--ip", default=IP)
    record.add_argument("--output", type=Path)
    difference = commands.add_parser("compare", help="同姿态记录差值，可选已知载荷方向核对")
    difference.add_argument("before", type=Path)
    difference.add_argument("after", type=Path)
    difference.add_argument(
        "--source", choices=("raw", "reference"), default="raw", help="已知加载检查使用哪一组六维量"
    )
    difference.add_argument("--force", type=float, nargs=3, help="选定坐标系下新增已知外力 Fx Fy Fz，单位 N")
    difference.add_argument(
        "--moment", type=float, nargs=3, help="选定坐标系原点处新增已知力矩 Tx Ty Tz，单位 Nm"
    )
    args = parser.parse_args()
    try:
        if args.command == "capture":
            folder = args.output or Path(__file__).resolve().parent / "recordings" / datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )
            result = capture(folder, samples(args.ip), args.seconds, args.label)
            print(folder)
            valid = result["valid_baseline"]
        else:
            result = compare(
                load_snapshot(args.before), load_snapshot(args.after), args.force, args.moment, args.source
            )
            valid = all(
                result[k]["consistent_with_expected"]
                for k in ("force_response", "moment_response")
                if k in result
            )
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 0 if valid else 1
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"Error · {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
