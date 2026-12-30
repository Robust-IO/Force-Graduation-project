"""Read completed hand-eye samples during capture and report geometric diagnostics only."""

import argparse
import json
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np

from calibration_core import (
    checked_transform,
    image_points,
    inverse,
    pose_error,
    project_points,
    write_json,
)
from calibration_solve import board_poses, load_session, observations, session_cameras
from handeye_live import coverage

REFERENCE = Path(__file__).with_name("双腕重估_20261229.json")


def motion_checks(poses):
    """Rotation magnitude is invariant under conjugation by an unknown rigid hand-eye."""
    pairs = []
    for a, b in combinations(poses.values(), 2):
        arm = inverse(a["T_base_tool"]) @ b["T_base_tool"]
        visual = a["T_camera_board"] @ inverse(b["T_camera_board"])
        arm_mm, arm_angle = pose_error(np.eye(4), arm)
        camera_mm, camera_angle = pose_error(np.eye(4), visual)
        pairs.append(
            {
                "samples": [a["sample_id"], b["sample_id"]],
                "robot_rotation_deg": arm_angle,
                "camera_rotation_deg": camera_angle,
                "rotation_difference_deg": camera_angle - arm_angle,
                "robot_translation_mm": arm_mm * 1000,
                "camera_translation_mm": camera_mm * 1000,
                "translation_difference_mm": (camera_mm - arm_mm) * 1000,
                "near_translation": arm_angle <= 0.1 and camera_angle <= 0.1,
            }
        )
    angles = np.array([p["rotation_difference_deg"] for p in pairs])
    result = {"pairs": pairs, "coverage": coverage([p["T_base_tool"] for p in poses.values()])}
    if len(angles):
        result.update(
            rotation_abs_median_deg=float(np.median(abs(angles))),
            rotation_abs_max_deg=float(abs(angles).max()),
            worst_rotation_pair=pairs[int(abs(angles).argmax())]["samples"],
        )
    straight = [p for p in pairs if p["near_translation"] and p["robot_translation_mm"] >= 5]
    result["near_translation_pairs"] = straight
    result["translation_caveat"] = (
        "Translation magnitudes agree only for pure translation. The 0.1 degree filter is descriptive; "
        "residual rotation and the unknown camera lever arm can still affect the distance difference."
    )
    return result


def stillness(rows, name):
    """Compare common corner IDs within a burst, never count the earlier images as new poses."""
    result = []
    for row in rows:
        obs = row["cameras"][name].get("observation")
        if not obs or not row.get("before"):
            continue
        final = dict(zip(obs["ids"], obs["corners"]))
        for group in row["before"]:
            first = group[name].get("observation")
            if not first:
                continue
            pairs = [np.subtract(p, final[i]) for i, p in zip(first["ids"], first["corners"]) if i in final]
            if len(pairs) >= 12:
                result.append(
                    {
                        "sample": row["sample_id"],
                        "before_frame": group[name]["frame_number"],
                        "common": len(pairs),
                        "corner_rms_px": float(np.sqrt(np.mean(np.sum(np.square(pairs), axis=1)))),
                    }
                )
    return result


def pilot(folder: Path) -> dict:
    folder = Path(folder)
    manifest, rows = load_session(folder)
    if manifest.get("mode") != "handeye":
        raise ValueError("小批次诊断需要固定板的 handeye 会话")
    reference = json.loads(REFERENCE.read_text())
    cameras = session_cameras(manifest, REFERENCE)
    sets, wrists = {}, {}
    for name, camera in cameras.items():
        if camera["mount"] != "tool":
            continue
        poses, rejected = board_poses(observations(rows, name), camera)
        poses = {k: v for k, v in poses.items() if "T_base_tool" in v}
        sets[name] = poses
        wrists[name] = {
            "usable": len(poses),
            "rejected": rejected,
            "within_pose": stillness(rows, name),
            **motion_checks(poses),
        }
    stereo = []
    if {"camera_0", "camera_1"}.issubset(sets):
        known = checked_transform(reference["T_camera_0_camera_1"])
        for sid in sorted(sets["camera_0"].keys() & sets["camera_1"].keys()):
            first, second = sets["camera_0"][sid], sets["camera_1"][sid]
            measured = first["T_camera_board"] @ inverse(second["T_camera_board"])
            distance, angle = pose_error(known, measured)
            pixel_errors = []
            for name, view, predicted in (
                ("camera_0", first, known @ second["T_camera_board"]),
                ("camera_1", second, inverse(known) @ first["T_camera_board"]),
            ):
                points, pixels = image_points(view["observation"])
                error = project_points(points, predicted, cameras[name]) - pixels
                pixel_errors.append(float(np.sqrt(np.mean(np.sum(error**2, axis=1)))))
            stereo.append(
                {
                    "sample": sid,
                    "translation_error_mm": distance * 1000,
                    "rotation_error_deg": angle,
                    "cross_rms_px": pixel_errors,
                }
            )
    return {
        "status": "diagnostic_only_no_calibration",
        "session": str(folder.resolve()),
        "samples": len(rows),
        "reference": str(REFERENCE.resolve()),
        "wrists": wrists,
        "stereo": stereo,
        "limitations": [
            "All pairs share samples and are not independent validation measurements.",
            "Rotation comparison assumes a fixed board and rigid camera-to-flange mounting.",
            "A small rotation difference does not prove correct hand-eye translation.",
            "Stereo comparisons use the existing independent wrist-relative estimate, without fitting it.",
            "No deployable extrinsics are estimated. Formal hand-eye holdout gates remain unchanged.",
        ],
    }


def summary_lines(report: dict) -> list[str]:
    lines = [f"手眼诊断 · 已读 {report['samples']} 组 · 尚未求解或验收外参"]
    for name, info in report["wrists"].items():
        text = f"{name} 有效 {info['usable']} 组 · {info['coverage']}"
        if "rotation_abs_max_deg" in info:
            text += (
                f" · 两帧转角幅值差中位 {info['rotation_abs_median_deg']:.3f}°，"
                f"最大 {info['rotation_abs_max_deg']:.3f}° ({'/'.join(info['worst_rotation_pair'])})"
            )
        if info["within_pose"]:
            worst = max(info["within_pose"], key=lambda v: v["corner_rms_px"])
            text += f" · 组内角点漂移最大 {worst['corner_rms_px']:.3f} px ({worst['sample']})"
        lines.append(text)
        near = info["near_translation_pairs"]
        if near:
            largest = max(near, key=lambda p: abs(p["translation_difference_mm"]))
            lines.append(
                f"  近纯平移 {len(near)} 对，最大距离差 {largest['translation_difference_mm']:+.3f} mm，"
                "仍受微小旋转和相机力臂影响"
            )
    if report["stereo"]:
        checks = report["stereo"]
        pixels = np.array([v["cross_rms_px"] for v in checks]).max(axis=0)
        lines.append(
            f"双腕共视 {len(checks)} 组 · 既有相对变换交叉预测最大 RMS {pixels[0]:.3f} / {pixels[1]:.3f} px"
        )
    else:
        lines.append("尚无双腕有效共视组，无法核对腕间关系")
    lines.append("先看少量姿态的一致性。正式求解仍需每路至少15组和充分的非平行旋转，最终看留出验证。")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        result = pilot(args.session)
        if args.output:
            write_json(args.output, result)
        print("\n".join(summary_lines(result)))
    except (OSError, ValueError, KeyError, cv2.error) as exc:
        raise SystemExit(f"诊断未完成，原始记录保留 · {exc}") from exc


if __name__ == "__main__":
    main()
