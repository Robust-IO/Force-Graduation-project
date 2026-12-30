"""Offline dual-wrist hand-eye comparison with a shared split and frozen wrist geometry."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

from calibration_core import (
    check_distinct_poses,
    check_excitation,
    checked_transform,
    image_points,
    inverse,
    mean_pose,
    pose_error,
    project_points,
    transform,
    write_json,
)
from calibration_solve import board_poses, load_session, observations, session_cameras
from rigid_fit import pack, unpack

REFERENCE = Path(__file__).with_name("双腕重估_20261229.json")


def geometry(views):
    poses = list({v["sample_id"]: v["T_base_tool"] for v in views}.values())
    out = {"groups": len(poses)}
    if not poses:
        return out
    origin = poses[0]
    out["max_translation_from_first_mm"] = max(pose_error(origin, p)[0] * 1000 for p in poses)
    try:
        out.update(check_excitation(poses))
        out["excitation_sufficient"] = True
    except (ValueError, IndexError):
        out["excitation_sufficient"] = False
    return out


def quality(views, cameras, offsets, handeye, fixed):
    records, errors, grouped = [], [], {}
    for row in views:
        camera = cameras[row["camera"]]
        mounting = handeye @ offsets[row["camera"]]
        prediction = inverse(row["T_base_tool"] @ mounting) @ fixed
        points, pixels = row["pixels"]
        if ((prediction[:3, :3] @ points.T).T + prediction[:3, 3])[:, 2].min() <= 0:
            raise ValueError("预测标定板位于相机后方")
        error = project_points(points, prediction, camera) - pixels
        errors.append(error)
        grouped.setdefault(row["sample_id"], []).append(error)
        observed = row["T_base_tool"] @ mounting @ row["T_camera_board"]
        mm, angle = pose_error(fixed, observed)
        records.append(
            {
                "sample": row["sample_id"],
                "camera": row["camera"],
                "pixel_rms": float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
                "pixel_mean_xy": error.mean(axis=0).tolist(),
                "board_delta_base_mm": ((observed[:3, 3] - fixed[:3, 3]) * 1000).tolist(),
                "board_error_mm": mm * 1000,
                "board_error_deg": angle,
            }
        )
    if not records:
        return {"coverage": geometry(views), "views": []}
    groups = [
        {"sample": sid, "pixel_rms": float(np.sqrt(np.mean(np.sum(np.concatenate(e) ** 2, axis=1))))}
        for sid, e in grouped.items()
    ]
    worst = max(records, key=lambda r: r["pixel_rms"])
    return {
        "coverage": geometry(views),
        "views": records,
        "groups": groups,
        "pixel_rms": float(np.sqrt(np.mean(np.sum(np.concatenate(errors) ** 2, axis=1)))),
        "max_view_rms": worst["pixel_rms"],
        "worst_view": [worst["sample"], worst["camera"]],
        "worst_group": max(groups, key=lambda r: r["pixel_rms"]),
        "board_translation_rms_mm": float(np.sqrt(np.mean([v["board_error_mm"] ** 2 for v in records]))),
        "board_translation_max_mm": max(v["board_error_mm"] for v in records),
        "board_rotation_max_deg": max(v["board_error_deg"] for v in records),
    }


def fit(training, heldout, cameras, offsets):
    if not heldout or {v["sample_id"] for v in training} & {v["sample_id"] for v in heldout}:
        raise ValueError("需要独立且非空的留出组")
    all_ids = {v["sample_id"] for v in training + heldout}
    if len(all_ids) < 15:
        raise ValueError("至少需要15组有效姿态")
    poses = list({v["sample_id"]: v["T_base_tool"] for v in training}.values())
    check_excitation(poses)
    check_distinct_poses(poses)
    initial = None
    for name in sorted(offsets, key=lambda n: sum(v["camera"] == n for v in training), reverse=True):
        subset = [v for v in training if v["camera"] == name]
        if len(subset) < 3:
            continue
        try:
            check_excitation([v["T_base_tool"] for v in subset])
            rotation, translation = cv2.calibrateHandEye(
                [v["T_base_tool"][:3, :3] for v in subset],
                [v["T_base_tool"][:3, 3] for v in subset],
                [v["T_camera_board"][:3, :3] for v in subset],
                [v["T_camera_board"][:3, 3] for v in subset],
                method=cv2.CALIB_HAND_EYE_PARK,
            )
            initial = transform(rotation, translation) @ inverse(offsets[name])
            break
        except (ValueError, cv2.error):
            continue
    if initial is None:
        raise ValueError("训练组无法获得充分激励的 Park 初值")
    base_board = mean_pose(
        [v["T_base_tool"] @ initial @ offsets[v["camera"]] @ v["T_camera_board"] for v in training]
    )

    def objective(x):
        handeye, fixed = unpack(x[:6]), unpack(x[6:])
        residuals = []
        for row in training:
            points, pixels = row["pixels"]
            prediction = inverse(row["T_base_tool"] @ handeye @ offsets[row["camera"]]) @ fixed
            if ((prediction[:3, :3] @ points.T).T + prediction[:3, 3])[:, 2].min() <= 0:
                raise ValueError("联合优化预测标定板位于相机后方")
            residuals.append((project_points(points, prediction, cameras[row["camera"]]) - pixels).ravel())
        return np.concatenate(residuals)

    x0 = np.r_[pack(initial), pack(base_board)]
    before = objective(x0)
    opt = least_squares(objective, x0, x_scale="jac", max_nfev=150, ftol=1e-10, xtol=1e-10, gtol=1e-10)
    if (
        not opt.success
        or not np.isfinite(opt.x).all()
        or np.dot(opt.fun, opt.fun) > np.dot(before, before) + 1e-6
    ):
        raise ValueError("联合优化未收敛或训练误差增大")
    handeye, fixed = unpack(opt.x[:6]), unpack(opt.x[6:])
    return {
        "status": "diagnostic_only_no_deployment",
        "T_tool_anchor_camera": handeye.tolist(),
        "T_base_board": fixed.tolist(),
        "training": quality(training, cameras, offsets, handeye, fixed),
        "heldout": quality(heldout, cameras, offsets, handeye, fixed),
        "solver": {
            "nfev": opt.nfev,
            "initial_squared_error": float(before @ before),
            "final_squared_error": float(opt.fun @ opt.fun),
        },
    }


def solve(folder: Path):
    manifest, groups = load_session(Path(folder))
    if manifest.get("mode") != "handeye":
        raise ValueError("需要固定板的手眼会话")
    cameras = session_cameras(manifest, REFERENCE)
    stereo = checked_transform(json.loads(REFERENCE.read_text())["T_camera_0_camera_1"])
    training_ids = {g["sample_id"] for i, g in enumerate(groups) if i % 5}
    holdout_ids = {g["sample_id"] for i, g in enumerate(groups) if not i % 5}
    views, rejected = [], {}
    for name in ("camera_0", "camera_1"):
        if name not in cameras:
            continue
        poses, rejected[name] = board_poses(observations(groups, name), cameras[name])
        for row in poses.values():
            if "T_base_tool" in row:
                views.append(dict(row, camera=name, pixels=image_points(row["observation"])))
    training = [v for v in views if v["sample_id"] in training_ids]
    heldout = [v for v in views if v["sample_id"] in holdout_ids]
    report = {
        "status": "diagnostic_only_no_deployment",
        "session": str(Path(folder).resolve()),
        "reference": str(REFERENCE.resolve()),
        "training_ids": sorted(training_ids),
        "heldout_ids": sorted(holdout_ids),
        "rejected_views": rejected,
        "comparisons": {},
        "limitations": [
            "Shared group split; all optimizations and Park initialization use training only.",
            "Existing wrist-relative transform and intrinsics remain fixed.",
            "All reported transforms are diagnostic. No acceptance thresholds were relaxed.",
        ],
    }
    for name, offsets in (
        ("joint", {"camera_0": np.eye(4), "camera_1": stereo}),
        ("camera_0", {"camera_0": np.eye(4)}),
        ("camera_1", {"camera_1": np.eye(4)}),
    ):
        selected_training = [v for v in training if v["camera"] in offsets]
        selected_heldout = [v for v in heldout if v["camera"] in offsets]
        try:
            report["comparisons"][name] = fit(selected_training, selected_heldout, cameras, offsets)
        except (ValueError, cv2.error, IndexError) as exc:
            report["comparisons"][name] = {"status": "unavailable", "reason": str(exc)}
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.session.resolve()):
        parser.error("诊断结果请写到录制目录之外")
    report = solve(args.session)
    write_json(args.output, report)
    for name, item in report["comparisons"].items():
        if item["status"] == "unavailable":
            print(name, item["reason"])
        else:
            h = item["heldout"]
            print(
                name,
                f"heldout RMS {h['pixel_rms']:.3f} px, max {h['max_view_rms']:.3f} px",
                h["worst_view"],
            )
    print(args.output)


if __name__ == "__main__":
    main()
