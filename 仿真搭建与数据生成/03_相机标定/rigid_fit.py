"""Diagnostic stereo bundle adjustment with fixed intrinsics and held-out views."""

import argparse
import json
from datetime import UTC, datetime
from pathlib import Path

import cv2
import numpy as np
from calibration_core import (
    board,
    camera_matrix,
    check_distinct_poses,
    checked_transform,
    image_points,
    inverse,
    mean_pose,
    normalized_pixels,
    project_points,
    transform,
    write_json,
)
from calibration_solve import check_fixed_robot, load_session, session_cameras
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

NAMES = ("camera_0", "camera_1")
SCALE = np.array([0.01, 0.01, 0.01, 0.001, 0.001, 0.001])


def pack(pose):
    return np.r_[cv2.Rodrigues(pose[:3, :3])[0].ravel(), pose[:3, 3]] / SCALE


def unpack(value):
    value = np.asarray(value) * SCALE
    return transform(cv2.Rodrigues(value[:3])[0], value[3:])


def pnp(points, pixels, camera):
    if np.linalg.matrix_rank(points - points.mean(axis=0), tol=1e-8) < 2:
        raise ValueError("共线角点不能约束板位姿")
    ok, rotation, translation = cv2.solvePnP(points, normalized_pixels(pixels, camera), np.eye(3), None)
    if not ok:
        raise ValueError("PnP 未收敛")
    pose = transform(cv2.Rodrigues(rotation)[0], translation)
    if ((pose[:3, :3] @ points.T).T + pose[:3, 3])[:, 2].min() <= 0:
        raise ValueError("板位于相机后方")
    return pose


def residual(view, cameras, stereo, target):
    pose0, pose1 = unpack(target), unpack(stereo)
    pose1 = inverse(pose1) @ pose0
    errors = []
    for item, camera, pose in zip(view["data"], cameras, (pose0, pose1), strict=True):
        points, pixels = item
        if np.count_nonzero(camera["D"]) == 0:
            matrix, _ = camera_matrix(camera)
            projected = cv2.projectPoints(
                points.astype(float), cv2.Rodrigues(pose[:3, :3])[0], pose[:3, 3], matrix, None
            )[0].reshape(-1, 2)
        else:
            projected = project_points(points, pose, camera)
        errors.append((projected - pixels).ravel())
    return np.concatenate(errors)


def optimize(views, cameras, initial, fixed=False):
    stereo = pack(initial)
    targets = np.array([pack(view["poses"][0]) for view in views])
    count = 0 if fixed else 6
    x0 = np.r_[[] if fixed else stereo, targets.ravel()]
    lengths = [sum(len(points) * 2 for points, _ in view["data"]) for view in views]
    sparsity = lil_matrix((sum(lengths), len(x0)), dtype=int)
    start = 0
    for i, length in enumerate(lengths):
        sparsity[start : start + length, :count] = 1
        sparsity[start : start + length, count + 6 * i : count + 6 * i + 6] = 1
        start += length

    def evaluate(values):
        shared = stereo if fixed else values[:6]
        poses = values[count:].reshape(-1, 6)
        return np.concatenate([residual(view, cameras, shared, target) for view, target in zip(views, poses)])

    solution = least_squares(
        evaluate,
        x0,
        jac_sparsity=sparsity.tocsr(),
        x_scale="jac",
        ftol=1e-10,
        xtol=1e-10,
        gtol=1e-10,
        max_nfev=300,
    )
    if not solution.success or not np.isfinite(solution.x).all():
        raise ValueError(f"联合拟合未收敛 {solution.message}")
    fitted = unpack(stereo if fixed else solution.x[:6])
    fitted_targets = [unpack(value) for value in solution.x[count:].reshape(-1, 6)]
    for view, target in zip(views, fitted_targets):
        for (points, _), pose in zip(view["data"], (target, inverse(fitted) @ target)):
            if ((pose[:3, :3] @ points.T).T + pose[:3, 3])[:, 2].min() <= 0:
                raise ValueError("联合拟合得到相机后方的标定板")
    return (
        fitted,
        fitted_targets,
        {
            "initial_squared_pixel_error": float(np.dot(evaluate(x0), evaluate(x0))),
            "final_squared_pixel_error": float(np.dot(solution.fun, solution.fun)),
            "evaluations": solution.nfev,
            "termination": solution.message,
        },
    )


def rms(error):
    return float(np.sqrt(np.mean(np.sum(error.reshape(-1, 2) ** 2, axis=1))))


def quality(view, cameras, stereo):
    target0, target1 = view["poses"]
    predictions = (stereo @ target1, inverse(stereo) @ target0)
    own, cross = [], []
    for (points, pixels), camera, direct, other in zip(view["data"], cameras, view["poses"], predictions):
        own.append(rms(project_points(points, direct, camera) - pixels))
        cross.append(rms(project_points(points, other, camera) - pixels))
    _, targets, _ = optimize([view], cameras, stereo, fixed=True)
    error = residual(view, cameras, pack(stereo), pack(targets[0]))
    return {
        "sample_id": view["sample_id"],
        "corner_count": [len(d[0]) for d in view["data"]],
        "single_camera_rms_px": own,
        "cross_prediction_rms_px": cross,
        "joint_board_fit_rms_px": rms(error),
    }


def fit_views(views, cameras):
    if len(views) < 15:
        raise ValueError("至少需要 15 组完整共视样本")
    training = [v for i, v in enumerate(views) if i % 5]
    heldout = [v for i, v in enumerate(views) if not i % 5]
    distinct = check_distinct_poses([v["poses"][0] for v in training], minimum=8)
    initial = mean_pose([v["poses"][0] @ inverse(v["poses"][1]) for v in training])
    stereo, _, solver = optimize(training, cameras, initial)
    report = {}
    for label, subset in (("training", training), ("heldout", heldout)):
        report[label] = []
        for view in subset:
            item = quality(view, cameras, stereo)
            item["initial_cross_prediction_rms_px"] = quality(view, cameras, initial)["cross_prediction_rms_px"]
            report[label].append(item)
    warnings = []
    if any(min(q["corner_count"]) < 25 for group in report.values() for q in group):
        warnings.append("部分视图少于 25 角点，板位姿约束较弱，全部保留并报告")
    if any(max(q["single_camera_rms_px"]) > 1 for group in report.values() for q in group):
        warnings.append("存在单相机重投影误差大于 1 px 的观测")
    if any(max(q["cross_prediction_rms_px"]) > 2 or q["joint_board_fit_rms_px"] > 1 for q in report["heldout"]):
        warnings.append("留出组超过双向预测 2 px 或共同拟合 1 px 的诊断门槛")
    return {
        "schema_version": 1,
        "status": "diagnostic_candidate_requires_physical_validation",
        "T_camera_0_camera_1": stereo.tolist(),
        "baseline_mm": float(np.linalg.norm(stereo[:3, 3]) * 1000),
        "initial_T_camera_0_camera_1": initial.tolist(),
        "solver": solver,
        "distinct_training_poses": distinct,
        "warnings": warnings,
        **report,
    }


def validation(views, cameras, prior):
    """Freeze the first session's extrinsics, refitting only the board in a new session."""
    for name, camera in zip(NAMES, cameras):
        if any(
            camera[k] != prior["cameras"][name][k]
            for k in ("serial", "image_size", "K", "D", "distortion_model")
        ):
            raise ValueError(f"{name} 的串号、分辨率或内参改变，不能直接交叉验证")
    if not views:
        raise ValueError("新会话没有完整共视组")
    stereo = checked_transform(prior["T_camera_0_camera_1"])
    items = [quality(view, cameras, stereo) for view in views]
    warnings = []
    if len(items) < 15:
        warnings.append("完整共视组不足 15，结果仅供初步检查")
    failed = [
        r["sample_id"]
        for r in items
        if max(r["cross_prediction_rms_px"]) > 2 or r["joint_board_fit_rms_px"] > 1
    ]
    if failed:
        warnings.append(f"{len(failed)} 组超出双向预测 2 px 或共同拟合 1 px 诊断门槛")
    return {
        "schema_version": 1,
        "status": "independent_validation_only",
        "heldout": items,
        "reference_session": prior["source_session"],
        "T_camera_0_camera_1": stereo.tolist(),
        "baseline_mm": float(np.linalg.norm(stereo[:3, 3]) * 1000),
        "failed_views": failed,
        "warnings": warnings,
    }


def expand_corners(image, camera, observation):
    """Keep recorded corners. Accept extra one-marker detections near the original homography."""
    points, pixels = image_points(observation)
    matrix, coeff = camera_matrix(camera)
    if image is None or list(image.shape[::-1]) != camera["image_size"] or np.any(coeff):
        raise ValueError("补点要求对应分辨率的原始灰度图和零畸变双腕内参")
    target = board()
    params = cv2.aruco.CharucoParameters()
    params.minMarkers, params.cameraMatrix, params.distCoeffs = 1, matrix, coeff
    corners, ids, _, _ = cv2.aruco.CharucoDetector(target, params).detectBoard(image)
    h, _ = cv2.findHomography(points[:, :2], pixels)
    if ids is None or h is None:
        return points, pixels
    extra = ~np.isin(ids.ravel(), observation["ids"])
    if not extra.any():
        return points, pixels
    candidates = target.getChessboardCorners()[ids.ravel()[extra]]
    detected = corners.reshape(-1, 2)[extra]
    predicted = cv2.perspectiveTransform(candidates[:, None, :2], h)[:, 0]
    keep = np.linalg.norm(predicted - detected, axis=1) < 2
    return np.vstack([points, candidates[keep]]), np.vstack([pixels, detected[keep]])


def solve(folder, reference=None, expand=False, intrinsics_file=None):
    manifest, samples = load_session(folder)
    if manifest["mode"] != "rigid":
        raise ValueError("仅支持机械臂固定、标定板移动的 rigid 会话")
    _, robot_quality = check_fixed_robot(samples)
    calibrated = session_cameras(manifest, intrinsics_file)
    cameras = [calibrated[key] for key in NAMES]
    if expand and any(np.any(c["D"]) for c in cameras):
        raise ValueError("补点仅适用于零畸变原图；使用重估内参时请使用记录角点")
    views, excluded = [], []
    for sample in samples:
        sid = sample["sample_id"]
        try:
            items = [sample["cameras"][key] for key in NAMES]
            if any(not item.get("observation") or not item.get("board_stable") for item in items):
                raise ValueError("双腕没有共同稳定观测")
            if expand:
                data = []
                for item, cam in zip(items, cameras):
                    image_path = (folder / item["image"]).resolve()
                    if not image_path.is_relative_to(folder.resolve()):
                        raise ValueError("图像路径越过采样目录")
                    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
                    data.append(expand_corners(image, cam, item["observation"]))
            else:
                data = [image_points(item["observation"]) for item in items]
            poses = [pnp(points, pixels, camera) for (points, pixels), camera in zip(data, cameras)]
            views.append({"sample_id": sid, "data": data, "poses": poses})
        except (ValueError, KeyError, cv2.error) as exc:
            excluded.append({"sample_id": sid, "reason": str(exc)})
    if reference is not None:
        prior = json.loads(reference.read_text())
        if Path(prior["source_session"]).resolve() == folder.resolve():
            raise ValueError("独立验证必须使用另外一次采样会话")
        result = validation(views, cameras, prior)
    else:
        result = fit_views(views, cameras)
    result.update(
        source_session=str(folder.resolve()),
        captured_sample_count=len(samples),
        cameras={key: value for key, value in zip(NAMES, cameras)},
        excluded=excluded,
        robot_quality=robot_quality,
        created_utc=datetime.now(UTC).isoformat(),
        holdout_rule=(
            "every fifth complete stereo observation, including index zero"
            if reference is None
            else "all complete observations in a separate session"
        ),
        intrinsics=str(intrinsics_file.resolve()) if intrinsics_file else "fixed, no recalibration",
        corner_mode="recorded_plus_single_marker_checked" if expand else "recorded",
        transform_convention="T_camera_0_camera_1 maps camera_1 optical into camera_0 optical, metres",
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--intrinsics", type=Path, help="已通过留出检查的腕相机内参文件")
    parser.add_argument("--reference", type=Path, help="用之前的双腕联合解验证独立会话，不重新估计双腕变换")
    parser.add_argument(
        "--expand", action="store_true", help="保留原始角点，从零畸变双腕原图补充符合单应性的边缘角点"
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("输出已存在，请选择新文件")
    result = solve(args.session, args.reference, args.expand, args.intrinsics)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.output, result)
    print(f"诊断已保存 {args.output}，基线 {result['baseline_mm']:.3f} mm")
    for warning in result["warnings"]:
        print(f"Warning {warning}")


if __name__ == "__main__":
    main()
