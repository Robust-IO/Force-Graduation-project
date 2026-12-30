"""Offline diagnostic for the three 2026-12-29 static images, never hand-eye calibration."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from calibration_core import (
    board,
    inverse,
    normalized_pixels,
    pose_error,
    project_points,
    transform,
)


def correspondences(image, camera_index):
    target = board()
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _, _ = cv2.aruco.CharucoDetector(target).detectBoard(gray)
    if ids is not None and len(ids) >= 12 and not target.checkCharucoCornersCollinear(ids):
        return (
            target.getChessboardCorners()[ids.ravel()],
            corners.reshape(-1, 2),
            {"method": "charuco", "charuco_ids": ids.ravel().tolist()},
        )
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    markers, marker_ids, _ = cv2.aruco.ArucoDetector(target.getDictionary(), parameters).detectMarkers(gray)
    if marker_ids is not None and len(marker_ids) >= 4:
        objects = dict(zip(target.getIds(), target.getObjPoints()))
        valid = [(int(i), c) for i, c in zip(marker_ids.ravel(), markers) if int(i) in objects]
        if len(valid) >= 4:
            return (
                np.concatenate([objects[i] for i, _ in valid]),
                np.concatenate([c for _, c in valid]).reshape(-1, 2),
                {
                    "method": "aruco_marker_corners",
                    "marker_ids": [i for i, _ in valid],
                    "warning": "partial board, reduced vertical span",
                },
            )
    if camera_index != 2 or image.shape[:2] != (720, 1280):
        raise ValueError("没有足够二维分布的已识别标定板点")

    # shortcut: this manually selected ROI is specific to these fixed D405 images.
    quad = np.float32([[686, 590], [850, 625], [779, 728], [558, 667]])
    destination = np.float32([[0, 0], [450, 0], [450, 600], [0, 600]])
    initial = cv2.getPerspectiveTransform(quad, destination)
    rectified = cv2.warpPerspective(gray, initial, (450, 600))
    template = target.generateImage((1200, 900), marginSize=0)
    solutions, scores = [], {}
    for turns in (1, 3):
        rotated = cv2.resize(np.rot90(template, turns), (450, 600))
        try:
            score, correction = cv2.findTransformECC(
                rotated,
                rectified,
                np.eye(3, dtype=np.float32),
                cv2.MOTION_HOMOGRAPHY,
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-6),
                None,
                5,
            )
        except cv2.error:
            scores[str(turns)] = None
            continue
        scores[str(turns)] = float(score)
        solutions.append((score, turns, correction))
    solutions.sort(key=lambda item: item[0], reverse=True)
    if (
        not solutions
        or solutions[0][0] < 0.65
        or (len(solutions) > 1 and solutions[0][0] - solutions[1][0] < 0.1)
    ):
        raise ValueError(f"D405 模板匹配不足或方向不明确 {scores}")
    score, turns, correction = solutions[0]
    objects = target.getChessboardCorners()
    if turns == 1:
        template_points = np.stack([objects[:, 1] / 0.135 * 450, (0.18 - objects[:, 0]) / 0.18 * 600], axis=1)
    else:
        template_points = np.stack([(0.135 - objects[:, 1]) / 0.135 * 450, objects[:, 0] / 0.18 * 600], axis=1)
    pixels = cv2.perspectiveTransform(
        template_points.astype(np.float32).reshape(-1, 1, 2), np.linalg.inv(initial) @ correction
    )
    visible = (pixels[:, 0, 0] > 4) & (pixels[:, 0, 0] < 1275) & (pixels[:, 0, 1] > 4) & (pixels[:, 0, 1] < 715)
    objects, pixels = objects[visible], pixels[visible]
    initial_pixels = pixels.copy()
    cv2.cornerSubPix(
        gray, pixels, (2, 2), (-1, -1), (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 60, 0.001)
    )
    displacement = np.linalg.norm(pixels - initial_pixels, axis=2)
    return (
        objects,
        pixels.reshape(-1, 2),
        {
            "method": "manual_roi_template_ecc_then_checker_intersections",
            "warning": "no decoded ArUco IDs, diagnostic template correspondence only",
            "manual_roi_pixels": quad.tolist(),
            "ecc_score": float(score),
            "template_ccw_quarter_turns": turns,
            "orientation_scores": scores,
            "subpixel_shift_median_px": float(np.median(displacement)),
            "subpixel_shift_max_px": float(np.max(displacement)),
            "charuco_ids_from_template": np.flatnonzero(visible).tolist(),
        },
    )


def fit_pose(objects, pixels, camera):
    objects = np.asarray(objects, dtype=np.float64)
    pixels = np.asarray(pixels, dtype=np.float64)
    if len(objects) < 12 or np.linalg.matrix_rank(objects[:, :2] - objects[:, :2].mean(axis=0)) != 2:
        raise ValueError("点数或二维分布不足")
    rays = normalized_pixels(pixels, camera)
    ok, rotations, translations, errors = cv2.solvePnPGeneric(
        objects, rays, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE
    )
    if not ok:
        raise ValueError("平面位姿求解失败")
    candidates = []
    for rotation, translation in zip(rotations, translations):
        pose = transform(cv2.Rodrigues(rotation)[0], translation)
        if np.all(((pose[:3, :3] @ objects.T).T + pose[:3, 3])[:, 2] > 0):
            error = project_points(objects, pose, camera) - pixels
            candidates.append((float(np.sqrt(np.mean(np.sum(error**2, axis=1)))), rotation, translation))
    if not candidates:
        raise ValueError("所有位姿候选都存在相机后方点")
    candidates.sort(key=lambda item: item[0])
    rotation, translation = cv2.solvePnPRefineLM(
        objects, rays, np.eye(3), None, candidates[0][1], candidates[0][2]
    )
    pose = transform(cv2.Rodrigues(rotation)[0], translation)
    predicted = project_points(objects, pose, camera)
    residual = np.linalg.norm(predicted - pixels, axis=1)
    if not np.all(np.isfinite(residual)) or np.sqrt(np.mean(residual**2)) > 3:
        raise ValueError("重投影误差超过本次粗诊断 3 px 上限")
    return (
        pose,
        predicted,
        {
            "point_count": len(objects),
            "reprojection_rms_px": float(np.sqrt(np.mean(residual**2))),
            "reprojection_p95_px": float(np.percentile(residual, 95)),
            "reprojection_max_px": float(np.max(residual)),
            "initial_planar_candidates_rms_px": [c[0] for c in candidates],
            "initial_planar_candidates_normalized_errors": np.asarray(errors).ravel().tolist(),
        },
    )


def self_test():
    camera = {
        "K": [[650.0, 0.0, 630.0], [0.0, 653.0, 350.0], [0.0, 0.0, 1.0]],
        "D": [0.0] * 5,
        "distortion_model": "inverse_brown_conrady",
        "image_size": [1280, 720],
    }
    expected = transform(cv2.Rodrigues(np.array([0.3, -0.2, 0.5]))[0], [0.02, -0.01, 0.5])
    objects = board().getChessboardCorners()
    pixels = project_points(objects, expected, camera)
    actual, _, quality = fit_pose(objects, pixels, camera)
    delta_m, delta_deg = pose_error(expected, actual)
    assert delta_m < 1e-6 and delta_deg < 0.001, (delta_m, delta_deg)
    assert quality["reprojection_rms_px"] < 0.001
    assert np.allclose(expected @ inverse(expected), np.eye(4), atol=1e-10)
    try:
        fit_pose(objects[:11], pixels[:11], camera)
    except ValueError:
        pass
    else:
        raise AssertionError("collinear or too few correspondences were accepted")
    print("self-test passed, synthetic projection and frame composition only")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if args.input is None or args.output is None:
        parser.error("需要 --input 和 --output")
    cameras = json.loads((args.input / "intrinsics.json").read_text())["cameras"]
    for camera in cameras.values():
        camera["distortion_model"] = camera["distortion_model"].removeprefix("distortion.")
    args.output.mkdir(parents=True, exist_ok=False)
    report = {
        "status": "static_diagnostic_only_not_calibration",
        "source": str(args.input),
        "board": {"squares": [12, 9], "square_m": 0.015, "marker_m": 0.01125, "dictionary": "DICT_5X5_100"},
        "transform_convention": "T_parent_child maps child coordinates into parent, translation in metres",
        "camera_convention": "OpenCV optical +X right, +Y down, +Z forward",
        "intrinsics_source": "RealSense factory values from the exact saved stream profile",
        "frames": [],
        "repeatability": {},
    }
    previous = {}
    for suffix in ("", "_15", "_19"):
        frame, poses = {"suffix": suffix, "cameras": {}, "pairs": {}}, {}
        for i in range(3):
            key = f"camera_{i}"
            image = cv2.imread(str(args.input / f"{key}{suffix}.png"))
            if image is None:
                raise ValueError(f"缺少 {key}{suffix}.png")
            objects, pixels, method = correspondences(image, i)
            pose, predicted, quality = fit_pose(objects, pixels, cameras[key])
            poses[key] = pose
            result = {
                **method,
                **quality,
                "T_camera_board": pose.tolist(),
                "T_board_camera": inverse(pose).tolist(),
                "camera_position_in_board_mm": (inverse(pose)[:3, 3] * 1000).tolist(),
                "serial": cameras[key]["serial"],
                "sdk_serial": cameras[key]["sdk_serial"],
            }
            frame["cameras"][key] = result
            if key not in previous:
                previous[key] = pose
                report["repeatability"][key] = []
            distance, angle = pose_error(previous[key], pose)
            report["repeatability"][key].append(
                {
                    "suffix": suffix,
                    "translation_from_first_mm": distance * 1000,
                    "rotation_from_first_deg": angle,
                    "camera_center_from_first_mm": float(
                        np.linalg.norm(inverse(previous[key])[:3, 3] - inverse(pose)[:3, 3]) * 1000
                    ),
                }
            )
            for observed, projected in zip(pixels, predicted):
                a, b = tuple(np.rint(observed).astype(int)), tuple(np.rint(projected).astype(int))
                cv2.circle(image, a, 3, (0, 255, 0), 1)
                cv2.drawMarker(image, b, (0, 0, 255), cv2.MARKER_CROSS, 5, 1)
            cv2.putText(
                image,
                f"DIAGNOSTIC ONLY  RMS {quality['reprojection_rms_px']:.2f} px",
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )
            if not cv2.imwrite(str(args.output / f"{key}{suffix}_overlay.png"), image):
                raise OSError("诊断图片写入失败")
        for i, j in ((0, 1), (0, 2), (1, 2)):
            relative = poses[f"camera_{i}"] @ inverse(poses[f"camera_{j}"])
            frame["pairs"][f"T_camera_{i}_camera_{j}"] = {
                "matrix": relative.tolist(),
                "baseline_mm": float(np.linalg.norm(relative[:3, 3]) * 1000),
            }
        report["frames"].append(frame)
    with (args.output / "report.json").open("x") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print(
        json.dumps(
            {
                "output": str(args.output),
                "repeatability": report["repeatability"],
                "first_frame_pairs": report["frames"][0]["pairs"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
