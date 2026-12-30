"""Offline D405 fixed-board candidate from the same hand-eye capture session."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from calibration_core import (
    board,
    check_spread,
    checked_transform,
    detect,
    estimate_board,
    inverse,
    mean_pose,
    split_samples,
    spread,
    write_json,
)
from calibration_solve import load_session
from static_probe import fit_pose


def template_points(image, quad):
    """Four boundary points follow the perimeter. Rotations are checked against marker texture."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    quad = np.asarray(quad, np.float32).reshape(4, 2)
    if not np.isfinite(quad).all() or not cv2.isContourConvex(quad):
        raise ValueError("四角必须有限且按边界顺序围成凸四边形")
    if abs(cv2.contourArea(quad)) < 2000:
        raise ValueError("图案区域过小")
    h, w = gray.shape
    if (quad < 0).any() or (quad[:, 0] >= w).any() or (quad[:, 1] >= h).any():
        raise ValueError("图案四角需要完整位于图内")
    target = board()
    destination = np.float32([[0, 0], [599, 0], [599, 449], [0, 449]])
    # A reflected board corner order is corrected before trying the four rotations.
    if cv2.contourArea(quad, oriented=True) < 0:
        quad = quad[[0, 3, 2, 1]]
    initial = cv2.getPerspectiveTransform(quad, destination)
    rectified = cv2.warpPerspective(gray, initial, (600, 450))
    texture = target.generateImage((1200, 900), marginSize=0)
    outcomes, scores = [], {}
    for turn in range(4):
        reference = cv2.resize(np.rot90(texture, turn).copy(), (600, 450))
        try:
            score, correction = cv2.findTransformECC(
                reference,
                rectified,
                np.eye(3, dtype=np.float32),
                cv2.MOTION_HOMOGRAPHY,
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 150, 1e-6),
                None,
                5,
            )
        except cv2.error:
            scores[str(turn)] = None
            continue
        scores[str(turn)] = float(score)
        outcomes.append((score, turn, correction))
    outcomes.sort(key=lambda x: x[0], reverse=True)
    if not outcomes or outcomes[0][0] < 0.70 or (len(outcomes) > 1 and outcomes[0][0] - outcomes[1][0] < 0.1):
        raise ValueError(f"模板相关不足或方向不明确 {scores}")
    score, turn, correction = outcomes[0]
    objects = target.getChessboardCorners()
    u, v = objects[:, 0] / 0.180, objects[:, 1] / 0.135
    # np.rot90 gives a counterclockwise rotation in image coordinates.
    coordinates = ((u, v), (v, 1 - u), (1 - u, 1 - v), (1 - v, u))[turn]
    template = np.column_stack([coordinates[0] * 599, coordinates[1] * 449]).astype(np.float32)
    pixels = cv2.perspectiveTransform(template[:, None], np.linalg.inv(initial) @ correction)
    valid = (
        (pixels[:, 0, 0] > 4) & (pixels[:, 0, 0] < w - 5) & (pixels[:, 0, 1] > 4) & (pixels[:, 0, 1] < h - 5)
    )
    if valid.sum() < 50:
        raise ValueError("至少需要 50 个完整可见棋盘交点")
    objects, pixels = objects[valid], pixels[valid]
    original = pixels.copy()
    cv2.cornerSubPix(
        gray, pixels, (2, 2), (-1, -1), (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001)
    )
    shift = np.linalg.norm(pixels - original, axis=2).ravel()
    # At shallow viewing angles a single corner can lock onto a marker edge.
    keep = np.isfinite(shift) & (shift <= 2)
    if keep.sum() < 50 or keep.mean() < 0.80:
        raise ValueError("局部精化位移不超过 2 px 的交点不足 50 个或低于可见交点的 80%")
    return (
        objects[keep],
        pixels[keep].reshape(-1, 2),
        {
            "method": "manual_boundary_template_ecc",
            "ecc": float(score),
            "rotation_quarters": turn,
            "orientation_scores": scores,
            "quad": quad.tolist(),
            "point_count": int(keep.sum()),
            "visible_before_refinement": len(objects),
            "excluded_point_ids": np.flatnonzero(valid)[~keep].tolist(),
            "excluded_shifts_px": [float(s) if np.isfinite(s) else None for s in shift[~keep]],
            "point_ids_source": "template_geometry_not_decoded_markers",
            "max_subpixel_shift_px": float(shift[keep].max()),
        },
    )


def solve(session, handeye_file, quad=None):
    manifest, samples = load_session(session)
    if manifest["mode"] != "handeye":
        raise ValueError("需要固定板手眼会话")
    if handeye_file is not None:
        handeye = json.loads(handeye_file.read_text())
        if Path(handeye.get("source_session", "")).resolve() != session.resolve():
            raise ValueError("必须使用同一个固定板 handeye 会话及其手眼求解文件")
        solved = [
            c for c in handeye["cameras"].values() if c.get("status") == "candidate_handeye_passed_holdout"
        ]
        if not solved or "T_base_board" not in handeye:
            raise ValueError("同一会话尚无通过检查的腕部手眼与固定板基座位姿")
        fixed = checked_transform(handeye["T_base_board"])
    camera = manifest["cameras"].get("camera_2")
    if camera is None or camera["mount"] != "base":
        raise ValueError("会话缺少固定 camera_2 及实际流内参")
    accepted, failures = [], []
    for sample in samples:
        entry = sample["cameras"].get("camera_2")
        if entry is None:
            failures.append({"sample_id": sample["sample_id"], "reason": "未保存 camera_2"})
            continue
        try:
            path = (session / entry["image"]).resolve()
            if not path.is_relative_to(session.resolve()):
                raise ValueError("图像路径越过会话")
            image = cv2.imread(str(path))
            if image is None or list(image.shape[1::-1]) != camera["image_size"]:
                raise ValueError("原始图像缺失或分辨率不匹配")
            observation = detect(image)
            if observation:
                pose, rms = estimate_board(observation, camera)
                detail = {"method": "decoded_charuco", "point_count": len(observation["ids"])}
            else:
                if quad is None:
                    raise ValueError("无法解码 ChArUco，需要本次图像的 --quad")
                objects, pixels, detail = template_points(image, quad)
                pose, _, fit = fit_pose(objects, pixels, camera)
                rms = fit["reprojection_rms_px"]
                if rms > 1.5:
                    raise ValueError(f"模板重投影 {rms:.3f} px 超过 1.5 px")
            accepted.append({"sample_id": sample["sample_id"], "pose": pose, "rms_px": rms, **detail})
        except (ValueError, cv2.error, KeyError) as exc:
            failures.append({"sample_id": sample["sample_id"], "reason": str(exc)})
    if len(accepted) < 15 or len(failures) > 0.2 * len(samples):
        raise ValueError(f"完整有效组不足或超过 20% 失败，有效 {len(accepted)}，失败 {failures}")
    train, held = split_samples(accepted)
    target = mean_pose([x["pose"] for x in train])
    quality = {
        "training": spread(target, [x["pose"] for x in train]),
        "heldout": spread(target, [x["pose"] for x in held]),
    }
    check_spread(quality["training"], "D405 固定板训练")
    check_spread(quality["heldout"], "D405 固定板留出")
    method = any(a["method"] != "decoded_charuco" for a in accepted)
    report = {
        "schema_version": 1,
        "status": "board_relative_only",
        "source_session": str(session.resolve()),
        "fixed_board_required": True,
        "T_camera_board": target.tolist(),
        "T_board_camera": inverse(target).tolist(),
        "cameras": {"camera_2": dict(camera, status="board_relative_only")},
        "quality": quality,
        "excluded": failures,
        "samples": [
            {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in x.items()} for x in accepted
        ],
        "limitations": [
            "same stationary board and unchanged global camera throughout session",
            "repeat views do not prove absolute accuracy",
            "manual template correspondence is not decoded marker detection",
        ],
    }
    if handeye_file is not None:
        report["status"] = (
            "manual_template_candidate_requires_validation"
            if method
            else "fixed_board_candidate_requires_validation"
        )
        report.update(
            handeye_source=str(handeye_file.resolve()),
            T_base_board=fixed.tolist(),
            T_base_camera=(fixed @ inverse(target)).tolist(),
        )
        report["cameras"]["camera_2"].update(T_base_camera=report["T_base_camera"], status=report["status"])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--handeye", type=Path)
    mode.add_argument(
        "--board-only", action="store_true", help="仅验证 D405 与固定板的相对姿态，不产生基座变换"
    )
    parser.add_argument("--quad", nargs=8, type=float, help="图案区四角 x0 y0 ... x3 y3，按周边顺序，任一起点")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("输出文件已存在")
    report = solve(args.session, args.handeye, args.quad)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.output, report)
    print(args.output, report["status"])


if __name__ == "__main__":
    main()
