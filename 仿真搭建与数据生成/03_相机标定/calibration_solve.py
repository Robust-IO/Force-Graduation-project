"""Solve saved calibration sessions offline, with every fifth sample held out."""

import argparse
import json
from datetime import UTC, datetime
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

from calibration_core import (
    BOARD,
    camera_matrix,
    check_distinct_poses,
    check_excitation,
    check_spread,
    checked_transform,
    estimate_board,
    image_points,
    inverse,
    mean_pose,
    pose_error,
    project_points,
    split_samples,
    spread,
    transform,
    write_json,
)


def load_session(folder):
    manifest = json.loads((folder / "manifest.json").read_text())
    if manifest.get("schema_version") != 1 or manifest.get("board") != BOARD:
        raise ValueError("会话版本或标定板参数不匹配")
    samples = [json.loads(path.read_text()) for path in sorted(folder.glob("sample_*/sample.json"))]
    if not samples:
        raise ValueError("会话没有已保存样本")
    if len({s["sample_id"] for s in samples}) != len(samples):
        raise ValueError("样本编号重复")
    return manifest, samples


def observations(samples, name):
    return [
        dict(sample_id=s["sample_id"], **s["cameras"][name], robot=s.get("robot"))
        for s in samples
        if name in s["cameras"]
        and s["cameras"][name].get("observation")
        and s["cameras"][name].get("board_stable")
    ]


def intrinsics(samples, camera):
    training, heldout = split_samples(samples, minimum=20)
    points_pixels = [image_points(s["observation"]) for s in training]
    points, pixels = zip(*points_pixels)
    size = tuple(camera["image_size"])
    extent = np.ptp(np.concatenate(pixels), axis=0) / size
    if np.prod(extent) < 0.25:
        raise ValueError("角点覆盖范围不足，请覆盖画面中心和四周")
    rms, matrix, coeff, rvecs, tvecs = cv2.calibrateCamera(list(points), list(pixels), size, None, None)
    if (
        not np.isfinite(rms)
        or rms > 1
        or min(matrix[0, 0], matrix[1, 1]) < min(size) * 0.2
        or max(matrix[0, 0], matrix[1, 1]) > max(size) * 5
        or not 0 <= matrix[0, 2] < size[0]
        or not 0 <= matrix[1, 2] < size[1]
    ):
        raise ValueError("内参或重投影误差异常，需要更多距离、倾斜和画面边缘样本")
    distinct = check_distinct_poses(
        [
            np.block([[cv2.Rodrigues(r)[0], t], [np.zeros((1, 3)), np.ones((1, 1))]])
            for r, t in zip(rvecs, tvecs)
        ],
        minimum=12,
    )
    normals = np.asarray([cv2.Rodrigues(r)[0][:, 2] for r in rvecs])
    singular = np.linalg.svd(normals - normals.mean(axis=0), compute_uv=False)
    if singular[1] < 0.1:
        raise ValueError("标定板倾斜不足，请围绕两个不同方向倾斜板")
    calibrated = {
        **camera,
        "K": matrix.tolist(),
        "D": coeff.ravel().tolist(),
        "distortion_model": "opencv_brown",
        "intrinsics_source": "charuco",
    }
    errors = [estimate_board(s["observation"], calibrated)[1] for s in heldout]
    calibrated["quality"] = {
        "training_count": len(training),
        "training_rms_px": float(rms),
        "heldout_count": len(heldout),
        "heldout_max_rms_px": max(errors),
        "distinct_training_poses": distinct,
        "image_extent_fraction": extent.tolist(),
        "normal_singular_values": singular.tolist(),
    }
    calibrated["status"] = "candidate_intrinsics_passed_holdout"
    return calibrated


def board_poses(samples, camera):
    poses, rejected = {}, []
    for sample in samples:
        try:
            pose, rms = estimate_board(sample["observation"], camera)
            row = {
                "T_camera_board": pose,
                "reprojection_rms_px": rms,
                "sample_id": sample["sample_id"],
                "observation": sample["observation"],
            }
            if sample["robot"]:
                row["T_base_tool"] = checked_transform(sample["robot"]["T_base_tool"])
            poses[sample["sample_id"]] = row
        except ValueError as exc:
            rejected.append({"sample_id": sample["sample_id"], "reason": str(exc)})
    return poses, rejected


class RejectedFit(ValueError):
    """Keep failed estimates available for diagnosis, outside usable calibration fields."""

    def __init__(self, reasons, handeye, fixed, quality):
        super().__init__("，".join(reasons))
        self.diagnostic = {
            "status": "rejected_do_not_deploy",
            "T_tool_camera": handeye.tolist(),
            "T_base_board": fixed.tolist(),
            "quality": quality,
        }


def refined_handeye(samples, camera):
    """Estimate both rigid transforms from training pixels, then validate untouched views."""
    training, heldout = split_samples(samples)
    excitation = check_excitation([s["T_base_tool"] for s in training])
    excitation["distinct_training_poses"] = check_distinct_poses([s["T_base_tool"] for s in training])
    robot = [s["T_base_tool"] for s in training]
    target = [s["T_camera_board"] for s in training]
    rotation, translation = cv2.calibrateHandEye(
        [p[:3, :3] for p in robot],
        [p[:3, 3] for p in robot],
        [p[:3, :3] for p in target],
        [p[:3, 3] for p in target],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    initial_handeye = transform(rotation, translation)
    initial_board = mean_pose([r @ initial_handeye @ t for r, t in zip(robot, target)])
    scale = np.array([0.01, 0.01, 0.01, 0.001, 0.001, 0.001])

    def pack(value):
        return np.r_[cv2.Rodrigues(value[:3, :3])[0].ravel(), value[:3, 3]] / scale

    def unpack(value):
        value = value * scale
        return transform(cv2.Rodrigues(value[:3])[0], value[3:])

    prepared = {s["sample_id"]: image_points(s["observation"]) for s in samples}
    matrix, coeff = camera_matrix(camera)

    def errors(subset, handeye, fixed):
        values = []
        for row in subset:
            points, pixels = prepared[row["sample_id"]]
            pose = inverse(row["T_base_tool"] @ handeye) @ fixed
            in_camera = points @ pose[:3, :3].T + pose[:3, 3]
            if (in_camera[:, 2] <= 0).any():
                raise ValueError("手眼精化得到相机后方的标定板")
            if not np.any(coeff):
                projected = cv2.projectPoints(in_camera.astype(float), np.zeros(3), np.zeros(3), matrix, None)[
                    0
                ][:, 0]
            else:
                projected = project_points(points, pose, camera)
            values.append((projected - pixels).ravel())
        return values

    def objective(value):
        return np.concatenate(errors(training, unpack(value[:6]), unpack(value[6:])))

    x0 = np.r_[pack(initial_handeye), pack(initial_board)]
    initial_error = objective(x0)
    optimum = least_squares(objective, x0, x_scale="jac", max_nfev=150, ftol=1e-10, xtol=1e-10, gtol=1e-10)
    if not optimum.success or not np.isfinite(optimum.x).all():
        raise ValueError(f"手眼重投影精化未收敛 {optimum.message}")
    if np.dot(optimum.fun, optimum.fun) > np.dot(initial_error, initial_error) + 1e-6:
        raise ValueError("手眼精化增大了训练像素误差")
    handeye, fixed = unpack(optimum.x[:6]), unpack(optimum.x[6:])
    quality = {
        "excitation": excitation,
        "refinement": {
            "method": "Park initialization, fixed intrinsics, joint handeye and base_board pixel fit",
            "training_ids": [s["sample_id"] for s in training],
            "heldout_ids": [s["sample_id"] for s in heldout],
            "initial_squared_pixel_error": float(initial_error @ initial_error),
            "final_squared_pixel_error": float(optimum.fun @ optimum.fun),
            "evaluations": optimum.nfev,
            "termination": optimum.message,
            "T_tool_camera_park": initial_handeye.tolist(),
            "T_base_board_park": initial_board.tolist(),
        },
    }
    failed = []
    for label, subset in (("training", training), ("heldout", heldout)):
        predictions = [s["T_base_tool"] @ handeye @ s["T_camera_board"] for s in subset]
        quality[label] = spread(fixed, predictions)
        before = errors(subset, initial_handeye, initial_board)
        after = errors(subset, handeye, fixed)
        rms = [float(np.sqrt(np.mean((e.reshape(-1, 2) ** 2).sum(axis=1)))) for e in after]
        quality[label].update(
            pixel_rms=float(np.sqrt(np.mean(np.concatenate(after) ** 2) * 2)),
            pixel_max_view_rms=max(rms),
            park_pixel_rms=float(np.sqrt(np.mean(np.concatenate(before) ** 2) * 2)),
            per_view=[
                {
                    "sample_id": s["sample_id"],
                    "pixel_rms": r,
                    "board_delta_base_mm": ((b[:3, 3] - fixed[:3, 3]) * 1000).tolist(),
                    "board_rotation_error_deg": pose_error(fixed, b)[1],
                }
                for s, r, b in zip(subset, rms, predictions, strict=True)
            ],
        )
        try:
            check_spread(
                {k: v for k, v in quality[label].items() if k in ("translation_max_mm", "rotation_max_deg")},
                f"手眼{label}",
            )
        except ValueError:
            failed.append(
                f"{label} 固定板最大偏差 {quality[label]['translation_max_mm']:.3f} mm / {quality[label]['rotation_max_deg']:.3f}°"
            )
        if max(rms) > 1.0:
            failed.append(
                f"{label} {subset[int(np.argmax(rms))]['sample_id']} 预测 RMS {max(rms):.3f} px 超过 1 px"
            )
    if failed:
        raise RejectedFit(failed, handeye, fixed, quality)
    return handeye, fixed, quality


def stereo_diagnostic(cameras):
    names = ("camera_0", "camera_1")
    if not all("T_tool_camera" in cameras.get(name, {}) for name in names):
        return None
    refined = all(cameras[n].get("intrinsics_source") == "charuco" for n in names)
    filename = "双腕重估_20261229.json" if refined else "双腕相对外参_20261229.json"
    known_file = Path(__file__).with_name(filename)
    if not known_file.is_file():
        return None
    known = json.loads(known_file.read_text())
    if refined:
        for n in names:
            if any(cameras[n].get(k) != known["cameras"][n][k] for k in
                   ("serial","image_size","K","D","distortion_model")):
                return {"status": "intrinsics_mismatch_not_compared"}
    elif any(cameras[name]["serial"] != known[name + "_asic"] for name in names):
        return {"status": "serial_mismatch_not_compared"}
    actual = inverse(cameras["camera_0"]["T_tool_camera"]) @ checked_transform(
        cameras["camera_1"]["T_tool_camera"]
    )
    distance, angle = pose_error(known["T_camera_0_camera_1"], actual)
    return {
        "status": "diagnostic_only",
        "source": str(known_file),
        "translation_difference_mm": distance * 1000,
        "rotation_difference_deg": angle,
        "T_camera_0_camera_1": actual.tolist(),
    }


def check_fixed_robot(samples):
    poses = []
    for sample in samples:
        if not sample.get("robot"):
            raise ValueError("rigid 会话缺少机器人位姿，无法证实相机固定")
        poses.append(checked_transform(sample["robot"]["T_base_tool"]))
    quality = spread(poses[0], poses)
    check_spread(quality, "rigid 机器人静止条件", mm=0.2, degrees=0.1)
    return poses[0], quality


def rigid(poses, samples):
    reference, robot_quality = check_fixed_robot(samples)
    edges, failures = {}, []
    for a, b in combinations(poses, 2):
        shared = sorted(set(poses[a]) & set(poses[b]))
        try:
            transforms = [
                poses[a][sid]["T_camera_board"] @ inverse(poses[b][sid]["T_camera_board"]) for sid in shared
            ]
            distinct = check_distinct_poses([poses[a][sid]["T_camera_board"] for sid in shared])
            train, held = split_samples(transforms)
            estimate = mean_pose(train)
            train_quality, held_quality = spread(estimate, train), spread(estimate, held)
            check_spread(train_quality, f"{a}/{b} 训练组")
            check_spread(held_quality, f"{a}/{b} 留出组")
            edges[(a, b)] = {
                "T_parent_child": estimate.tolist(),
                "parent": a,
                "child": b,
                "training": train_quality,
                "heldout": held_quality,
                "distinct_board_poses": distinct,
            }
        except ValueError as exc:
            failures.append({"pair": [a, b], "reason": str(exc)})
    root = "camera_0" if "camera_0" in poses else next(iter(poses))
    connected = {root: np.eye(4)}
    for _ in range(len(poses)):
        for (a, b), edge in edges.items():
            value = np.asarray(edge["T_parent_child"])
            if a in connected and b not in connected:
                connected[b] = connected[a] @ value
            elif b in connected and a not in connected:
                connected[a] = connected[b] @ inverse(value)
    for (a, b), edge in edges.items():
        if a in connected and b in connected:
            check_spread(
                spread(connected[b], [connected[a] @ np.asarray(edge["T_parent_child"])]), f"{a}/{b} 闭环"
            )
    return {
        "reference_camera": root,
        "T_base_tool_at_reference": reference.tolist(),
        "robot_quality": robot_quality,
        "pairs": list(edges.values()),
        "unavailable_pairs": failures,
        "relative_transforms": {name: value.tolist() for name, value in connected.items()},
    }


def session_cameras(manifest, intrinsics_file=None):
    cameras = {k: dict(v) for k, v in manifest["cameras"].items()}
    if intrinsics_file:
        overrides = json.loads(intrinsics_file.read_text())["cameras"]
        for name, camera in cameras.items():
            if name not in overrides:
                continue
            other = overrides[name]
            if other["serial"] != camera["serial"] or other["image_size"] != camera["image_size"]:
                raise ValueError(f"{name} 内参串号或分辨率不匹配")
            if other.get("status") != "candidate_intrinsics_passed_holdout":
                raise ValueError(f"{name} 内参未通过留出验证")
            for key in ("K", "D", "distortion_model", "intrinsics_source"):
                camera[key] = other[key]
    return cameras


def solve(folder, intrinsics_file=None, handeye_file=None, min_corners=12, wrist_intrinsics=False):
    manifest, samples = load_session(folder)
    if not 12 <= min_corners <= 88:
        raise ValueError("每幅图可用角点数量应为 12–88")
    if handeye_file and manifest["mode"] != "rigid":
        raise ValueError("--handeye 仅用于新的 rigid 会话复用腕部安装外参")
    if wrist_intrinsics:
        if manifest["mode"] != "handeye" or intrinsics_file or handeye_file:
            raise ValueError("腕部内参复算仅适用于没有覆盖参数的多姿态 handeye 会话")
        manifest = dict(
            manifest,
            mode="intrinsics",
            cameras={key: cam for key, cam in manifest["cameras"].items() if cam["mount"] == "tool"},
        )
        if not manifest["cameras"]:
            raise ValueError("缺少腕相机图像")
    cameras = session_cameras(manifest, intrinsics_file)
    result = {
        "schema_version": 1,
        "mode": manifest["mode"],
        "board": BOARD,
        "source_session": str(folder.resolve()),
        "created_utc": datetime.now(UTC).isoformat(),
        "cameras": cameras,
        "transform_convention": "T_parent_child maps child into parent, column vectors, metres",
        "optical_frame": "x_right_y_down_z_forward",
        "robot_frame": "base_to_tool0_flange",
        "status": "candidate_requires_physical_validation",
        "failures": [],
        "min_corners": min_corners,
        "total_samples": len(samples),
    }
    pose_sets = {}
    for name, camera in cameras.items():
        try:
            candidates = observations(samples, name)
            views = [v for v in candidates if len(v["observation"]["ids"]) >= min_corners]
            camera["insufficient_corners"] = [
                v["sample_id"] for v in candidates if len(v["observation"]["ids"]) < min_corners
            ]
            if manifest["mode"] == "intrinsics":
                cameras[name] = intrinsics(views, camera)
            else:
                camera_matrix(camera)
                pose_sets[name], rejected = board_poses(views, camera)
                camera["accepted_pose_count"] = len(pose_sets[name])
                camera["rejected_views"] = rejected
                camera["status"] = "poses_only"
        except (ValueError, cv2.error) as exc:
            camera["status"] = "failed"
            result["failures"].append({"camera": name, "reason": str(exc)})
    if manifest["mode"] == "rigid" and pose_sets:
        relative = rigid(pose_sets, samples)
        result["rigid"] = relative
        for name, value in relative["relative_transforms"].items():
            cameras[name]["T_reference_camera"] = value
            cameras[name]["reference_camera"] = relative["reference_camera"]
            cameras[name]["status"] = (
                "candidate_relative_passed_holdout" if relative["pairs"] else "reference_only"
            )
        for name in cameras:
            if name not in relative["relative_transforms"]:
                result["failures"].append(
                    {"camera": name, "reason": "无足够共视边连接到参考相机，请分组采集重叠视野"}
                )
        if not relative["pairs"]:
            result["failures"].append(
                {"reason": "没有任何相机对通过共视留出验证", "pairs": relative["unavailable_pairs"]}
            )
        if handeye_file:
            previous = json.loads(handeye_file.read_text())
            root_in_base = []
            for name, camera in cameras.items():
                known = previous.get("cameras", {}).get(name, {})
                if (
                    camera["mount"] != "tool"
                    or name not in relative["relative_transforms"]
                    or known.get("status") != "candidate_handeye_passed_holdout"
                ):
                    continue
                if known.get("serial") != camera["serial"]:
                    raise ValueError(f"{name} 手眼结果相机串号不匹配")
                handeye = checked_transform(known["T_tool_camera"])
                root_in_base.append(
                    np.asarray(relative["T_base_tool_at_reference"])
                    @ handeye
                    @ inverse(np.asarray(relative["relative_transforms"][name]))
                )
                camera["T_tool_camera"] = handeye.tolist()
                camera["handeye_source"] = str(handeye_file.resolve())
            if not root_in_base:
                raise ValueError("共视链中没有与既有手眼结果匹配的腕部相机")
            base_reference = mean_pose(root_in_base)
            check_spread(spread(base_reference, root_in_base), "复用双腕手眼基座变换")
            for name, value in relative["relative_transforms"].items():
                if cameras[name]["mount"] == "base":
                    cameras[name]["T_base_camera"] = (base_reference @ np.asarray(value)).tolist()
                    cameras[name]["status"] = "candidate_base_camera_passed_holdout"
    elif manifest["mode"] == "handeye":
        board_in_base = []
        for name, poses in pose_sets.items():
            if cameras[name]["mount"] != "tool":
                continue
            try:
                if any("T_base_tool" not in p for p in poses.values()):
                    raise ValueError("手眼样本缺少机器人位姿")
                handeye, fixed, quality = refined_handeye(list(poses.values()), cameras[name])
                cameras[name].update(
                    T_tool_camera=handeye.tolist(),
                    T_base_board=fixed.tolist(),
                    quality=quality,
                    status="candidate_handeye_passed_holdout",
                )
                board_in_base.append(fixed)
            except (ValueError, cv2.error) as exc:
                if isinstance(exc, RejectedFit):
                    cameras[name]["diagnostic_only"] = exc.diagnostic
                cameras[name]["status"] = "failed"
                result["failures"].append({"camera": name, "reason": str(exc)})
        if board_in_base:
            fixed = mean_pose(board_in_base)
            agreement = spread(fixed, board_in_base)
            result["wrist_board_agreement"] = agreement
            result["stereo_diagnostic"] = stereo_diagnostic(cameras)
            try:
                check_spread(agreement, "两腕部相机得到的固定板位姿")
            except ValueError as exc:
                result["failures"].append({"reason": str(exc)})
                return result
            result["T_base_board"] = fixed.tolist()
            for name, poses in pose_sets.items():
                if cameras[name]["mount"] != "base":
                    continue
                try:
                    train, held = split_samples([p["T_camera_board"] for p in poses.values()])
                    target = mean_pose(train)
                    quality = {"training": spread(target, train), "heldout": spread(target, held)}
                    check_spread(quality["training"], "全局相机固定板训练组")
                    check_spread(quality["heldout"], "全局相机固定板留出组")
                    cameras[name].update(
                        T_base_camera=(fixed @ inverse(target)).tolist(),
                        quality=quality,
                        status="candidate_base_camera_passed_holdout",
                    )
                except ValueError as exc:
                    cameras[name]["status"] = "failed"
                    result["failures"].append({"camera": name, "reason": str(exc)})
        else:
            result["failures"].append({"reason": "无有效手眼结果，无法确定固定板与全局相机的基座位姿"})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument(
        "--wrist-intrinsics", action="store_true", help="用手眼会话的多姿态原图单独估计腕相机内参"
    )
    parser.add_argument("--intrinsics", type=Path, help="独立 intrinsics 会话求解结果，可覆盖出厂内参")
    parser.add_argument("--handeye", type=Path, help="新 rigid 会话复用已标定腕部外参，以补标全局相机")
    parser.add_argument(
        "--min-corners", type=int, default=12, help="每台相机每幅图的最少可见角点，保留被排除的组号"
    )
    parser.add_argument("--output", type=Path, help="默认 session/calibration.json，拒绝覆盖已有结果")
    args = parser.parse_args()
    target = args.output or args.session / (
        "wrist_intrinsics.json" if args.wrist_intrinsics else "calibration.json"
    )
    if target.exists():
        parser.error(f"输出已存在 {target}，请使用新的 --output 文件名")
    result = solve(args.session, args.intrinsics, args.handeye, args.min_corners, args.wrist_intrinsics)
    write_json(target, result)
    print(
        json.dumps(
            {
                "output": str(target),
                "cameras": {name: camera["status"] for name, camera in result["cameras"].items()},
                "failures": result["failures"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    if result["failures"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
