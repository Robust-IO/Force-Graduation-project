"""Offline ChArUco geometry. T_parent_child maps child coordinates into parent, metres."""

import json
from pathlib import Path

import cv2
import numpy as np

CAMERAS = {
    "camera_0": {"serial": "261443062945", "model": "D435i", "mount": "tool"},
    "camera_1": {"serial": "261143060065", "model": "D435i", "mount": "tool"},
    "camera_2": {"serial": "255323074186", "model": "D405", "mount": "base"},
}
BOARD = {
    "squares": [12, 9],
    "square_m": 0.015,
    "marker_m": 0.01125,
    "dictionary": "DICT_5X5_100",
    "legacy_pattern": False,
}


def board():
    return cv2.aruco.CharucoBoard(
        tuple(BOARD["squares"]),
        BOARD["square_m"],
        BOARD["marker_m"],
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100),
    )


def write_json(path, data):
    serialized = json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    with Path(path).open("x", encoding="utf-8") as stream:
        stream.write(serialized)


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = np.asarray(translation).reshape(3)
    return checked_transform(result)


def checked_transform(value):
    value = np.asarray(value, dtype=float)
    if (
        value.shape != (4, 4)
        or not np.isfinite(value).all()
        or not np.allclose(value[3], [0, 0, 0, 1], atol=1e-8)
        or not np.allclose(value[:3, :3].T @ value[:3, :3], np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(value[:3, :3]), 1, atol=1e-6)
    ):
        raise ValueError("无效刚体变换，应为米单位的 4×4 T_parent_child")
    return value


def inverse(value):
    value = checked_transform(value)
    return transform(value[:3, :3].T, -value[:3, :3].T @ value[:3, 3])


def tcp_transform(tcp):
    tcp = np.asarray(tcp, dtype=float)
    if tcp.shape != (6,) or not np.isfinite(tcp).all():
        raise ValueError("TCP 需要六个有限数，单位 mm / deg")
    rx, ry, rz = np.deg2rad(tcp[3:])
    sx, sy, sz = np.sin([rx, ry, rz])
    cx, cy, cz = np.cos([rx, ry, rz])
    rotation = np.array(
        [
            [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
            [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
            [-sy, cy * sx, cy * cx],
        ]
    )
    return transform(rotation, tcp[:3] / 1000)


def pose_error(reference, actual):
    difference = inverse(reference) @ checked_transform(actual)
    # Rodrigues quantizes very small rotations to zero. Keep sub-millidegree return errors.
    rotation = difference[:3, :3]
    sine = np.linalg.norm(rotation - rotation.T) / np.sqrt(8)
    cosine = (np.trace(rotation) - 1) / 2
    return float(np.linalg.norm(difference[:3, 3])), float(np.rad2deg(np.arctan2(sine, cosine)))


def mean_pose(poses):
    if not poses:
        raise ValueError("没有可平均的位姿")
    poses = np.asarray([checked_transform(p) for p in poses])
    u, _, vt = np.linalg.svd(poses[:, :3, :3].sum(axis=0))
    correction = np.diag([1, 1, np.linalg.det(u @ vt)])
    return transform(u @ correction @ vt, poses[:, :3, 3].mean(axis=0))


def spread(reference, poses):
    errors = np.asarray([pose_error(reference, pose) for pose in poses])
    return {
        "count": len(poses),
        "translation_rms_mm": float(np.sqrt(np.mean(errors[:, 0] ** 2)) * 1000),
        "translation_max_mm": float(errors[:, 0].max() * 1000),
        "rotation_rms_deg": float(np.sqrt(np.mean(errors[:, 1] ** 2))),
        "rotation_max_deg": float(errors[:, 1].max()),
    }


def check_spread(quality, label, mm=3.0, degrees=1.0):
    if quality["translation_max_mm"] > mm or quality["rotation_max_deg"] > degrees:
        raise ValueError(f"{label} 不一致 {quality}，检查固定条件、配对、内参、标定板平整度")


def check_distinct_poses(poses, minimum=8):
    distinct = []
    for value in poses:
        errors = [pose_error(old, value) for old in distinct]
        if all(distance > 0.005 or angle > 3 for distance, angle in errors):
            distinct.append(value)
    if len(distinct) < minimum:
        raise ValueError(
            f"只有 {len(distinct)} 个不同位姿，需要至少 {minimum} 个。固定板重复按键不能替代移动和倾斜采样"
        )
    return len(distinct)


def split_samples(samples, minimum=15):
    if len(samples) < minimum:
        raise ValueError(f"仅 {len(samples)} 个有效样本，至少需要 {minimum} 个")
    return [s for i, s in enumerate(samples) if i % 5], [s for i, s in enumerate(samples) if not i % 5]


def detect(image):
    if image is None or image.ndim not in (2, 3):
        raise ValueError("图片为空或格式无效")
    corners, ids, _, _ = cv2.aruco.CharucoDetector(board()).detectBoard(image)
    if ids is None or len(ids) < 12:
        return None
    if board().checkCharucoCornersCollinear(ids):
        return None
    return {"ids": ids.reshape(-1).tolist(), "corners": corners.reshape(-1, 2).tolist()}


def image_points(observation):
    ids = np.asarray(observation["ids"], dtype=np.int32)
    pixels = np.asarray(observation["corners"], dtype=np.float32)
    points = board().getChessboardCorners()
    if (
        ids.ndim != 1
        or len(ids) < 12
        or len(set(ids.tolist())) != len(ids)
        or ids.min() < 0
        or ids.max() >= len(points)
        or pixels.shape != (len(ids), 2)
        or not np.isfinite(pixels).all()
    ):
        raise ValueError("无效 ChArUco 角点记录")
    return points[ids], pixels


def camera_matrix(camera):
    matrix = np.asarray(camera["K"], dtype=float)
    coeff = np.asarray(camera["D"], dtype=float)
    if camera["distortion_model"] not in ("none", "brown_conrady", "opencv_brown", "inverse_brown_conrady"):
        raise ValueError(
            f"{camera['distortion_model']} 不能直接当作 OpenCV Brown 模型。先采集 intrinsics 会话并求解内参"
        )
    if (
        matrix.shape != (3, 3)
        or not np.isfinite(matrix).all()
        or not np.isfinite(coeff).all()
        or matrix[0, 0] <= 0
        or matrix[1, 1] <= 0
        or not np.allclose(matrix[2], [0, 0, 1])
        or coeff.ndim != 1
        or coeff.size not in (0, 4, 5, 8, 12, 14)
        or (camera["distortion_model"] == "inverse_brown_conrady" and coeff.size != 5)
    ):
        raise ValueError("相机内参无效")
    return matrix, coeff


def realsense_intrinsics(camera):
    import pyrealsense2 as rs

    matrix, coeff = camera_matrix(camera)
    intrinsic = rs.intrinsics()
    intrinsic.width, intrinsic.height = camera["image_size"]
    intrinsic.fx, intrinsic.fy = matrix[0, 0], matrix[1, 1]
    intrinsic.ppx, intrinsic.ppy = matrix[0, 2], matrix[1, 2]
    intrinsic.model = rs.distortion.inverse_brown_conrady
    intrinsic.coeffs = coeff.tolist()
    return intrinsic


def normalized_pixels(pixels, camera):
    matrix, coeff = camera_matrix(camera)
    if camera["distortion_model"] == "inverse_brown_conrady":
        import pyrealsense2 as rs

        intrinsic = realsense_intrinsics(camera)
        return np.asarray(
            [rs.rs2_deproject_pixel_to_point(intrinsic, [float(p[0]), float(p[1])], 1.0)[:2] for p in pixels],
            dtype=np.float64,
        )
    return cv2.undistortPoints(np.float64(pixels).reshape(-1, 1, 2), matrix, coeff).reshape(-1, 2)


def project_points(points, pose, camera):
    points_in_camera = (pose[:3, :3] @ np.asarray(points).T).T + pose[:3, 3]
    if camera["distortion_model"] == "inverse_brown_conrady":
        import pyrealsense2 as rs

        intrinsic = realsense_intrinsics(camera)
        return np.asarray([rs.rs2_project_point_to_pixel(intrinsic, p.tolist()) for p in points_in_camera])
    matrix, coeff = camera_matrix(camera)
    return cv2.projectPoints(points_in_camera, np.zeros(3), np.zeros(3), matrix, coeff)[0].reshape(-1, 2)


def estimate_board(observation, camera):
    points, pixels = image_points(observation)
    normalized = normalized_pixels(pixels, camera)
    ok, rvec, tvec = cv2.solvePnP(points, normalized, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
        raise ValueError("标定板位姿求解失败")
    rotation = cv2.Rodrigues(rvec)[0]
    if ((rotation @ points.T + tvec)[2] <= 0).any():
        raise ValueError("角点位于相机后方")
    predicted = project_points(points, transform(rotation, tvec), camera)
    rms = float(np.sqrt(np.mean(np.sum((predicted - pixels) ** 2, axis=1))))
    if rms > 1.0:
        raise ValueError(f"原始像素重投影 RMS {rms:.3f} px 超过 1 px")
    return transform(rotation, tvec), rms


def check_excitation(poses):
    rotations = np.array([cv2.Rodrigues(inverse(poses[0])[:3, :3] @ p[:3, :3])[0].ravel() for p in poses[1:]])
    singular = np.linalg.svd(rotations, compute_uv=False)
    angle = np.linalg.norm(rotations, axis=1).max()
    if len(singular) < 2 or singular[1] < np.deg2rad(10) or angle < np.deg2rad(20):
        raise ValueError(
            "手眼旋转激励不足，需要至少两个不平行旋转轴及足够角度。仅 XYZ 平移或仅 Rz 旋转不可求解"
        )
    return {
        "rotation_singular_values_rad": singular.tolist(),
        "max_rotation_from_first_deg": float(np.rad2deg(angle)),
    }


def solve_handeye(samples):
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
    handeye = transform(rotation, translation)
    fixed = mean_pose([s["T_base_tool"] @ handeye @ s["T_camera_board"] for s in training])
    train_quality = spread(fixed, [s["T_base_tool"] @ handeye @ s["T_camera_board"] for s in training])
    test_quality = spread(fixed, [s["T_base_tool"] @ handeye @ s["T_camera_board"] for s in heldout])
    check_spread(train_quality, "手眼训练组")
    check_spread(test_quality, "手眼留出组")
    return handeye, fixed, {"excitation": excitation, "training": train_quality, "heldout": test_quality}
