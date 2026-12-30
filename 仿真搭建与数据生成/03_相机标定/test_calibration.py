"""Synthetic checks exercise recovery, rejection and serialization without hardware."""

import json
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from calibration_capture import RobotHistory, board_stable
from calibration_core import (
    BOARD,
    CAMERAS,
    board,
    checked_transform,
    detect,
    estimate_board,
    inverse,
    normalized_pixels,
    pose_error,
    project_points,
    solve_handeye,
    tcp_transform,
    transform,
    write_json,
)
from calibration_solve import intrinsics, rigid, solve


def pose(rvec, translation):
    return transform(cv2.Rodrigues(np.array(rvec, dtype=float))[0], translation)


def camera(inverse_distortion=False):
    return {
        **CAMERAS["camera_0"],
        "image_size": [640, 480],
        "K": [[393.473, 0, 314.71], [0, 392.916, 235.821], [0, 0, 1]],
        "D": [-0.0520346, 0.0540676, -0.000455693, 0.000297509, -0.0174879],
        "distortion_model": "inverse_brown_conrady" if inverse_distortion else "opencv_brown",
        "intrinsics_source": "synthetic",
    }


def observation(pose_value, camera_value):
    points = board().getChessboardCorners()
    return {
        "ids": list(range(len(points))),
        "corners": project_points(points, pose_value, camera_value).tolist(),
    }


def samples(count=30):
    rng = np.random.default_rng(1234)
    handeye = pose([0.1, -0.2, 0.15], [0.07, -0.04, 0.08])
    fixed = pose([0.1, 0.05, -0.15], [0.5, -0.1, 0.3])
    output = []
    for i in range(count):
        target = pose(rng.uniform(-0.45, 0.45, 3), rng.uniform([-0.13, -0.10, 0.28], [-0.03, -0.01, 0.48]))
        tool = fixed @ inverse(target) @ inverse(handeye)
        output.append({"sample_id": f"sample_{i:04d}", "T_base_tool": tool, "T_camera_board": target})
    return handeye, fixed, output


class CalibrationTests(unittest.TestCase):
    def test_handeye_known_transforms(self):
        expected, fixed, rows = samples()
        result, recovered_board, quality = solve_handeye(rows)
        self.assertLess(pose_error(expected, result)[0], 1e-8)
        self.assertLess(pose_error(fixed, recovered_board)[0], 1e-8)
        self.assertLess(quality["heldout"]["rotation_max_deg"], 1e-4)

    def test_reject_parallel_rotation_and_translation(self):
        for yaw in (False, True):
            rows = [
                {
                    "T_base_tool": pose([0, 0, i * 0.05 if yaw else 0], [i * 0.01, 0, 0]),
                    "T_camera_board": np.eye(4),
                }
                for i in range(25)
            ]
            with self.assertRaisesRegex(ValueError, "旋转激励不足"):
                solve_handeye(rows)

    def test_holdout_detects_board_moved(self):
        _, _, rows = samples()
        rows[0]["T_camera_board"] = rows[0]["T_camera_board"].copy()
        rows[0]["T_camera_board"][0, 3] += 0.02
        with self.assertRaisesRegex(ValueError, "留出组"):
            solve_handeye(rows)

    def test_d405_sdk_pnp_roundtrip(self):
        calibration = camera(True)
        expected = pose([0.23, -0.21, 0.11], [-0.08, -0.04, 0.32])
        recovered, rms = estimate_board(observation(expected, calibration), calibration)
        self.assertLess(pose_error(expected, recovered)[0], 1e-6)
        self.assertLess(rms, 0.001)
        pixels = np.array([[x, y] for x in np.linspace(1, 638, 33) for y in np.linspace(1, 478, 25)])
        normal = normalized_pixels(pixels, calibration)
        ideal_pixels = normal * [393.473, 392.916] + [314.71, 235.821]
        self.assertGreater(np.max(np.linalg.norm(ideal_pixels - pixels, axis=1)), 1)
        roundtrip = project_points(np.column_stack([normal, np.ones(len(normal))]), np.eye(4), calibration)
        self.assertLess(np.max(np.linalg.norm(roundtrip - pixels, axis=1)), 0.001)

    def test_chessboard_detection(self):
        rendered = board().generateImage((1200, 900), marginSize=30)
        found = detect(rendered)
        self.assertIsNotNone(found)
        self.assertEqual(len(found["ids"]), 88)

    def test_intrinsics_holdout(self):
        _, _, rows = samples(40)
        calibration = camera()
        views = [{"observation": observation(r["T_camera_board"], calibration)} for r in rows]
        result = intrinsics(views, calibration)
        self.assertLess(abs(result["K"][0][0] - calibration["K"][0][0]), 0.01)
        self.assertLess(result["quality"]["heldout_max_rms_px"], 0.001)

    def test_chain_without_all_three_covisible(self):
        _, _, rows = samples(30)
        a_b = pose([0.1, 0, 0.05], [0.12, 0, 0])
        b_c = pose([0, 0.2, -0.1], [0, 0.08, -0.2])
        sets = {name: {} for name in CAMERAS}
        records = []
        for i in range(60):
            sid = f"sample_{i:04d}"
            target = rows[i % 30]["T_camera_board"]
            if i < 30:
                sets["camera_0"][sid] = {"T_camera_board": target}
                sets["camera_1"][sid] = {"T_camera_board": inverse(a_b) @ target}
            else:
                sets["camera_1"][sid] = {"T_camera_board": target}
                sets["camera_2"][sid] = {"T_camera_board": inverse(b_c) @ target}
            records.append({"robot": {"T_base_tool": np.eye(4)}})
        result = rigid(sets, records)
        self.assertEqual(len(result["pairs"]), 2)
        self.assertLess(pose_error(a_b @ b_c, np.array(result["relative_transforms"]["camera_2"]))[0], 1e-8)

    def test_rigid_rejects_repeated_board_pose(self):
        target = pose([0, 0, 0], [0, 0, 0.5])
        sets = {
            name: {str(i): {"T_camera_board": target} for i in range(20)} for name in ("camera_0", "camera_1")
        }
        rows = [{"robot": {"T_base_tool": np.eye(4)}} for _ in range(20)]
        result = rigid(sets, rows)
        self.assertEqual(result["pairs"], [])
        self.assertIn("不同位姿", result["unavailable_pairs"][0]["reason"])

    def test_robot_stationarity_and_board_motion(self):
        history = RobotHistory("unused")
        for i in range(100):
            history.rows.append({"host_monotonic_ns": i * 10_000_000, "T_base_tool": np.eye(4).tolist()})
        self.assertEqual(history.stationary(900_000_000, 990_000_000)["stationarity"]["samples"], 60)
        with self.assertRaisesRegex(ValueError, "新鲜反馈"):
            history.stationary(2_000_000_000, 2_100_000_000)
        found = observation(pose([0, 0, 0], [0, 0, 1]), camera())
        self.assertTrue(board_stable([(0, found)], found, 500_000_000))
        moved = {"ids": found["ids"], "corners": (np.array(found["corners"]) + 2).tolist()}
        self.assertFalse(board_stable([(0, found)], moved, 500_000_000))

    def test_json_end_to_end_and_no_overwrite(self):
        handeye, _, rows = samples()
        calibration = camera(True)
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            write_json(
                root / "manifest.json",
                {"schema_version": 1, "mode": "handeye", "board": BOARD, "cameras": {"camera_0": calibration}},
            )
            with self.assertRaises(FileExistsError):
                write_json(root / "manifest.json", {})
            for row in rows:
                folder = root / row["sample_id"]
                folder.mkdir()
                write_json(
                    folder / "sample.json",
                    {
                        "sample_id": row["sample_id"],
                        "robot": {"T_base_tool": row["T_base_tool"].tolist()},
                        "cameras": {
                            "camera_0": {
                                "observation": observation(row["T_camera_board"], calibration),
                                "board_stable": True,
                            }
                        },
                    },
                )
            result = solve(root)
            self.assertEqual(result["failures"], [])
            with self.assertRaises(ValueError):
                solve(root, min_corners=89)
            sample = root / "sample_0000" / "sample.json"
            partial = json.loads(sample.read_text())
            obs = partial["cameras"]["camera_0"]["observation"]
            for field in ("ids", "corners"):
                obs[field] = obs[field][:15]
            sample.write_text(json.dumps(partial))
            selected = solve(root, min_corners=20)
            self.assertEqual(selected["cameras"]["camera_0"]["insufficient_corners"], ["sample_0000"])
            self.assertEqual(selected["total_samples"], len(rows))
            self.assertLess(
                pose_error(handeye, np.array(result["cameras"]["camera_0"]["T_tool_camera"]))[0], 1e-6
            )
            write_json(root / "result.json", result)
            self.assertEqual(json.loads((root / "result.json").read_text())["schema_version"], 1)

    def test_later_global_calibration_reuses_handeye(self):
        handeye, _, rows = samples()
        tool = rows[0]["T_base_tool"]
        base_camera = tool @ handeye @ pose([0.05, -0.1, 0.02], [0.10, -0.03, -0.08])
        cameras = {"camera_0": camera(), "camera_2": {**camera(True), **CAMERAS["camera_2"]}}
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            write_json(
                root / "manifest.json",
                {"schema_version": 1, "mode": "rigid", "board": BOARD, "cameras": cameras},
            )
            write_json(
                root / "handeye.json",
                {
                    "cameras": {
                        "camera_0": {
                            **cameras["camera_0"],
                            "status": "candidate_handeye_passed_holdout",
                            "T_tool_camera": handeye.tolist(),
                        }
                    }
                },
            )
            for row in rows:
                folder = root / row["sample_id"]
                folder.mkdir()
                base_board = tool @ handeye @ row["T_camera_board"]
                c2_board = inverse(base_camera) @ base_board
                write_json(
                    folder / "sample.json",
                    {
                        "sample_id": row["sample_id"],
                        "robot": {"T_base_tool": tool.tolist()},
                        "cameras": {
                            "camera_0": {
                                "observation": observation(row["T_camera_board"], cameras["camera_0"]),
                                "board_stable": True,
                            },
                            "camera_2": {
                                "observation": observation(c2_board, cameras["camera_2"]),
                                "board_stable": True,
                            },
                        },
                    },
                )
            result = solve(root, handeye_file=root / "handeye.json")
            self.assertEqual(result["failures"], [])
            self.assertLess(
                pose_error(base_camera, np.array(result["cameras"]["camera_2"]["T_base_camera"]))[0], 1e-6
            )

    def test_rigid_pose_validation(self):
        with self.assertRaises(ValueError):
            checked_transform(np.zeros((4, 4)))
        a = tcp_transform([0, 0, 0, 180, 0, 136.5])
        b = tcp_transform([0, 0, 0, -180, 0, 136.5])
        self.assertLess(pose_error(a, b)[1], 1e-6)
        tiny = tcp_transform([0, 0, 0, -179.9998, 0, 136.5])
        self.assertAlmostEqual(pose_error(a, tiny)[1], 0.0002, places=8)
        self.assertAlmostEqual(pose_error(np.eye(4), tcp_transform([0, 0, 0, 0, 0, 180]))[1], 180)
        with self.assertRaises(ValueError):
            tcp_transform([0, 0, 0, float("nan"), 0, 0])


if __name__ == "__main__":
    unittest.main(verbosity=2)
