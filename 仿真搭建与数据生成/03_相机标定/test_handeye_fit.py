"""Pixel fitting uses training samples only, and partial camera results survive."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from calibration_core import (
    BOARD,
    CAMERAS,
    estimate_board,
    inverse,
    pose_error,
    write_json,
)
from calibration_solve import RejectedFit, refined_handeye, solve
from test_calibration import camera, observation, pose, samples


def noisy_samples(noise=0.12):
    rng = np.random.default_rng(321)
    expected, fixed, rows = samples(30)
    cam = camera()
    cam["D"] = [0.0] * 5
    for row in rows:
        obs = observation(row["T_camera_board"], cam)
        obs["corners"] = (np.array(obs["corners"]) + rng.normal(0, noise, (88, 2))).tolist()
        row["observation"] = obs
        row["T_camera_board"], _ = estimate_board(obs, cam)
    return expected, fixed, rows, cam


class HandeyeFitTests(unittest.TestCase):
    def test_noisy_fit_recovers_and_reduces_error(self):
        expected, fixed, rows, cam = noisy_samples()
        actual, target, quality = refined_handeye(rows, cam)
        self.assertLess(pose_error(expected, actual)[0], 0.0007)
        self.assertLess(pose_error(fixed, target)[0], 0.0007)
        self.assertLess(
            quality["refinement"]["final_squared_pixel_error"],
            quality["refinement"]["initial_squared_pixel_error"],
        )
        self.assertEqual(len(quality["refinement"]["training_ids"]), 24)
        self.assertEqual(len(quality["refinement"]["heldout_ids"]), 6)
        self.assertLess(quality["heldout"]["pixel_max_view_rms"], 0.3)

    def test_heldout_does_not_change_estimate_and_bad_data_rejected(self):
        _, _, rows, cam = noisy_samples(0.02)
        actual, _, _ = refined_handeye(rows, cam)
        rows[0]["observation"]["corners"] = (np.array(rows[0]["observation"]["corners"]) + [0.05, 0]).tolist()
        rows[0]["T_camera_board"], _ = estimate_board(rows[0]["observation"], cam)
        other, _, _ = refined_handeye(rows, cam)
        np.testing.assert_array_equal(actual, other)
        rows[0]["observation"]["corners"] = (np.array(rows[0]["observation"]["corners"]) + [4.0, 0]).tolist()
        rows[0]["T_camera_board"], _ = estimate_board(rows[0]["observation"], cam)
        with self.assertRaisesRegex(RejectedFit, "heldout") as caught:
            refined_handeye(rows, cam)
        failed = caught.exception.diagnostic
        self.assertEqual(failed["status"], "rejected_do_not_deploy")
        self.assertGreater(failed["quality"]["heldout"]["per_view"][0]["pixel_rms"], 1)
        self.assertIn("board_delta_base_mm", failed["quality"]["training"]["per_view"][0])

    def test_missing_global_keeps_valid_wrist(self):
        _, _, rows, cam = noisy_samples(0.02)
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            global_cam = dict(cam, **CAMERAS["camera_2"])
            write_json(
                root / "manifest.json",
                {
                    "schema_version": 1,
                    "board": BOARD,
                    "mode": "handeye",
                    "cameras": {"camera_0": cam, "camera_2": global_cam},
                },
            )
            for row in rows:
                sub = root / row["sample_id"]
                sub.mkdir()
                write_json(
                    sub / "sample.json",
                    {
                        "sample_id": row["sample_id"],
                        "robot": {"T_base_tool": row["T_base_tool"].tolist()},
                        "cameras": {
                            "camera_0": {"observation": row["observation"], "board_stable": True},
                            "camera_2": {"observation": None, "board_stable": False},
                        },
                    },
                )
            result = solve(root)
            self.assertEqual(result["cameras"]["camera_0"]["status"], "candidate_handeye_passed_holdout")
            self.assertIn("T_tool_camera", result["cameras"]["camera_0"])
            self.assertNotIn("T_base_camera", result["cameras"]["camera_2"])
            self.assertEqual(result["cameras"]["camera_2"]["status"], "failed")
            self.assertTrue(any(f.get("camera") == "camera_2" for f in result["failures"]))
            json.dumps(result, allow_nan=False)
            intrinsics = solve(root, wrist_intrinsics=True)
            self.assertEqual(set(intrinsics["cameras"]), {"camera_0"})
            self.assertEqual(intrinsics["cameras"]["camera_0"]["status"], "candidate_intrinsics_passed_holdout")
            write_json(root / "wrist.json", intrinsics)
            checked = solve(root, intrinsics_file=root / "wrist.json")
            self.assertEqual(checked["cameras"]["camera_0"]["intrinsics_source"], "charuco")
            with self.assertRaises(ValueError):
                solve(root, intrinsics_file=root / "wrist.json", wrist_intrinsics=True)

    def test_two_wrists_and_global_fixed_board(self):
        handeye, fixed, rows, cam = noisy_samples(0.01)
        second = handeye @ pose([0.05, -0.08, 0.07], [0.08, 0, 0])
        base_global = fixed @ inverse(pose([0.2, -0.1, 0.1], [-0.08, -0.03, 0.45]))
        cameras = {name: dict(cam, **item) for name, item in CAMERAS.items()}
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            write_json(
                root / "manifest.json",
                {"schema_version": 1, "board": BOARD, "mode": "handeye", "cameras": cameras},
            )
            for row in rows:
                sub = root / row["sample_id"]
                sub.mkdir()
                poses = {
                    "camera_0": inverse(row["T_base_tool"] @ handeye) @ fixed,
                    "camera_1": inverse(row["T_base_tool"] @ second) @ fixed,
                    "camera_2": inverse(base_global) @ fixed,
                }
                write_json(
                    sub / "sample.json",
                    {
                        "sample_id": row["sample_id"],
                        "robot": {"T_base_tool": row["T_base_tool"].tolist()},
                        "cameras": {
                            k: {"observation": observation(p, cameras[k]), "board_stable": True}
                            for k, p in poses.items()
                        },
                    },
                )
            result = solve(root)
            self.assertEqual(result["failures"], [])
            self.assertEqual(result["stereo_diagnostic"]["status"], "diagnostic_only")
            for key, expected in (("camera_0", handeye), ("camera_1", second)):
                self.assertLess(
                    pose_error(expected, np.array(result["cameras"][key]["T_tool_camera"]))[0], 1e-6
                )
            self.assertLess(
                pose_error(base_global, np.array(result["cameras"]["camera_2"]["T_base_camera"]))[0], 1e-6
            )

    def test_parallel_robot_motion_rejected(self):
        _, _, rows, cam = noisy_samples(0.02)
        for i, row in enumerate(rows):
            row["T_base_tool"] = np.eye(4)
            row["T_base_tool"][0, 3] = i * 0.01
        with self.assertRaisesRegex(ValueError, "旋转激励"):
            refined_handeye(rows, cam)


if __name__ == "__main__":
    unittest.main(verbosity=2)
