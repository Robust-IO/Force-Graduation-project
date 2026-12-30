"""Shared heldout groups never participate in either joint or independent fitting."""

import json
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

import numpy as np

import handeye_joint as hj
from calibration_core import (
    BOARD,
    CAMERAS,
    image_points,
    inverse,
    pose_error,
    write_json,
)
from test_calibration import camera, observation, pose, samples


def dataset():
    handeye, fixed, groups = samples(20)
    stereo = pose([0.02, -0.03, 0.01], [0.025, 0, 0])
    cameras = {
        name: dict(camera(), **CAMERAS[name], status="candidate_intrinsics_passed_holdout")
        for name in ("camera_0", "camera_1")
    }
    offsets = {"camera_0": np.eye(4), "camera_1": stereo}
    views = []
    for i, g in enumerate(groups):
        for name, cam in cameras.items():
            if name == "camera_1" and i in (2, 7, 12):
                continue
            cb = inverse(offsets[name]) @ g["T_camera_board"]
            views.append(dict(g, camera=name, T_camera_board=cb, pixels=image_points(observation(cb, cam))))
    training = [v for v in views if int(v["sample_id"][-4:]) % 5]
    heldout = [v for v in views if not int(v["sample_id"][-4:]) % 5]
    return handeye, fixed, cameras, offsets, training, heldout


class JointTest(unittest.TestCase):
    def test_missing_views_and_heldout_never_change_fitted_transform(self):
        expected, fixed, cameras, offsets, training, heldout = dataset()
        one = hj.fit(training, heldout, cameras, offsets)
        self.assertLess(pose_error(expected, one["T_tool_anchor_camera"])[0], 1e-6)
        self.assertLess(pose_error(fixed, one["T_base_board"])[0], 1e-6)
        self.assertLess(one["heldout"]["pixel_rms"], 0.001)
        changed = deepcopy(heldout)
        points, pixels = changed[0]["pixels"]
        changed[0]["pixels"] = (points, pixels + np.array([3.0, 0.0]))
        two = hj.fit(training, changed, cameras, offsets)
        np.testing.assert_array_equal(one["T_tool_anchor_camera"], two["T_tool_anchor_camera"])
        np.testing.assert_array_equal(one["T_base_board"], two["T_base_board"])
        self.assertGreater(two["heldout"]["max_view_rms"], 2.9)

    def test_small_and_degenerate_views_rejected(self):
        _, _, cameras, offsets, training, heldout = dataset()
        with self.assertRaisesRegex(ValueError, "独立"):
            hj.fit(training, training[:1], cameras, offsets)
        with self.assertRaisesRegex(ValueError, "15"):
            hj.fit(training[:8], heldout[:2], cameras, offsets)
        bad = deepcopy(training)
        for row in bad:
            row["T_base_tool"] = pose([0, 0, 0.02 * int(row["sample_id"][-4:])], [0.3, 0.1, 0.2])
        with self.assertRaisesRegex(ValueError, "旋转激励"):
            hj.fit(bad, heldout, cameras, offsets)

    def test_shared_group_split_stays_fixed_when_one_camera_misses_view(self):
        _, _, cameras, offsets, training, heldout = dataset()
        views = training + heldout
        groups = {}
        for v in views:
            groups.setdefault(
                v["sample_id"],
                {
                    "sample_id": v["sample_id"],
                    "robot": {"T_base_tool": v["T_base_tool"].tolist()},
                    "cameras": {},
                },
            )
            groups[v["sample_id"]]["cameras"][v["camera"]] = {
                "board_stable": True,
                "observation": observation(v["T_camera_board"], cameras[v["camera"]]),
            }
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_json(
                root / "manifest.json",
                {"schema_version": 1, "mode": "handeye", "board": BOARD, "cameras": cameras},
            )
            ref = root / "ref.json"
            write_json(ref, {"cameras": cameras, "T_camera_0_camera_1": offsets["camera_1"].tolist()})
            for sid, g in sorted(groups.items()):
                (root / sid).mkdir()
                write_json(root / sid / "sample.json", g)
            with patch.object(hj, "REFERENCE", ref):
                report = hj.solve(root)
            self.assertEqual(report["heldout_ids"], [f"sample_{i:04d}" for i in (0, 5, 10, 15)])
            for result in report["comparisons"].values():
                self.assertEqual(result["status"], "diagnostic_only_no_deployment")
                self.assertEqual(
                    {g["sample"] for g in result["heldout"]["groups"]}, set(report["heldout_ids"])
                )
                self.assertFalse(
                    set(report["heldout_ids"]) & {g["sample"] for g in result["training"]["groups"]}
                )
            json.dumps(report, allow_nan=False)


if __name__ == "__main__":
    unittest.main()
