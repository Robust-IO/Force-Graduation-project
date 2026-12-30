"""Offline checks of synchronized stationary groups. No device access."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from calibration_capture import (
    RobotHistory,
    continue_handeye,
    save_group,
    web_burst,
    web_profiles,
)
from calibration_core import BOARD, CAMERAS, write_json
from calibration_solve import load_session, stereo_diagnostic
from handeye_pilot import stillness
from test_repeatability import A, group, state


def web_manifest():
    known = json.loads(Path(__file__).with_name("双腕重估_20261229.json").read_text())
    cameras = {k: dict(v, intrinsics_source="factory") for k, v in known["cameras"].items()}
    cameras["camera_2"] = {**CAMERAS["camera_2"], "intrinsics_source": "factory", "image_size": [1280, 720]}
    return {"mode": "handeye", "schema_version": 1, "board": BOARD, "cameras": cameras, "samples": []}


class WebHandEyeTest(unittest.TestCase):
    def test_profile_and_stereo_source(self):
        m = web_manifest()
        web_profiles(m)
        self.assertEqual(m["factory_cameras"]["camera_0"]["intrinsics_source"], "factory")
        self.assertEqual(m["cameras"]["camera_0"]["intrinsics_source"], "charuco")
        self.assertEqual(m["cameras"]["camera_2"]["image_size"], [1280, 720])
        for k in ("camera_0", "camera_1"):
            m["cameras"][k]["T_tool_camera"] = np.eye(4).tolist()
        self.assertIn("双腕重估", stereo_diagnostic(m["cameras"])["source"])
        m = web_manifest()
        m["cameras"]["camera_1"]["image_size"] = [1920, 1080]
        with self.assertRaisesRegex(ValueError, "分辨率"):
            web_profiles(m)

    def test_stopped_feedback_window_and_euler_wrap(self):
        h = RobotHistory("unused")
        for i in range(125):
            tcp = (*A[0][:3], 179.999 if i % 2 else -179.999, *A[0][4:])
            h.rows.append(h.decode_row(state((tcp, A[1]), i), i * 10_000_000))
        saved = []
        result = h.stationary(1_110_000_000, 1_140_000_000, web=True, feedback=saved)
        self.assertGreaterEqual(len(saved), 100)
        self.assertEqual(len(saved[0]["wrench_reference"]), 6)
        self.assertLess(result["T_base_tool"][2][2], -0.999)
        h.rows[19]["idle_without_fault"] = False
        with self.assertRaisesRegex(ValueError, "队列"):
            h.stationary(1_110_000_000, 1_140_000_000, web=True)
        h.rows[19]["idle_without_fault"] = True
        h.rows[19]["joint_positions_deg"][5] += 0.3
        with self.assertRaisesRegex(ValueError, "关节"):
            h.stationary(1_110_000_000, 1_140_000_000, web=True)
        h.rows[19]["joint_positions_deg"][5] -= 0.3
        with self.assertRaisesRegex(ValueError, "新鲜"):
            h.stationary(920_000_000, 1_250_000_000, web=True, feedback=[])

    def test_group_atomic_save_recovery_and_pose_count(self):
        a, b, c = [group(i * 1_000_000, n) for n, i in enumerate((1450, 1750, 2020))]
        for i, g in enumerate((a, b, c)):
            for v in g.values():
                v.update(
                    observation={"ids": list(range(12)), "corners": [[j, i * 0.1] for j in range(12)]},
                    board_stable=True,
                )
        earlier = web_burst([a, b, c], c)
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root) / "old"
            folder.mkdir()
            manifest = web_manifest()
            web_profiles(manifest)
            write_json(folder / "manifest.json", manifest)
            robot = {"T_base_tool": np.eye(4).tolist()}
            with patch("calibration_capture.cv2.imwrite", return_value=False), self.assertRaises(OSError):
                save_group(folder, "sample_0000", robot, c, earlier, [robot])
            self.assertFalse((folder / "sample_0000").exists())
            save_group(folder, "sample_0000", robot, c, earlier, [robot])
            _, rows = load_session(folder)
            self.assertEqual(len(rows), 1)
            self.assertEqual(len(list((folder / "sample_0000").glob("*.png"))), 9)
            self.assertAlmostEqual(stillness(rows, "camera_1")[0]["corner_rms_px"], 0.2)
            new = Path(root) / "new"
            new.mkdir()
            visits = []
            continue_handeye(folder, new, manifest, {k: [] for k in CAMERAS}, {}, visits)
            self.assertEqual(len(visits), 1)
            self.assertEqual(len(list((new / "sample_0000").glob("*.png"))), 9)
            self.assertTrue((new / "sample_0000" / "feedback.json").is_file())
            with self.assertRaises(FileExistsError):
                save_group(folder, "sample_0000", robot, c, earlier, [robot])
        b["camera_1"]["frame_number"] = 0
        with self.assertRaisesRegex(ValueError, "帧号"):
            web_burst([a, b, c], c)
        with self.assertRaisesRegex(ValueError, "缓存"):
            web_burst([], c)
