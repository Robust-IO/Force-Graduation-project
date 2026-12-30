import unittest

import numpy as np
from calibration_capture import RobotHistory
from calibration_core import tcp_transform
from handeye_live import annotate_sample, check_new_pose, coverage, preview


class LiveTests(unittest.TestCase):
    def test_stale_feedback_and_temporal_center(self):
        h = RobotHistory("unused")
        h.rows.extend(
            {"host_monotonic_ns": i * 10_000_000, "frame": i, "T_base_tool": np.eye(4).tolist()}
            for i in range(100)
        )
        self.assertEqual(h.stationary(800_000_000, 840_000_000)["frame"], 82)
        h.rows[62]["frame"] = 61
        with self.assertRaisesRegex(ValueError, "帧计数"):
            h.stationary(800_000_000, 840_000_000)
        for _ in range(14):
            del h.rows[53]
        with self.assertRaisesRegex(ValueError, "反馈中断"):
            h.stationary(800_000_000, 840_000_000)

    def test_coverage_is_per_wrist_and_holds_out_every_fifth(self):
        poses = [
            tcp_transform([i * 6, 0, 0, 180 + (25 if i % 3 == 1 else 0), 18 * (i % 2), 135]) for i in range(25)
        ]
        self.assertEqual(coverage(poses), "READY")
        self.assertEqual(coverage(poses[:15]), "MIN OK")
        single_axis = [tcp_transform([0, 0, 0, 180, 20 if i % 5 == 0 else 0, i * 4]) for i in range(25)]
        self.assertIn("TWO AXES", coverage(single_axis))
        with self.assertRaisesRegex(ValueError, "重复"):
            check_new_pose(poses, tcp_transform([0, 0, 0, -180, 0, 135]))
        check_new_pose(poses, tcp_transform([0, 0, 0, 180, 0, 140]))

    def test_preview_is_non_destructive(self):
        frame = np.zeros((720, 1280, 3), np.uint8)
        samples = {"camera_2": {"pixels": frame, "observation": None, "board_stable": False}}
        for zoom in (True, False):
            pane = preview(samples, {}, {}, 0, "FR5 STILL", large_global=zoom)
            self.assertEqual(pane.shape, (914, 1280, 3))
            self.assertEqual(int(frame.sum()), 0)
        self.assertFalse(annotate_sample(samples["camera_2"], {}))


class RecoveryTests(unittest.TestCase):
    def test_motion_skew_expires_only_after_fresh_static_window(self):
        history = RobotHistory("unused")
        for i in range(120):
            history.rows.append(
                {
                    "host_monotonic_ns": i * 10_000_000,
                    "frame": i,
                    "tool": 0,
                    "workpiece": 0,
                    "tcp_flange_error_mm_deg": [0.3 if i == 47 else 0.001, 0.0003],
                    "T_base_tool": np.eye(4).tolist(),
                }
            )
        with self.assertRaisesRegex(ValueError, "法兰"):
            history.stationary(650_000_000, 690_000_000)
        self.assertEqual(history.stationary(1_000_000_000, 1_040_000_000)["frame"], 102)
        history.rows[-16]["tool"] = 1
        with self.assertRaisesRegex(ValueError, "工具"):
            history.stationary(1_000_000_000, 1_040_000_000)
        history.rows[-16]["tool"] = 0
        history.rows[-16]["tcp_flange_error_mm_deg"] = [0, 0.2]
        with self.assertRaisesRegex(ValueError, "法兰"):
            history.stationary(1_000_000_000, 1_040_000_000)

    def test_retry_after_packet_drop(self):
        import struct
        from unittest.mock import MagicMock, patch

        history = RobotHistory("unused")
        packet = bytearray(880)
        struct.pack_into("<d", packet, 112, 0.21)
        self.assertAlmostEqual(history.decode_row(packet, 42)["tcp_flange_error_mm_deg"][0], 0.21)
        history.rows.append({"old": True})
        sock = MagicMock()

        def next_packet(_stream):
            history.stop.set()
            return packet

        with (
            patch("calibration_capture.feedback_socket", side_effect=[OSError("test drop"), sock]) as reader,
            patch("calibration_capture.read_packet", side_effect=next_packet),
            patch.object(history.stop, "wait"),
        ):
            history.read()
        self.assertEqual(reader.call_count, 2)
        self.assertIsNone(history.error)
        self.assertEqual(len(history.rows), 1)
        self.assertNotIn("old", history.rows[0])

    def test_resume_keeps_original_and_rejects_profile_change(self):
        import json
        import tempfile
        from pathlib import Path

        from calibration_capture import continue_handeye
        from calibration_core import BOARD, write_json

        with tempfile.TemporaryDirectory() as root:
            old = Path(root) / "old"
            folder = old / "sample_0000"
            folder.mkdir(parents=True)
            original = {
                "schema_version": 1,
                "mode": "handeye",
                "board": BOARD,
                "cameras": {"camera_0": {"serial": "serial0"}},
                "samples": [],
            }
            write_json(old / "manifest.json", original)
            source = {
                "sample_id": "sample_0000",
                "robot": {"T_base_tool": np.eye(4).tolist()},
                "cameras": {
                    "camera_0": {
                        "image": "sample_0000/camera_0.png",
                        "board_stable": True,
                        "observation": {"ids": list(range(26))},
                    }
                },
            }
            write_json(folder / "sample.json", source)
            (folder / "camera_0.png").write_bytes(b"first")
            new = Path(root) / "new"
            new.mkdir()
            previously = {"camera_0": []}
            retained = []
            continue_handeye(old, new, original, previously, {}, retained)
            self.assertEqual(original["samples"], ["sample_0000"])
            self.assertEqual(len(retained), 1)
            self.assertEqual(len(previously["camera_0"]), 1)
            self.assertEqual((new / "sample_0000" / "camera_0.png").read_bytes(), b"first")
            self.assertEqual(json.loads((old / "manifest.json").read_text())["samples"], [])
            original["cameras"]["camera_0"]["serial"] = "other"
            with self.assertRaisesRegex(ValueError, "相同"):
                continue_handeye(old, new, original, previously, {}, retained)
