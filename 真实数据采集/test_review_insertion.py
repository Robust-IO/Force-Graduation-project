"""Offline tests of clock, stream and geometry checks. No devices are queried."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from review_insertion import loads, publish, read_stream
from usb_slip import Stereo, patch_shift, red_edge


class ReviewTests(unittest.TestCase):
    def test_noise_does_not_create_a_sustained_load(self):
        t = np.arange(500) / 100
        force = np.zeros(500)
        self.assertEqual(loads(t, force), [])
        force[15:21] = 55
        force[100:170] = 2
        force[110] = 0
        force[200:301] = 4
        force[230] = 8
        one, two = loads(t, force)
        self.assertEqual([one["start_s"], one["end_s"]], [1.0, 1.69])
        self.assertEqual([two["peak_s"], two["peak_N"]], [2.3, 8.0])

    def test_video_index_and_clock(self):
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)
            name = "camera_0"
            meta = {
                "start_monotonic_ns": 10,
                "duration_ns": 100000000,
                "streams": {name: {"count": 2, "error": None, "invalid": 0}},
            }
            rows = [{"timestamp": 10 + i * 33333333, "sequence": i + 4, "camera_0": i} for i in (0, 1)]
            log = folder / (name + ".jsonl")
            log.write_text("".join(json.dumps(r) + "\n" for r in rows))
            binary = folder / (name + ".yuy2")
            binary.write_bytes(bytes(614400 * 2))
            t, _, report = read_stream(folder, meta, name)
            self.assertAlmostEqual(t[1], 0.033333333)
            self.assertEqual(report["nonconsecutive_sequences"], 0)
            binary.write_bytes(bytes(100))
            with self.assertRaisesRegex(ValueError, "视频大小"):
                read_stream(folder, meta, name)
            log.write_text("".join(json.dumps(r) + "\n" for r in rows[::-1]))
            with self.assertRaisesRegex(ValueError, "时间"):
                read_stream(folder, meta, name)

    def test_stereo_reconstructs_known_seam_on_both_views(self):
        stereo = Stereo({"camera_0": "261443062945", "camera_1": "261143060065"})
        p0 = np.array([[-0.12, -10.5, 102.5]])
        p1 = np.array([[-0.12, -5.5, 106.5]])
        out = []
        for p in (p0, p1):
            stripe = p + np.column_stack([np.linspace(-6, 6, 101), np.zeros((101, 2))])
            xy = []
            for n, xyz in enumerate((stripe, (stripe - stereo.b) @ stereo.r)):
                projected = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3), stereo.k[n], stereo.d[n])[0]
                xy.append(projected.reshape(-1, 2))
            with patch("usb_slip.red_edge", side_effect=xy):
                result = stereo.measure([None, None], 26)
                self.assertIsNotNone(result)
                out.append(result[1:3])
        self.assertAlmostEqual(np.linalg.norm(out[1] - out[0]), np.linalg.norm(p1 - p0), delta=0.06)
        with self.assertRaisesRegex(ValueError, "设备"):
            Stereo({"camera_0": "mismatched"})

    def test_red_feature_loss_and_no_texture_are_not_a_measurement(self):
        image = np.zeros((480, 640, 3), np.uint8)
        self.assertEqual(len(red_edge(image, 0, 26)), 0)
        self.assertTrue(np.isnan(patch_shift(image, np.zeros((66, 79), np.uint8), (276, 379, 355, 445))))
        image[201:261, 300:352, 2] = 150
        pts = red_edge(image, 0, 26)
        self.assertGreater(len(pts), 22)
        self.assertAlmostEqual(np.median(pts[:, 1]), 201, delta=2)

    def test_html_is_local_and_escapes_payload(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp)
            publish(dest, {}, np.zeros((1, 13)), {"session": "</script><script>not_safe</script>"})
            html = (dest / "index.html").read_text()
            self.assertNotIn("__PAYLOAD__", html)
            self.assertNotIn("<script>not_safe", html)
            self.assertNotIn("fetch(", html)


class InterruptedReviewTests(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.folder = Path(self.root.name)
        self.times = np.arange(0, 2, 0.01)
        self.manifest = {
            "interrupted": True,
            "frame_bytes": 614400,
            "start_monotonic_ns": 10,
            "duration_ns": 120000000000,
            "camera_format": "format=YUY2,width=640,height=480",
            "cameras": {},
            "streams": {},
        }
        for name in ("robot", "gripper", "camera_0", "camera_1", "camera_2"):
            if name == "robot":
                rows = [
                    {
                        "timestamp": 10 + round(t * 1e9),
                        "ft_active": True,
                        "tcp_pose": [0] * 6,
                        "wrench_raw": [0] * 6,
                        "wrench_reference": [2.0 if t > 1 else 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    }
                    for t in self.times
                ]
            elif name == "gripper":
                rows = [
                    {
                        "timestamp": 10 + round(t * 1e9),
                        "gripper_state": {"position": 149, "status": 177, "fault": 0, "current_raw": 124},
                    }
                    for t in self.times[:-2]
                ]
            else:
                rows = [
                    dict(timestamp=10 + round(t * 1e9), sequence=i, **{name: i})
                    for i, t in enumerate(self.times[::4])
                ]
                with (self.folder / f"{name}.yuy2").open("wb") as f:
                    f.truncate(len(rows) * 614400)
            (self.folder / f"{name}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
            self.manifest["streams"][name] = {"count": len(rows), "invalid": 0, "error": None}
        (self.folder / "manifest.json").write_text(json.dumps(self.manifest))

    def test_fixture_does_not_measure_red_tape_or_accept_force_codes(self):
        from review_insertion import calculate

        self.manifest["operator_reported_mount"] = "fixture"
        (self.folder / "manifest.json").write_text(json.dumps(self.manifest))
        with patch("review_insertion.track") as track:
            metrics, _, page = calculate(self.folder, (0.1, 0.5), None, None, None, allow_interrupted=True)
            track.assert_not_called()
        self.assertEqual(metrics["stereo_status"], "disabled_fixed_tool")
        self.assertTrue(page["fixedTool"])
        with self.assertRaisesRegex(ValueError, "固定夹具"):
            calculate(self.folder, (0.1, 0.5), None, None, 128, allow_interrupted=True)

    def test_partial_requires_opt_in_and_common_end_uses_actual_samples(self):
        from review_insertion import calculate

        with self.assertRaisesRegex(ValueError, "allow-interrupted"):
            calculate(self.folder, (0.1, 0.5), None, None, None, skip_slip=True)
        metrics, trace, payload = calculate(
            self.folder, (0.1, 0.5), None, None, None, allow_interrupted=True, skip_slip=True
        )
        self.assertEqual(payload["duration"], 1.96)
        self.assertEqual(metrics["requested_duration_s"], 120)
        self.assertEqual(metrics["longest_recorded_duration_s"], 1.99)
        self.assertTrue(metrics["interrupted"])
        self.assertEqual(metrics["stereo_status"], "disabled_by_operator_rotation_or_occlusion")
        self.assertTrue(np.isnan(trace[:, 4]).all())
        self.assertEqual(metrics["current_raw_range"], [124, 124])
        self.assertIsNone(payload["gripForceCode"])
        self.assertEqual(metrics["actual_outcome"], "not_automatically_classified")
        with self.assertRaisesRegex(ValueError, "区间|时间"):
            calculate(self.folder, (2.1, 2.5), None, None, None, allow_interrupted=True, skip_slip=True)

    def test_opt_in_still_rejects_truncated_video_or_json(self):
        from review_insertion import calculate

        with (self.folder / "camera_1.yuy2").open("ab") as f:
            f.write(b"x")
        with self.assertRaisesRegex(ValueError, "视频大小"):
            calculate(self.folder, (0.1, 0.5), None, None, None, allow_interrupted=True, skip_slip=True)
        (self.folder / "robot.jsonl").write_text('{"timestamp":')
        with self.assertRaises(json.JSONDecodeError):
            calculate(self.folder, (0.1, 0.5), None, None, None, allow_interrupted=True, skip_slip=True)

    def test_page_discloses_interruption_and_no_slip(self):
        from review_insertion import calculate

        metrics, trace, payload = calculate(
            self.folder, (0.1, 0.5), None, None, None, allow_interrupted=True, skip_slip=True
        )
        publish(self.folder, metrics, trace, payload)
        text = (self.folder / "index.html").read_text()
        self.assertIn('"interrupted":true', text)
        self.assertIn('"stereoDisabled":true', text)
        self.assertIn("recordingBoundary", text)
