"""Synthetic input only. No camera, robot or gripper connection is needed."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import tz_report
import tz_test
from test_wrench_check import row


class TzTest(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(1200) / 100
        self.rows = [row(i) for i in range(len(self.t))]
        for i, r in enumerate(self.rows):
            r["timestamp"] = r["timestamp_monotonic_ns"]
            r["wrench_reference"][4] = 0.4 + 0.02 * np.sin(i * 0.15)
            r["wrench_reference"][5] = -0.04

    def pulse(self, start, end, value):
        for i in np.flatnonzero((self.t >= start) & (self.t < end)):
            self.rows[i]["wrench_reference"][5] += value

    def analyze(self, baseline=(0.3, 2.5)):
        return tz_report.analyze(self.t, self.rows, baseline)

    def test_negative_first_uneven_timing_and_signed_repeats(self):
        for p in [(3.1, 3.6, -0.2), (4.6, 6.2, 0.15), (7, 8, 0.09), (9.7, 10.1, -0.08)]:
            self.pulse(*p)
        s = self.analyze()
        self.assertEqual((s["positive"], s["negative"]), (2, 2))
        self.assertEqual(s["raw_ty_tz_equal_count"], len(self.t))
        self.assertEqual(s["reference_ty_tz_equal_count"], 0)
        self.assertEqual(s["warnings"], [])
        np.testing.assert_allclose([e["peak_delta_Nm"] for e in s["events"]], [-0.2, 0.15, 0.09, -0.08])
        self.assertFalse(s["direction_verified"] or s["absolute_gain_verified"])

    def test_early_start_and_reselected_baseline(self):
        self.pulse(0, 1.8, 0.16)
        self.pulse(5.4, 6.9, -0.17)
        s = self.analyze((2.5, 4))
        self.assertEqual([e["start_s"] for e in s["events"]], [0, 5.4])
        self.assertEqual((s["positive"], s["negative"]), (1, 1))

    def test_short_spike_and_noise_do_not_count(self):
        self.pulse(4.1, 4.12, 0.6)
        self.pulse(7.5, 11, 0.009)
        self.assertEqual(self.analyze()["events"], [])
        with self.assertRaisesRegex(ValueError, "基线"):
            self.analyze((3, 3.2))

    def test_motion_unreleased_and_copied_signal_flagged(self):
        self.pulse(4, 12, 0.2)
        self.rows[590]["joint_positions_deg"][5] += 0.4
        for r in self.rows:
            r["wrench_reference"][4] = r["wrench_reference"][5]
        s = self.analyze()
        self.assertFalse(s["events"][0]["returned"])
        self.assertEqual(s["reference_ty_tz_equal_count"], len(self.t))
        for msg in ("姿态", "末秒", "参考 Ty", "回零"):
            self.assertIn(msg, " ".join(s["warnings"]))

    def test_stale_and_faulted_samples(self):
        self.rows[600]["frame"] = self.rows[599]["frame"]
        self.assertIn("未更新", " ".join(self.analyze()["warnings"]))
        self.rows[620]["robot_fault"] = True
        with self.assertRaisesRegex(ValueError, "无故障"):
            self.analyze()

    def test_failed_camera_never_starts_countdown(self):
        def unavailable():
            raise OSError("offline")
            yield

        with tempfile.TemporaryDirectory() as d:
            target = Path(d) / "failed"
            with patch("builtins.print") as log:
                self.assertFalse(
                    tz_test.record.record(
                        target, {"camera_0": unavailable()}, 30, stop_on_error=True, progress=self.fail
                    )
                )
            self.assertNotIn("开始采集", str(log.call_args_list))
            self.assertIsNone(json.loads((target / "manifest.json").read_text())["start_monotonic_ns"])

    def test_review_never_opens_hardware_and_retains_partial_data(self):
        with tempfile.TemporaryDirectory() as d:
            source = Path(d) / "tz_offline"
            source.mkdir()
            meta = {
                "streams": {},
                "frame_bytes": 614400,
                "duration_ns": 30000000000,
                "start_monotonic_ns": self.rows[0]["timestamp"],
                "camera_format": tz_test.record.CAPS,
                "interrupted": True,
            }
            for name in ("robot", *tz_report.CAMERAS):
                rows = self.rows
                if name != "robot":
                    rows = [
                        {"timestamp": r["timestamp"], "sequence": i, name: i}
                        for i, r in enumerate(self.rows[::4])
                    ]
                    with (source / (name + ".yuy2")).open("xb") as video:
                        video.truncate(614400 * len(rows))
                (source / (name + ".jsonl")).write_text("".join(json.dumps(r) + "\n" for r in rows))
                meta["streams"][name] = {"count": len(rows), "error": None, "invalid": 0}
            (source / "manifest.json").write_text(json.dumps(meta))
            with (
                patch.object(tz_test, "capture") as capture,
                patch.object(tz_report, "HERE", Path(d)),
                patch.object(tz_report.shutil, "which", return_value=None),
            ):
                (Path(d) / "tz_view.html.in").write_text((tz_test.HERE / "tz_view.html.in").read_text())
                tz_test.main(["--review", str(source), "--baseline", "0.5", "1.9"])
                capture.assert_not_called()
                out = next((Path(d) / "outputs").iterdir())
                report = json.loads((out / "summary.json").read_text())
                self.assertTrue(report["interrupted"])
                self.assertIn('"hasVideo":false', (out / "index.html").read_text())
                self.assertTrue((out / "wrench.csv").is_file())
                (source / "camera_0.yuy2").write_bytes(b"x")
                with self.assertRaisesRegex(ValueError, "视频大小"):
                    tz_report.review(source, (0.3, 2.5))


if __name__ == "__main__":
    unittest.main()
