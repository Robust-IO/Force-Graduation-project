"""Synthetic packets and offline files only."""

import json
import struct
import tempfile
import unittest
from copy import deepcopy
from datetime import datetime, timedelta
from pathlib import Path

import numpy as np
import wrench_check as wc


def row(i, *, force=(0.2, 6.5, -33.9, -0.1, 0.41, 0.41), yaw=179.999):
    stamp = datetime(2015, 3, 10) + timedelta(milliseconds=i * 10)
    packet = bytearray(900)
    struct.pack_into("<BBiiB", packet, 5, 1, 1, 0, 0, 1)
    packet[2] = i % 256
    for off in (64, 112):
        struct.pack_into("<6d", packet, off, -455.0, 17.0, 356.0, 180.0, 0.0, yaw)
    struct.pack_into("<6d", packet, 452, *force)
    struct.pack_into("<6d", packet, 500, *np.asarray(force) + 1)
    packet[548] = 1
    struct.pack_into("<i", packet, 550, 1)
    struct.pack_into(
        "<H5BH",
        packet,
        871,
        stamp.year,
        stamp.month,
        stamp.day,
        stamp.hour,
        stamp.minute,
        stamp.second,
        stamp.microsecond // 1000,
    )
    return wc.decode_row(packet, 1_000_000_000 + i * 10_000_000, 1_800_000_000_000_000_000 + i * 10_000_000)


def dataset(**kwargs):
    return [row(i, **kwargs) for i in range(301)]


class WrenchTest(unittest.TestCase):
    def test_decoding_timestamps_and_rollover(self):
        rows = dataset()
        self.assertEqual(rows[0]["wrench_reference"], [1.2, 7.5, -32.9, 0.9, 1.41, 1.41])
        self.assertEqual(rows[0]["controller_time"], [2015, 3, 10, 0, 0, 0, 0])
        summary = wc.summarize(rows)
        self.assertTrue(summary["valid_baseline"])
        self.assertAlmostEqual(summary["feedback_hz"], 100.0)
        self.assertAlmostEqual(summary["controller_duration_s"], 3.0)

    def test_euler_wrap_and_position_motion(self):
        rows = dataset()
        for entry in rows[::2]:
            entry["tcp_pose_mm_deg"][5] = -179.999
        self.assertTrue(wc.summarize(rows)["valid_baseline"])
        rows[-1]["tcp_pose_mm_deg"][0] += 0.21
        with self.assertRaisesRegex(ValueError, "运动"):
            wc.summarize(rows)
        rows = dataset()
        rows[-1]["joint_positions_deg"][2] += 0.11
        with self.assertRaisesRegex(ValueError, "运动"):
            wc.summarize(rows)

    def test_stale_and_invalid_packets(self):
        for key, value in (
            ("ft_active", False),
            ("robot_stopped", False),
            ("robot_fault", True),
            ("wrench_raw", [float("nan")] * 6),
            ("controller_time", [0] * 7),
        ):
            bad = row(1)
            bad[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                wc.validate_row(bad)
        before = row(0)
        for key, value in (
            ("frame", 0),
            ("timestamp_monotonic_ns", before["timestamp_monotonic_ns"]),
            ("controller_time", before["controller_time"]),
            ("tool_user", [1, 0]),
        ):
            after = row(1)
            after[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                wc.validate_row(after, before)
        with self.assertRaisesRegex(ValueError, "250"):
            wc.validate_row(row(26), row(0))
        rows = dataset()
        for entry in rows:
            entry["timestamp_monotonic_ns"] = int(entry["timestamp_monotonic_ns"] * 1.1)
        with self.assertRaisesRegex(ValueError, "积压"):
            wc.summarize(rows)

    def test_force_noise_and_drift(self):
        rows = dataset()
        for i, entry in enumerate(rows):
            entry["wrench_raw"][0] += i / 300
        summary = wc.summarize(rows)
        self.assertFalse(summary["valid_baseline"])
        self.assertIn("Fx 首尾漂移过大", summary["warnings"])

    def test_duplicated_torque_cannot_pass_moment_validation(self):
        rows = dataset()
        for entry in rows[::2]:
            entry["wrench_raw"][4:] = [0.42, 0.42]
        summary = wc.summarize(rows)
        self.assertTrue(summary["valid_baseline"])
        self.assertTrue(summary["raw_ty_tz_identical"])
        self.assertEqual(summary["raw_ty_changes"], 300)
        with self.assertRaisesRegex(ValueError, "独立力矩"):
            wc.compare(summary, summary, expected_moment=[0, 0, 1])
        other = deepcopy(summary)
        other["wrench_reference"]["mean"][5] += 0.12
        result = wc.compare(summary, other, expected_moment=[0, 0, 0.12], source="reference")
        self.assertTrue(result["moment_response"]["consistent_with_expected"])
        self.assertEqual(result["delta_raw"][5], 0)
        self.assertAlmostEqual(result["delta_reference"][5], 0.12)
        self.assertIn("channel_warning", result)
        with self.assertRaises(ValueError):
            wc.compare(summary, other, source="mixed")
        rows[0]["wrench_raw"][5] = 0.40
        self.assertFalse(wc.summarize(rows)["raw_ty_tz_identical"])

    def test_compare_and_axis_sign(self):
        before = wc.summarize(dataset())
        after = wc.summarize(dataset(force=(0.2, 6.5, -35.862, -0.1, 0.41, 0.41), yaw=-179.999))
        result = wc.compare(before, after, [0, 0, -1.962])
        self.assertTrue(result["force_response"]["consistent_with_expected"])
        self.assertAlmostEqual(result["delta_raw"][2], -1.962)
        self.assertFalse(wc.compare(before, after, [0, 0, 1.962])["force_response"]["consistent_with_expected"])
        self.assertFalse(wc.compare(before, before, [1, 0, 0])["force_response"]["detectable"])
        for expected in ([0, 0, 0], [float("nan"), 0, 0]):
            with self.assertRaises(ValueError):
                wc.compare(before, after, expected)
        after["tcp_pose_mm_deg"][0] += 0.51
        with self.assertRaisesRegex(ValueError, "位姿差"):
            wc.compare(before, after)

    def test_capture_revalidation_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "run"
            result = wc.capture(folder, iter(dataset()), 2.0, "empty")
            self.assertTrue(result["valid_baseline"])
            self.assertFalse(result["hardware_zero_written"])
            self.assertTrue(wc.load_snapshot(folder)["valid_baseline"])
            with self.assertRaises(FileExistsError):
                wc.capture(folder, iter(dataset()), 2.0, "empty")
            rows = [json.loads(line) for line in (folder / "samples.jsonl").read_text().splitlines()]
            rows[-1]["tcp_pose_mm_deg"][0] += 1
            (folder / "samples.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
            with self.assertRaises(ValueError):
                wc.load_snapshot(folder)

    def test_partial_failure_preserved_and_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "failed"
            result = wc.capture(folder, iter([row(0), row(0)]), 2.0, "empty")
            self.assertFalse(result["valid_baseline"])
            self.assertEqual(result["sample_count"], 2)
            self.assertIsNotNone(result["error"])
            with self.assertRaises(ValueError):
                wc.load_snapshot(folder)
            with self.assertRaises(ValueError):
                wc.capture(Path(tmp) / "invalid", iter([]), float("nan"), "empty")

    def test_short_or_mismatched_summary_rejected(self):
        with self.assertRaises(ValueError):
            wc.summarize(dataset()[:100])
        summary = wc.summarize(dataset())
        other = deepcopy(summary)
        other["tool_user"] = [2, 0]
        with self.assertRaises(ValueError):
            wc.compare(summary, other)


if __name__ == "__main__":
    unittest.main()
