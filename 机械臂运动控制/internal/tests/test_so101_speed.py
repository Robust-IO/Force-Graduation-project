"""Synthetic SO-101 samples and an in-memory servo bus only."""
import csv
import signal
import unittest
from dataclasses import replace
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import so101_speed as recorder

from .test_teleop import CAL, Serial, sample


class SpeedTest(unittest.TestCase):
    def rows(self, samples, seconds=60.):
        stream = StringIO()
        pending = iter(samples)
        count = 0

        def read():
            nonlocal count
            count += 1
            return next(pending)

        with patch.object(recorder, "time") as clock, patch("builtins.print"):
            clock.monotonic.return_value = 0.
            recorder.record(stream, read, seconds, lambda: count == len(samples))
        stream.seek(0)
        return list(csv.DictReader(stream))

    def test_pose_and_speed_use_actual_time(self):
        samples = [replace(sample(), stamp=i*.011, xyz=(i*3., -i*4., 0.), tcp_yaw=178.+i)
                   for i in range(7)]
        rows = self.rows(samples)
        self.assertEqual(len(rows), 7)
        self.assertTrue(all(not r["speed_mm_s"] for r in rows[:6]))
        self.assertEqual(float(rows[-1]["master_yaw"]), 184.)
        self.assertAlmostEqual(float(rows[-1]["speed_mm_s"]), 30./.066)
        self.assertAlmostEqual(float(rows[-1]["vy_mm_s"]), -24./.066)
        self.assertAlmostEqual(float(rows[-1]["rz_deg_s"]), 6./.066)

    def test_invalid_yaw_and_gap_do_not_make_speed_spikes(self):
        samples = [replace(sample(i), stamp=i*.01 + (.1 if i >= 16 else 0.),
                           tcp_yaw=None if i == 7 else (179. if i < 7 else -179.))
                   for i in range(23)]
        rows = self.rows(samples)
        self.assertEqual(rows[7]["master_yaw"], "")
        self.assertAlmostEqual(float(rows[7]["speed_mm_s"]), 100.)
        self.assertEqual(rows[8]["yaw_segment"], "2")
        self.assertTrue(all(not r["rz_deg_s"] for r in rows[7:14]))
        self.assertEqual(float(rows[14]["rz_deg_s"]), 0.)
        self.assertEqual(rows[16]["yaw_segment"], "3")
        self.assertTrue(all(not r["speed_mm_s"] for r in rows[16:22]))
        self.assertAlmostEqual(float(rows[22]["speed_mm_s"]), 100.)

    def test_read_only_ctrl_c_saves_and_closes(self):
        device = Serial()
        handlers = {}
        original = recorder.so101.positions

        def read(*args):
            raw = original(*args)
            handlers[signal.SIGINT]()
            return raw

        with TemporaryDirectory() as tmp, patch.object(recorder, "DIRECTORY", Path(tmp)), \
                patch("sys.argv", ["so101_speed.py"]), patch("builtins.print"), \
                patch("signal.signal", side_effect=handlers.__setitem__), \
                patch.object(recorder.so101, "load_calibration", return_value=CAL), \
                patch.object(recorder.so101, "positions", side_effect=read), \
                patch("serial.Serial", return_value=device), \
                patch("socket.create_connection", side_effect=AssertionError("unexpected network access")):
            recorder.main()
            self.assertTrue(device.closed)
            path, = Path(tmp).glob("*.csv")
            with path.open() as stream:
                row, = csv.DictReader(stream)
            self.assertEqual(row["j1"], "2011")
            self.assertNotIn(None, row)
            self.assertTrue(row["master_x"])

    def test_bad_duration_does_not_open_device(self):
        for value in ("nan", "inf", "0", "-1"):
            with self.subTest(value=value), patch("sys.argv", ["so101_speed.py", "--seconds", value]), \
                    patch("sys.stderr", StringIO()), patch.object(recorder.so101, "leader") as leader:
                with self.assertRaises(SystemExit):
                    recorder.main()
                leader.assert_not_called()
