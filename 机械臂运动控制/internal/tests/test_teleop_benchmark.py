"""Synthetic input benchmark, no network or serial devices."""
import csv
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from internal.teleop_benchmark import evaluate, read_samples
from internal.teleop_limits import DEFAULT_WORKSPACE
from internal.teleop_mapping import STAGES

START = (-410., -144., 360., 180., 0., 142.)


class BenchmarkTest(unittest.TestCase):
    def test_small_motion_and_reversal(self):
        samples = []
        for i in range(801):
            t = i / 100
            f = math.sin(2*math.pi*t/4)
            samples.append(SimpleNamespace(stamp=t, xyz=(20*f, 10*f, 5*f), tcp_yaw=2*f,
                                           tilt=10., opening=0.))
        results = {}
        for stage in STAGES:
            r = evaluate(samples, START, stage, False, DEFAULT_WORKSPACE)
            self.assertEqual(r["workspace_ticks"], 0)
            self.assertIsNone(r["first_pause_s"])
            self.assertIsNone(r["edge_stop_s"])
            self.assertLessEqual(r["joint_speed"], 18. + 1e-8)
            results[stage] = r["mean"]
        for axis in (0, 1):
            self.assertLess(results["step2"][axis], results["baseline"][axis])

    def test_stationary_replay(self):
        samples = [SimpleNamespace(stamp=i*.01,xyz=(0.,0.,0.),tcp_yaw=0.,tilt=0.,opening=0.)
                   for i in range(30)]
        workspace = SimpleNamespace(contains=lambda p:True)
        with patch("socket.create_connection",side_effect=AssertionError("device access")):
            result = evaluate(samples,START,"step1",False,workspace,lambda xyz,rz,step,w,previous,motion:(step,""))
        self.assertEqual(result["peak"],[0.,0.])
        self.assertEqual(result["joint_speed"],0.)
        self.assertEqual(result["release_mm"],0.)
        self.assertIsNone(result["first_pause_s"])

    def test_sample_reader_rejects_gaps(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/"input.csv"
            fields = ["t_s","master_x","master_y","master_z","master_yaw","tilt_deg",*[f"j{i}" for i in range(1,7)]]
            with path.open("w") as file:
                writer=csv.DictWriter(file,fieldnames=fields)
                writer.writeheader()
                for i in range(8):
                    writer.writerow(dict.fromkeys(fields,i))
            with self.assertRaisesRegex(ValueError,"时间间隔"):
                read_samples(path)
