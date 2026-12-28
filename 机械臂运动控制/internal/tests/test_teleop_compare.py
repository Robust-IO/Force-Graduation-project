"""Known synthetic paths, synthetic CSV and no device access."""

import csv
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from internal.teleop_compare import (
    Input,
    compare,
    errors,
    evaluate,
    read_inputs,
    recorded_feedback,
    reversal_response,
    summary,
    validate,
)

START = (-410.0, -144.0, 360.0, 180.0, 0.0, 142.0)


class CompareTest(unittest.TestCase):
    def stationary(self):
        times = np.arange(101) * 0.01
        pose = (*START[:3], 0.0)
        return Input("stationary", times, np.tile(pose, (len(times), 1)), pose, 142.0, False)

    def test_stationary_replay_never_opens_devices(self):
        with (
            patch("socket.create_connection", side_effect=AssertionError("device access")),
            patch("serial.Serial", side_effect=AssertionError("serial access")),
        ):
            result = evaluate(self.stationary(), "tracking")
        self.assertEqual(result["samples"], 126)
        self.assertEqual(result["ideal_error"]["peak"], [0.0, 0.0])
        self.assertEqual(result["peak_speed"], [0.0, 0.0])
        self.assertEqual(result["release_mm"], 0.0)
        self.assertEqual(result["stop_reason"], "")

    def test_feedback_profile_and_recorded_failure(self):
        case = self.stationary()
        case.targets[:, 0] -= 10 * case.times
        r = evaluate(case, "adaptive", feedback=True)
        self.assertFalse(r["stop_reason"])
        self.assertLessEqual(r["release_mm"], 2.5)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "session.csv"
            path.write_text(
                "kind,t_s,actual_x,actual_y,actual_z,actual_rz,cmd_x,cmd_y,cmd_z,cmd_rz\n"
                "command,0,,,,,0,0,0,0\n"
                "feedback,0.04,0,0,0,0,,,,\n"
                "feedback,0.08,0,1,0,0,,,,\n"
            )
            report = recorded_feedback(path)
            self.assertEqual(report["frames"], 1)
            self.assertEqual(sum(report["faults"].values()), 1)

    def test_stops_at_first_mapping_mismatch(self):
        case = self.stationary()
        case.targets[:, 0] -= 100 * case.times
        result = evaluate(case, "tracking")
        self.assertEqual(result["stop_reason"], "目标落差过大")
        self.assertLess(result["simulated_seconds"], case.times[-1])
        self.assertGreaterEqual(result["first_mismatch_s"], 0.4)
        self.assertLess(result["release_mm"], 4.0)

    def test_both_controllers_share_comparison_interval(self):
        case = self.stationary()
        case.targets[:, 0] -= 100 * case.times
        pair = compare(case, design=True)
        self.assertEqual(pair[0]["common_seconds"], pair[1]["common_seconds"])
        self.assertEqual(pair[0]["design"], False)
        self.assertEqual(pair[1]["design"], True)
        self.assertLess(pair[0]["common_seconds"], case.times[-1])
        self.assertLessEqual(pair[1]["common_effective_error"]["peak"][0], 8.0)

    def test_last_fractional_frame_is_consumed(self):
        case = self.stationary()
        case = replace(case, times=case.times[:4], targets=case.targets[:4])
        case.targets[-1, 0] -= 0.1
        result = evaluate(case, "adaptive")
        self.assertGreater(result["ideal_error"]["peak"][0], 0.0)
        self.assertEqual(result["stop_reason"], "")
        self.assertLess(result["simulated_seconds"], case.times[-1] + 2 * 0.008)

    def test_metric_units_and_reversal(self):
        value = errors([[3.0, 4.0, 0.0, -2.0]], [[0.0, 0.0, 0.0, 0.0]])
        self.assertEqual(summary(value)["peak"], [5.0, 2.0])
        times = np.arange(251) * 0.008
        target = np.zeros((len(times), 4))
        target[:, 0] = np.where(times <= 1.0, times * 10, 20 - times * 10)
        velocity = np.zeros_like(target)
        velocity[:, 0] = np.where(times <= 1.12, 10.0, -10.0)
        result = reversal_response(times, target, velocity)
        self.assertEqual(result["count"], 1)
        self.assertEqual(result["missed"], 0)
        self.assertGreater(result["peak_ms"], 50.0)
        self.assertLess(result["peak_ms"], 150.0)

    def test_invalid_timestamp_or_pose(self):
        for mutate in (
            lambda c: replace(c, times=np.full(len(c.times), 0.0)),
            lambda c: replace(c, targets=np.full(c.targets.shape, float("nan"))),
            lambda c: replace(c, times=c.times * 10),
        ):
            with self.assertRaises(ValueError):
                validate(mutate(self.stationary()))

    def test_trace_origin_preserves_experiment_angle(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "record.csv"
            origin = dict(
                kind="origin",
                t_s=20.0,
                base_x=-420.0,
                base_y=-100.0,
                base_z=400.0,
                base_rz=-6.0,
                workspace_low_x=-510.0,
                workspace_low_y=-264.0,
                workspace_low_z=295.0,
                workspace_high_x=-310.0,
                workspace_high_y=-24.0,
                workspace_high_z=540.0,
            )
            leaders = [
                dict(
                    kind="leader",
                    t_s=20 + i * 0.01,
                    requested_x=-420 - i * 0.1,
                    requested_y=-100.0,
                    requested_z=400.0,
                    requested_rz=-6 + i * 0.02,
                    scale=1.5,
                )
                for i in range(8)
            ]
            fields = list(dict.fromkeys(key for row in [origin, *leaders] for key in row))
            with path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                writer.writerows([origin, *leaders])
            (case,) = read_inputs(path, START)
            self.assertEqual(case.start, (-420.0, -100.0, 400.0, -6.0))
            self.assertEqual(case.yaw_zero, 142.0)
            self.assertEqual(case.targets[-1, 3], -5.86)
            self.assertTrue(case.coarse)

    def test_speed_trial_segments_rebase_without_changing_scale(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "speed.csv"
            fields = [
                "t_s",
                "master_x",
                "master_y",
                "master_z",
                "master_yaw",
                "tilt_deg",
                *[f"j{i}" for i in range(1, 7)],
            ]
            with path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                for i in range(201):
                    row = dict.fromkeys(fields, 0)
                    row.update(t_s=i * 0.01, master_x=i * 0.1, master_yaw=i * 0.01)
                    writer.writerow(row)
            cases = read_inputs(path, START, 1.0)
            self.assertEqual(len(cases), 4)
            for case in cases:
                self.assertEqual(tuple(case.targets[0]), (*START[:3], 0.0))
                self.assertAlmostEqual(case.targets[-1, 0] - START[0], -9.9 * (1.5 if case.coarse else 0.3))
                self.assertAlmostEqual(case.targets[-1, 3], 0.99)
