"""Deterministic command/feedback histories, without device access."""

from io import BytesIO
import math
from time import monotonic
import unittest
from unittest.mock import patch

from internal import servo_control as sc
from internal.motion_stats import MotionStats
from internal.teleop_feedback import AlignedFeedback, DELAY
from internal.teleop_trace import Trace
from .test_control import packet
from .test_servo import simulator


class AlignmentTests(unittest.TestCase):
    def run_history(self, trajectory, response, duration=1.0):
        guard = AlignedFeedback(0.0)
        result = []
        command_tick = 1
        for frame in range(1, round(duration / 0.01) + 1):
            stamp = frame * 0.01
            while command_tick * 0.008 <= stamp + 1e-10:
                t = command_tick * 0.008
                pose = trajectory(t)
                guard.record_command(t, pose[:3], pose[3])
                command_tick += 1
            actual = response(stamp)
            result.append(guard.observe(stamp, actual[:3], actual[3]))
        return guard, result

    def test_delayed_translation_and_yaw_with_reversal(self):
        def pose(t):
            u = max(t, 0.0)
            return (2 * math.sin(5 * u), math.sin(3 * u), 0.2 * u, math.sin(5 * u))

        _, rows = self.run_history(pose, lambda t: pose(t - DELAY), 2.0)
        self.assertFalse([reason for _, reasons in rows for reason in reasons])
        self.assertLess(max(row["aligned_error_mm"] for row, _ in rows), 0.001)
        self.assertLess(max(row["aligned_error_deg"] for row, _ in rows), 0.001)
        self.assertEqual(rows[-1][0]["aligned_delay_ms"], 62.0)

    def test_bounded_delay_window_cannot_explain_arbitrary_lag(self):
        def pose(t):
            return (30 * max(0.0, t), 0.0, 0.0, 7 * max(0.0, t))

        for delay in (0.02, 0.03, 0.04, 0.08, 0.12):
            with self.subTest(delay=delay):
                _, rows = self.run_history(pose, lambda t: pose(t - delay))
                reasons = [r for _, errors in rows for r in errors]
                self.assertEqual(bool(reasons), delay == 0.12)
                self.assertTrue(
                    all(0 <= row["matched_delay_ms"] <= 86.0 for row, _ in rows if row["aligned_ready"])
                )

    def test_interpolation_hold_and_warmup(self):
        guard = AlignedFeedback(0.0)
        guard.record_command(0.008, (0.08, -0.04, 0.0), 0.016)
        guard.record_command(0.016, (0.16, -0.08, 0.0), 0.032)
        row, reasons = guard.observe(0.01, (0.0, 0.0, 0.0), 0.0)
        self.assertEqual(row["aligned_ready"], 0)
        guard.observe(0.05, (0.0, 0.0, 0.0), 0.0)
        row, reasons = guard.observe(0.074, (0.12, -0.06, 0.0), 0.024)
        self.assertAlmostEqual(row["aligned_error_mm"], 0.0)
        self.assertFalse(reasons)
        row, reasons = guard.observe(0.09, (0.16, -0.08, 0.0), 0.032)
        self.assertAlmostEqual(row["aligned_error_mm"], 0.0)
        self.assertFalse(reasons)

    def test_immediate_accurate_response_is_allowed(self):
        pose = lambda t: (10 * math.sin(8 * t), 0.0, 0.0, 5 * math.sin(8 * t))
        guard = AlignedFeedback(0.0)
        for i in range(1, 100):
            t = i * 0.008
            actual = pose(t)
            guard.record_command(t, actual[:3], actual[3])
            _, reasons = guard.observe(t, actual[:3], actual[3])
            self.assertFalse(reasons)

    def test_frozen_and_opposite_feedback_are_detected(self):
        trajectory = lambda t: (4 * t, 0.0, 0.0, 2 * t)
        for factor, expected in ((0.0, "停滞"), (-1.0, "反向异常")):
            with self.subTest(factor=factor):
                _, rows = self.run_history(
                    trajectory, lambda t: tuple(factor * v for v in trajectory(max(0.0, t - DELAY)))
                )
                reasons = [reason for _, errors in rows for reason in errors]
                self.assertTrue(any("XYZ " + expected in r for r in reasons))
                self.assertTrue(any("Rz " + expected in r for r in reasons))
                self.assertTrue(any("XYZ 偏差" in r for r in reasons))
                self.assertTrue(any("Rz 偏差" in r for r in reasons))

    def test_lateral_deviation_and_bad_time(self):
        trajectory = lambda t: (5 * t, 0.0, 0.0, 0.0)
        _, rows = self.run_history(trajectory, lambda t: (5 * max(0.0, t - DELAY), 0.7, 0.0, 0.4))
        self.assertTrue(any("XYZ 偏差" in r for r in rows[-1][1]))
        self.assertTrue(any("Rz 偏差" in r for r in rows[-1][1]))
        guard = AlignedFeedback(0.0)
        guard.observe(0.01, (0.0, 0.0, 0.0), 0.0)
        for stamp in (0.01, 0.009, 0.061):
            with self.assertRaises(TimeoutError):
                guard.observe(stamp, (0.0, 0.0, 0.0), 0.0)
        with self.assertRaises(ValueError):
            guard.record_command(0.0, (0.0, 0.0, 0.0), 0.0)
        with self.assertRaises(ValueError):
            guard.observe(0.02, (math.nan, 0.0, 0.0), 0.0)

    def test_history_is_bounded(self):
        trajectory = lambda t: (t, 0.0, 0.0, t)
        guard, rows = self.run_history(trajectory, lambda t: trajectory(max(0.0, t - DELAY)), 8.0)
        self.assertLessEqual(len(guard.commands), 256)
        self.assertLessEqual(len(guard.samples), 32)
        self.assertFalse([reason for _, reasons in rows for reason in reasons])

    def test_monitor_trace_and_independent_hard_protection(self):
        trace = Trace()
        with patch.object(sc, "monotonic", return_value=10.0):
            monitor = sc.Monitor(BytesIO(packet(1) + packet(2)), MotionStats(10.0), trace=trace, aligned=True)

        def read(_):
            monitor.finished.set()
            return packet(3, (0.0, 0.7, 0.0))

        with (
            patch.object(sc, "read_packet", side_effect=read),
            patch.object(sc, "monotonic", return_value=10.01),
        ):
            monitor.read()
        self.assertIn("XYZ 剩余误差", str(monitor.error))
        self.assertIn("XYZ 路径偏离", str(monitor.error))
        self.assertEqual(trace.events[-1]["aligned_ready"], 0)
        self.assertAlmostEqual(trace.events[-1]["aligned_error_mm"], 0.7)
        plain = sc.Monitor(BytesIO(packet(1) + packet(2)), MotionStats(10.0))
        self.assertIsNone(plain.alignment)

    def test_adaptive_session_records_acknowledged_commands(self):
        hold = sc.VelocityInput()
        hold.stage = "adaptive"
        trace = Trace()
        stats = MotionStats(monotonic())
        with simulator(hold, "joint"):
            hold.update(0.0, 0.0, 0.0, 5.0)
            sc.servo_velocity("sim", hold, stats, trace=trace)
        feedback = [row for row in trace.events if row["kind"] == "feedback"]
        commands = [row for row in trace.events if row["kind"] == "command"]
        self.assertTrue(all("aligned_error_deg" in row for row in feedback))
        self.assertTrue(any(row["aligned_cmd_rz"] > 0 for row in feedback))
        self.assertTrue(all(row["t_s"] >= row["issued_s"] for row in commands))
        self.assertAlmostEqual(feedback[-1]["aligned_cmd_rz"], stats.target_yaw)
