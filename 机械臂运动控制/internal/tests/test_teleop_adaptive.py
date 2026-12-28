"""Synthetic four-axis inputs, plus the loopback ServoJ simulator."""

import math
import threading
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from internal.servo_control import PERIOD as DT
from internal.teleop_adaptive import Adaptive
from internal.teleop_limits import TRIAL_WORKSPACE as BOX, EDGE_MM
from internal.teleop_live import Session
from internal.teleop_mapping import Mapping
from internal.teleop_trace import replay
from .test_servo import simulator
from .test_teleop import START, sample

ORIGIN = (*START[:3], 0.0)
ZERO = (0.0,) * 4


def advance(p, step):
    return tuple(x + d for x, d in zip(p, step, strict=True))


class AdaptiveTests(unittest.TestCase):
    def setUp(self):
        self.mapping = Mapping(START, stage="adaptive")
        self.f = Adaptive(0.0, ORIGIN, self.mapping.coarse)

    def test_stationary_release_and_invalid_input(self):
        self.assertEqual(self.f.step(0.0, ORIGIN, 142.0, BOX), ZERO)
        for stamp, target in [(0.0, ORIGIN), (0.01, (math.nan, *ORIGIN[1:]))]:
            with self.assertRaises(ValueError):
                self.f.update(stamp, target, ORIGIN)
        with self.assertRaises(TimeoutError):
            self.f.step(0.11, ORIGIN, 142.0, BOX)

    def test_bounded_reference_reverse_and_pause(self):
        f = self.f
        for i in range(1, 31):
            f.update(i * 0.01, advance(ORIGIN, (i, 0.0, 0.0, i)), ORIGIN)
        self.assertLessEqual(f.reference[0] - ORIGIN[0], 6.0)
        self.assertLess(f.reference[3], 2.0)
        self.assertFalse(f.pause)
        f.update(0.31, advance(ORIGIN, (29.0, 0.0, 0.0, 29.0)), ORIGIN)
        self.assertLess(f.reference[0], ORIGIN[0])
        self.assertLess(f.reference[3], 0.0)
        for i in range(32, 120):
            f.update(i * 0.01, advance(ORIGIN, (i, 0.0, 0.0, i * 0.7)), ORIGIN)
        self.assertTrue(f.pause)
        self.assertEqual(f.step(1.2, ORIGIN, 142.0, BOX), ZERO)

    def test_small_reversal_and_expired_motion(self):
        f = self.f
        f.update(0.01, advance(ORIGIN, (3.0, 0.0, 0.0, 0.6)), ORIGIN)
        for i in range(2, 36):
            f.update(i * 0.01, f.raw, ORIGIN)
        f.update(0.36, advance(ORIGIN, (3.1, 0.0, 0.0, 0.7)), ORIGIN)
        self.assertAlmostEqual(f.reference[0] - ORIGIN[0], 0.1)
        self.assertAlmostEqual(f.reference[3], 0.1)
        f.rebase(0.4, ORIGIN, self.mapping.fine)
        goal = advance(ORIGIN, (0.1, 0.0, 0.0, 0.1))
        f.update(0.41, goal, ORIGIN)
        f.update(0.42, ORIGIN, goal)
        self.assertLess(f.step(0.42, goal, 142.0, BOX)[0], 0.0)

    def test_turn_noise_and_gear_change_preserve_inertia(self):
        f = self.f
        p = ORIGIN
        for k in range(1, 41):
            f.update(k * DT, advance(ORIGIN, (k * 0.4, 0.0, 0.0, k * 0.1)), p)
            p = advance(p, f.step(k * DT, p, 142.0, BOX))
        f.update(0.33, advance(f.raw, (-0.4, 0.0, 0.0, 0.0)), p)
        self.assertGreater(f.reference[0], p[0])
        previous = f.velocity
        f.rebase(0.34, p, self.mapping.fine)
        self.assertEqual(f.drift, (0.0, 0.0))
        step = f.step(0.34, p, 142.0, BOX)
        self.assertGreater(step[0], 0.0)
        self.assertLessEqual(previous[0] - step[0] / DT, f.limits.decel * DT + 1e-9)

    def test_projected_joint_limit_and_independent_fallback(self):
        from internal.fr5_prediction import joints
        from unittest.mock import patch

        f = self.f
        f.update(0.01, advance(ORIGIN, (0.0, 0.0, 0.0, 1.0)), ORIGIN)
        limits = [-175.0, 175.0] * 6
        limits[10] = joints(ORIGIN[:3], 142.0)[5] - 3.9
        self.assertEqual(f.step(0.01, ORIGIN, 142.0, BOX, soft_limits=limits), ZERO)
        self.assertIn("J6", f.pause)
        f = Adaptive(0.0, ORIGIN, self.mapping.coarse)
        f.update(0.01, advance(ORIGIN, (0.0, 0.0, 0.0, 1.0)), ORIGIN)
        f.step(0.01, ORIGIN, 142.0 - 360.0, BOX, soft_limits=limits, confirmed_q=joints(ORIGIN[:3], 142.0))
        self.assertIn("J6", f.pause)
        f = Adaptive(0.0, ORIGIN, self.mapping.coarse)
        q = joints(ORIGIN[:3], 142.0)
        with patch("internal.teleop_adaptive.joints", side_effect=[q, (q[0] + 0.02, *q[1:])]):
            with self.assertRaisesRegex(ValueError, "加速度"):
                f.step(0.0, ORIGIN, 142.0, BOX)

    def test_design_joint_coordination(self):
        f = Adaptive(0.0, ORIGIN, self.mapping.coarse, design=True)
        p = ORIGIN
        limited = False
        for i in range(1, 65):
            t = i * DT
            f.update(t, advance(ORIGIN, (0.0, -70 * t, 0.0, -30 * t)), p)
            step = f.step(t, p, 142.0, BOX)
            p = advance(p, step)
            limited |= f.reason == "关节限速"
            self.assertLessEqual(max(map(abs, f.q_rate)), 18.0 + 1e-8)
        self.assertTrue(limited)
        self.assertLess(f.velocity[3], 0.0)
        self.assertLess(f.velocity[1], 0.0)

    def test_online_limits_and_stop(self):
        for release in (False, True):
            f = Adaptive(0.0, ORIGIN, self.mapping.fine)
            p, prev, acc = ORIGIN, ZERO, ZERO
            limits = f.gear.limits
            distance = angle = 0.0
            for i in range(1, 201):
                t = i * DT
                u = min(i, 110) * DT
                if not release or i <= 110:
                    f.update(t, advance(ORIGIN, (30 * u, 14 * u, -8 * u, 8 * u)), p)
                step = f.step(t, p, 142.0, BOX, released=release and i > 110)
                vel = tuple(x / DT for x in step)
                a = tuple((x - y) / DT for x, y in zip(vel, prev))
                self.assertLessEqual(math.hypot(*vel[:3]), limits.speed + 1e-7)
                self.assertLessEqual(abs(vel[3]), limits.yaw_speed + 1e-7)
                self.assertLessEqual(math.hypot(*a[:3]), limits.decel + 1e-7)
                self.assertLessEqual(abs(a[3]), limits.yaw_decel + 1e-7)
                self.assertLessEqual(math.dist(a[:3], acc[:3]) / DT, f.jerk + 1e-6)
                self.assertLessEqual(abs(a[3] - acc[3]) / DT, f.yaw_jerk + 1e-6)
                p, prev, acc = advance(p, step), vel, a
                if i == 110:
                    self.assertGreater(vel[0], 20.0)
                    self.assertGreater(vel[3], 5.0)
                if i > 110:
                    distance += math.hypot(*step[:3])
                    angle += abs(step[3])
            self.assertEqual(step, ZERO)
            self.assertLessEqual(distance, 2.5 + 1e-6)
            self.assertLessEqual(angle, 0.5 + 1e-6)

    def test_edge_stops_and_latches(self):
        p = (-410.0, -144.0, BOX.low[2] + EDGE_MM + 5.0, 89.8)
        f = Adaptive(0.0, p, self.mapping.coarse)
        for i in range(1, 110):
            target = (-410.0, -144.0, BOX.low[2] + EDGE_MM + 5.0 - 0.25 * i, 90.0)
            f.update(i * DT, target, p)
            p = advance(p, f.step(i * DT, p, 142.0, BOX))
            self.assertGreaterEqual(p[2], BOX.low[2] + EDGE_MM - 1e-8)
            self.assertLessEqual(p[3], 90.0)
        self.assertIn("工作空间", f.pause)

    def test_servoj_loopback_and_release(self):
        s = Session(sample(), True, stage="adaptive")
        done = threading.Event()

        def publish():
            n = 0
            while not done.wait(0.01):
                n += int(s.started_at is not None)
                s.feed(sample(0.1 * n, 0.01 * n), self.mapping)
                if n == 28:
                    s.stop()
                    return

        with simulator(s, "teleop") as calls:
            thread = threading.Thread(target=publish)
            thread.start()
            try:
                s.run()
            finally:
                done.set()
                thread.join()
        self.assertEqual(calls[-1][0], "ServoMoveEnd")
        self.assertLess(s.stats.target_xyz[0], -0.1)
        self.assertGreater(s.stats.target_yaw, 0.02)
        self.assertTrue(any("reference" in e for e in s.trace.events))
        with TemporaryDirectory() as folder, redirect_stdout(StringIO()) as out:
            replay(s.trace.save("loopback", Path(folder), failed=False))
        self.assertIn("有效目标与指令最大差", out.getvalue())
        self.assertIn("时间对齐误差峰值", out.getvalue())
