"""Offline regression checks for operator requests versus executable rates."""

from contextlib import redirect_stdout
from io import StringIO
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from types import SimpleNamespace
import unittest

from internal.servo_control import PERIOD, ZERO, braking_speed, ramp, yaw_ramp
from internal.teleop_follow import CATCH_MM, CATCH_DEG, Follower
from internal.teleop_limits import TRIAL_WORKSPACE, WORKSPACE_BRAKE, limit_step
from internal.teleop_live import Session
from internal.teleop_mapping import Mapping, TRACKING_LIMITS
from internal.teleop_trace import replay
from .test_teleop import START, feed_samples, sample


class TrackingTest(unittest.TestCase):
    def test_limits_and_release(self):
        m = Mapping(START, stage="tracking")
        for gear, speed in ((m.fine, 70.0), (m.coarse, 150.0)):
            motion = gear.limits
            self.assertIs(motion, TRACKING_LIMITS)
            self.assertEqual((gear.speed, gear.yaw_speed), (speed, 45.0))
            pose = (*ZERO, 0.0)
            f = Follower(0.0, pose, gear)
            v, w = ZERO, 0.0
            for i in range(1, 201):
                t = i * PERIOD
                u = min(i, 100) * PERIOD
                f.update(t, (45 * u, 0.0, 0.0, 20 * u), pose)
                desired, yaw = f.request(t, pose)
                v, w = ramp(v, desired, motion), yaw_ramp(w, yaw, motion)
                if i == 100:
                    distance = angle = 0.0
                    self.assertAlmostEqual(
                        math.hypot(*v), braking_speed(CATCH_MM, motion.decel)
                    )
                    self.assertAlmostEqual(
                        w, braking_speed(CATCH_DEG, motion.yaw_decel)
                    )
                pose = tuple(x + u * PERIOD for x, u in zip(pose, (*v, w)))
                if i >= 100:
                    distance += math.hypot(*v) * PERIOD
                    angle += abs(w) * PERIOD
            self.assertLessEqual(distance, CATCH_MM + 1e-6)
            self.assertLessEqual(angle, CATCH_DEG + 1e-6)
            self.assertEqual((v, w), (ZERO, 0.0))

    def test_workspace_and_trace(self):
        s = Session(sample(), True, stage="tracking")
        self.assertEqual(s.workspace, TRIAL_WORKSPACE)
        self.assertEqual(
            limit_step(
                (-410.0, -144.0, 300.0),
                142.0,
                (0.0, 0.0, -0.01, 0.0),
                s.workspace,
                (*ZERO, 0.0),
                TRACKING_LIMITS,
            )[1],
            WORKSPACE_BRAKE,
        )
        s.monitor = SimpleNamespace(start=START, confirmed=(0, ZERO, 0.0))
        s.stats.start_angle = 0.0
        s.started_at = monotonic()
        m = Mapping(START, stage=s.stage)
        s.feed(sample(), m)
        feed_samples(s, m, *(sample(4 * i, 2 * i) for i in range(1, 11)))
        v, w, _ = s.snapshot()
        self.assertAlmostEqual(math.hypot(*v), TRACKING_LIMITS.speed)
        self.assertAlmostEqual(w, TRACKING_LIMITS.yaw_speed)
        self.assertEqual(s.follower.requested, (70.0, 45.0))
        s.toggle(m)
        self.assertEqual(s.snapshot(), (ZERO, 0.0, False))
        self.assertEqual(m.gear.speed, 150.0)
        s.stop()
        with TemporaryDirectory() as folder, redirect_stdout(StringIO()) as output:
            replay(s.trace.save("测试", Path(folder)))
        self.assertIn("制动预算限速", output.getvalue())
