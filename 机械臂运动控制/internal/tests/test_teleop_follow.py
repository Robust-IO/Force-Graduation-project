"""No devices. Targets and acknowledged commands use the same base frame."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from internal.teleop_mapping import Mapping, FINE, COARSE
from internal.teleop_follow import Follower, CATCH_UP
from internal.teleop_live import Session
from internal.servo_control import ramp, yaw_ramp, PERIOD
from .test_teleop import sample, START

ZERO = (0., 0., 0., 0.)


class FollowTests(unittest.TestCase):
    def test_position_filter_uses_elapsed_time_and_leaves_yaw_alone(self):
        f = Follower(0., ZERO, COARSE)
        for stamp in (.009, .020, .040):
            f.update(stamp, (1., -2., 3., 4.), ZERO)
            alpha = 1 - math.exp(-stamp/.020)
            for value, expected in zip(f.target, (alpha, -2*alpha, 3*alpha, 4.)):
                self.assertAlmostEqual(value, expected)

    def test_small_backstep_needs_confirmation_or_strong_reversal(self):
        f = Follower(0., ZERO, COARSE)
        for i in range(1, 9):
            f.update(i*.01, (float(i), 0., 0., 0.), ZERO)
        f.update(.09, (7.7, 0., 0., 0.), ZERO)
        self.assertGreater(f.request(.09, ZERO)[0][0], 0.)
        f.update(.10, (8.2, 0., 0., 0.), ZERO)
        self.assertGreater(f.request(.10, ZERO)[0][0], 0.)
        f.update(.11, (7., 0., 0., 0.), ZERO)
        self.assertLessEqual(f.request(.11, ZERO)[0][0], 0.)

    def test_confirmed_retreat_stops_old_request(self):
        f = Follower(0., ZERO, COARSE)
        for i in range(1, 13):
            f.update(.01*i, (3., 0., 0., 0.), ZERO)
        f.update(.13, (2.7, 0., 0., 0.), ZERO)
        self.assertGreater(f.request(.13, ZERO)[0][0], 0.)
        f.update(.14, (2.65, 0., 0., 0.), ZERO)
        self.assertEqual(f.request(.14, ZERO)[0], ZERO[:3])
        self.assertIn("X", f.held)

    def test_filter_tail_cannot_extend_catchup(self):
        f = Follower(0., ZERO, COARSE)
        for i in range(1, 50):
            t = i*.01
            f.update(t, (5., 0., 0., 0.), ZERO)
            if t > .01 + CATCH_UP:
                self.assertEqual(f.request(t, ZERO)[0], ZERO[:3])

    def test_absolute_goal_and_recovery(self):
        mapping = Mapping(START)
        mapping.engage(sample())
        f = Follower(0., ZERO, FINE)
        command = ZERO
        velocity, rate = ZERO[:3], 0.
        for i in range(75):
            t = i*PERIOD
            fraction = min(1., t/.06)
            mapping.update(sample(-fraction/FINE.xyz_scale, .2*fraction))
            target = (*(x-x0 for x,x0 in zip(mapping.xyz,START)), mapping.yaw)
            if i:
                f.update(t, target, command)
            v, w = f.request(t, command)
            velocity = ramp(velocity, v)
            rate = yaw_ramp(rate, w)
            command = tuple(x+u*PERIOD for x,u in zip(command, (*velocity,rate)))
        self.assertEqual(mapping.origin, START[:3])
        self.assertAlmostEqual(command[0], 1., delta=.04)
        self.assertAlmostEqual(command[3], .2, delta=.04)

    def test_feedforward_is_filtered_and_expires(self):
        f = Follower(0., ZERO, FINE)
        f.update(.01, (.2, 0., 0., .05), ZERO)
        v,w = f.request(.01, ZERO)
        self.assertGreater(v[0], FINE.xyz_gain*f.target[0])
        self.assertGreater(w, FINE.yaw_gain*.05)
        self.assertLess(f.filtered[0], 20.)
        v,w = f.request(.08, ZERO)
        self.assertAlmostEqual(v[0], FINE.xyz_gain*f.target[0])
        self.assertAlmostEqual(w, FINE.yaw_gain*.05)

    def test_direction_change_brakes_before_crossing(self):
        f = Follower(0., ZERO, FINE)
        f.update(.01, (2., 0., 0., 2.), ZERO)
        v, w = f.request(.01, ZERO)
        self.assertAlmostEqual(v[0], 5.)
        self.assertEqual((v[1:],w), ((0., 0.), 1.))
        f.update(.02, (1.5, 0., 0., 1.5), ZERO)
        self.assertEqual(f.request(.02, ZERO), (ZERO[:3], 0.))
        f.update(.03, (-1., 0., 0., -1.), ZERO)
        self.assertEqual(f.request(.03, ZERO), ((-5., 0., 0.), -1.))

    def test_reverse_while_far_behind_needs_fresh_motion(self):
        f = Follower(0., ZERO, FINE)
        for i in range(1, 10):
            f.update(i*.01, (0., 0., 0., 5.), ZERO)
        f.update(.1, (0., 0., 0., 4.6), ZERO)
        self.assertLess(f.request(.1, ZERO)[1], 0.)
        self.assertEqual(f.request(.15, ZERO)[1], 0.)
        for i in range(16, 70):
            f.update(i*.01, (0., 0., 0., 4.6 if i%2 else 5.), ZERO)
            self.assertEqual(f.request(i*.01, ZERO)[1], 0.)

    def test_no_rearming_from_braking_or_stationary_samples(self):
        f = Follower(0., ZERO, COARSE)
        for i in range(1, 90):
            command = (min(i*.1, 1.), 0., 0., 0.)
            f.update(i*.01, ZERO, command)
            self.assertEqual(f.request(i*.01, command), (ZERO[:3], 0.))

    def test_independent_axis_deadlines_and_jitter(self):
        for gear in (FINE, COARSE):
            f = Follower(0., ZERO, gear)
            for i in range(1,101):
                t=i*.01
                f.update(t, (t, 0., 0., 4. + (i%2)*.09), ZERO)
                v, w = f.request(t, ZERO)
                if t > .1 + CATCH_UP:
                    self.assertEqual(w, 0.)
                    self.assertGreater(v[0], 0.)
                self.assertLessEqual(math.hypot(*v), gear.speed+1e-9)
                self.assertLessEqual(abs(w), gear.yaw_speed)
            self.assertEqual(f.request(1.01+CATCH_UP, ZERO), (ZERO[:3], 0.))

    def test_large_mismatch_requires_reengagement(self):
        from types import SimpleNamespace
        for xy, yaw in ((-2., 0.), (0., 1.)):
            s = Session(sample(), arm_only=True)
            s.monitor = SimpleNamespace(start=START, confirmed=(0, (0., 0., 0.), 0.))
            s.stats.start_angle = 0.
            s.started_at = s.latest.stamp
            mapping = Mapping(START)
            with patch('internal.teleop_live.monotonic') as clock:
                for i in range(70):
                    clock.return_value = s.started_at + (i+1)*.01
                    s.feed(replace(sample(xy*i, yaw*i),stamp=clock.return_value),mapping)
                self.assertTrue(s.released)
                self.assertTrue(s.grip_stop.is_set())
                self.assertIn("重新接合", s.pause_reason)
                self.assertEqual(s.snapshot(),(ZERO[:3],0.,True))
