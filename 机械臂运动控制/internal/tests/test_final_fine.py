"""Offline coverage for opt-in fine tracking. Only synthetic or loopback input."""
import math
import threading
import unittest
from io import BytesIO
from itertools import product
from time import monotonic
from types import SimpleNamespace

from internal import servo_control as sc
from internal.fr5_prediction import joints
from internal.motion_stats import MotionStats
from internal.teleop_limits import DEFAULT_WORKSPACE, EDGE_MM, WORKSPACE_BRAKE, limit_step
from internal.teleop_mapping import FINAL_LIMITS, SO101_LIMITS, Mapping
from internal.teleop_live import Session
from internal.teleop_follow import Follower, CATCH_MM, CATCH_DEG
from .test_control import packet
from .test_servo import simulator
from .test_teleop import START, sample


class FinalFineTests(unittest.TestCase):
    def test_workspace_corners_and_braking(self):
        box = DEFAULT_WORKSPACE
        self.assertEqual(box.low, (-510., -264., 295.))
        self.assertEqual(box.high, (-310., -24., 480.))
        for xyz in product(*zip(box.low, box.high)):
            for rz in (52., 232.):
                self.assertTrue(all(math.isfinite(v) for v in joints(xyz, rz)))
        previous = (0., 0., -35*sc.PERIOD, 8*sc.PERIOD)
        z = box.low[2]+EDGE_MM+2.2
        proposed = previous
        for tick in range(25):
            step, reason = limit_step((-410.,-144.,z), 142., proposed, box, previous, FINAL_LIMITS)
            if tick == 0:
                self.assertEqual(reason, WORKSPACE_BRAKE)
            self.assertLessEqual(abs(step[2]-previous[2]), FINAL_LIMITS.decel*sc.PERIOD**2+1e-10)
            self.assertGreaterEqual(z+step[2], box.low[2]+EDGE_MM-1e-8)
            v = sc.ramp(tuple(d/sc.PERIOD for d in step[:3]), sc.ZERO, FINAL_LIMITS)
            w = sc.yaw_ramp(step[3]/sc.PERIOD,0.,FINAL_LIMITS)
            z += step[2]
            previous = step
            proposed = tuple(u*sc.PERIOD for u in (*v,w))
        self.assertFalse(any(previous))

    def test_yaw_boundary_and_catch_up(self):
        for sign in (-1, 1):
            angle, rate = sign*88., 0.
            for _ in range(150):
                new = sc.experimental_yaw_rate(rate, sign*8., angle, FINAL_LIMITS)
                self.assertLessEqual(abs(new-rate), FINAL_LIMITS.yaw_decel*sc.PERIOD+1e-10)
                angle += new*sc.PERIOD
                self.assertLessEqual(abs(angle),90.)
                rate = new
            self.assertAlmostEqual(angle,sign*90.)
        gear = Mapping(START,stage="final").fine
        pose = (0.,)*4
        f = Follower(0.,pose,gear)
        v, w = sc.ZERO, 0.
        distance = rotation = 0.
        for i in range(1,201):
            t = i*sc.PERIOD
            u = min(100,i)*sc.PERIOD
            f.update(t, (36*u,12*u,0.,10*u), pose)
            target, yaw = f.request(t, pose)
            v = sc.ramp(v,target,gear.limits)
            w = sc.yaw_ramp(w,yaw,gear.limits)
            if i == 100:
                self.assertAlmostEqual(math.hypot(*v),35.)
                self.assertAlmostEqual(w,8.)
            pose = tuple(p+speed*sc.PERIOD for p,speed in zip(pose,(*v,w)))
            if i >= 100:
                distance += math.hypot(*v)*sc.PERIOD
                rotation += abs(w)*sc.PERIOD
        self.assertLessEqual(distance,CATCH_MM+1e-6)
        self.assertLessEqual(rotation,CATCH_DEG+1e-6)

    def test_feedback_credit_is_still_capped(self):
        m = sc.Monitor(BytesIO(packet(1)+packet(2)),MotionStats(monotonic()))
        m.sample = sc.ZERO, (2.5,0.,0.), (4.2,0.,0.)
        self.assertEqual(m.limit((35.,0.,0.), FINAL_LIMITS), (35.,0.,0.))
        self.assertLess(abs(m.limit((-35.,0.,0.), FINAL_LIMITS)[0]), 30.)
        m.stats.target_xyz = (3.1,0.,0.)
        with self.assertRaisesRegex(RuntimeError, "指令领先"):
            m.limit((35.,0.,0.), FINAL_LIMITS)

    def test_switch_to_coarse_during_fast_motion(self):
        s = Session(sample(), True, stage="final")
        s.monitor = SimpleNamespace(start=START,confirmed=(0,sc.ZERO,0.))
        s.stats.start_angle = 0.
        s.started_at = monotonic()
        mapping = Mapping(START,stage="final")
        s.feed(sample(),mapping)
        s.snapshot()
        self.assertIs(s.limits,FINAL_LIMITS)
        s.previous_step = (35*sc.PERIOD,0.,0.,8*sc.PERIOD)
        s.toggle(mapping)
        self.assertEqual(s.snapshot(),(sc.ZERO,0.,False))
        self.assertIs(s.limits,FINAL_LIMITS)
        s.previous_step = (0.,)*4
        s.snapshot()
        self.assertIs(s.limits,SO101_LIMITS)

    def test_loopback_final_exceeds_step3_without_changing_keyboard(self):
        s = Session(sample(), True, stage="final")
        m = Mapping(START,stage="final")
        done = threading.Event()
        def leader():
            count = 0
            while not done.wait(.01):
                count += int(s.started_at is not None)
                s.feed(sample(1.3*count, .1*count), m)
                if count == 110:
                    s.stop()
                    return
        with simulator(s,"teleop") as calls:
            th = threading.Thread(target=leader)
            th.start()
            try:
                s.run()
            finally:
                done.set()
                th.join()
        commands = [e for e in s.trace.events if e["kind"] == "command"]
        for key,low,high in (("cmd",25.,35.), ("cmd_rz",5.,8.)):
            peak = max(math.dist(r[key],p[key]) if key=="cmd" else abs(r[key]-p[key])
                       for r,p in zip(commands,commands[1:])) / sc.PERIOD
            self.assertGreater(peak,low)
            self.assertLessEqual(peak,high+1e-8)
        self.assertEqual(calls[-1][0], "ServoMoveEnd")
        self.assertEqual((sc.SERVO_LIMITS.speed,sc.SERVO_LIMITS.yaw_speed),(25.,5.))
