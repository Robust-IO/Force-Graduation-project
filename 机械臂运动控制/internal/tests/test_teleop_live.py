"""Only loopback FR5 and fake EPG replies. No real hardware."""
from contextlib import nullcontext
from dataclasses import replace
import math
import threading
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from internal import gripper
from internal.teleop_live import Session
from internal.teleop_mapping import Mapping, COARSE, FINE, SO101_LIMITS
from internal import servo_control as sc
from keyboard_control import KEYBOARD_LIMITS
from .test_servo import simulator
from .test_teleop import CAL, sample, START, feed_samples
from teleop_control import Preview


class LiveTest(unittest.TestCase):
    def setUp(self):
        self.m = Mapping(START)
        self.session = Session(sample(), arm_only=True)
        self.session.monitor = SimpleNamespace(start=START, confirmed=(0, (0., 0., 0.), 0.))
        self.session.stats.start_angle = 0
        self.session.started_at = monotonic()

    def test_source_limits(self):
        self.assertIs(self.session.limits, SO101_LIMITS)
        self.assertIsNot(KEYBOARD_LIMITS, SO101_LIMITS)
        custom = replace(SO101_LIMITS, speed=8., yaw_speed=2., accel=25., yaw_accel=5.,
                         decel=100., yaw_decel=20.)
        hold = sc.VelocityInput(custom)
        hold.update(25, 0, 0, 5)
        self.assertEqual(hold.snapshot(), ((8., 0., 0.), 2., False))
        self.assertEqual(sc.ramp(sc.ZERO, (8., 0., 0.), custom), (.2, 0., 0.))
        self.assertEqual(sc.ramp((8., 0., 0.), sc.ZERO, custom), (7.2, 0., 0.))
        self.assertEqual(sc.yaw_ramp(0., 2., custom), .04)
        self.assertAlmostEqual(sc.yaw_ramp(2., 0., custom), 1.84)
        for limits in (KEYBOARD_LIMITS, SO101_LIMITS):
            self.assertEqual((limits.speed, limits.yaw_speed, limits.accel, limits.yaw_accel,
                              limits.decel, limits.yaw_decel), (25., 5., 50., 10., 250., 50.))
        for params in (dict(speed=26.), dict(yaw_speed=float("nan")), dict(decel=0)):
            with self.assertRaises(ValueError):
                replace(custom, **params)

    def test_calibration_warning_and_fault(self):
        with patch("teleop_control.KeyState"):
            ui = Preview(self.m, CAL, live=True)
        self.addCleanup(ui.window.destroy)
        ui.keys = None
        valid = replace(sample(), raw=(2000, 880, 2000, 2000, 0, 1700))
        ui.receive(valid, None)
        ui.refresh()
        self.assertIn("距边界 24 码", ui.rows[1][0].get_text())
        self.assertEqual(ui.rows[4][0].get_text(), "0")
        self.assertIsNone(ui.calibration_error(replace(valid, raw=(2000,848,2000,2000,0,1700))))
        bad = replace(sample(), raw=(2000,847,3065,2000,0,1700))
        ui.receive(bad, None)
        with patch("builtins.print"), patch("teleop_control.Session") as session:
            ui.begin()
            session.assert_not_called()
        self.assertIn("J2 shoulder_lift", ui.notice.get_text())
        ui.session = self.session
        ui.receive(bad, None)
        self.assertIn("超出下界 9 码", ui.fault)
        self.assertIn("J3 elbow_flex", ui.fault)
        self.assertTrue(self.session.cancel.is_set())
        issues = [e for e in self.session.trace.events if e["kind"] == "calibration"]
        self.assertEqual([(e["joint"], e["excess"]) for e in issues], [(2, 9), (3, 12)])
        self.assertEqual(issues[0]["j3"], 3065)
        ui.session = None
        self.m.gear = COARSE
        ui.press(None, SimpleNamespace(keyval=ord(" ")))
        self.assertIs(self.m.gear, FINE)

    def test_absolute_target_and_rebase(self):
        s = self.session
        s.feed(sample(), self.m)
        self.assertEqual(s.snapshot(), ((0.,0.,0.),0.,False))
        for i in range(1, 41):
            s.feed(sample(i, i), self.m)
        v, wz, _ = s.snapshot()
        self.assertLessEqual(math.hypot(*v), 5 + 1e-9)
        self.assertAlmostEqual(wz, 1.)
        self.assertAlmostEqual(self.m.xyz[0]-START[0], -12.)
        self.assertAlmostEqual(self.m.yaw, 40.)
        s.monitor.confirmed = (1, (.2, .1, 0.), .06)
        s.toggle(self.m)
        self.assertEqual(s.snapshot(), ((0.,0.,0.),0.,False))
        self.assertEqual((self.m.gear.xyz_scale, self.m.gear.yaw_scale), (1.5, 1.))
        feed_samples(s, self.m, sample(44., 42))
        self.assertAlmostEqual(self.m.xyz[0] - START[0] - .2, -6.)
        self.assertAlmostEqual(self.m.yaw - .06, 2.)
        self.assertAlmostEqual(s.snapshot()[0][0], -25.)
        self.assertEqual(s.snapshot()[1], 5.)
        s.stop()
        self.assertTrue(s.grip_stop.is_set())
        self.assertEqual(s.snapshot(), ((0.,0.,0.),0.,True))
        self.assertIsNone(s.follower)

    def test_compensating_roll_and_yaw_guard(self):
        s = self.session
        s.feed(sample(), self.m)
        feed_samples(s, self.m, replace(sample(1,2), tcp_yaw=0.))
        v,wz,_ = s.snapshot()
        self.assertLess(v[0],0)
        self.assertEqual(wz,0)
        feed_samples(s, self.m, replace(sample(1,2), tcp_yaw=-1.))
        self.assertLess(s.snapshot()[1],0)
        with self.assertRaisesRegex(ValueError, "跳变"):
            feed_samples(s, self.m, replace(sample(1,2), tcp_yaw=90.))
        with self.assertRaisesRegex(ValueError, "偏航"):
            feed_samples(s, self.m, replace(sample(1,2), tcp_yaw=None, tilt=100.))

    def test_time_jump_and_no_auto_resume(self):
        s = self.session
        s.feed(sample(), self.m)
        with self.assertRaises(ValueError):
            s.feed(sample(200), self.m)
        s.latest = replace(s.latest,stamp=monotonic()-1)
        with self.assertRaises(TimeoutError):
            s.snapshot()
        s.stop(abort=True)
        s.feed(sample(), self.m)
        with self.assertRaises(InterruptedError):
            s.snapshot()

    def test_arm_only(self):
        s = Session(sample(), arm_only=True)
        with patch.object(gripper, "connect", side_effect=AssertionError("unexpected EPG access")), \
                simulator(s, "teleop") as calls:
            with self.assertRaises(TimeoutError):
                s.run()
        self.assertEqual(calls[-1][0], "ServoMoveEnd")
        commands = [args[0] for method,args,_ in calls if method == "ServoJ"]
        self.assertTrue(all(q == commands[0] for q in commands))
        self.assertEqual(s.stats.target_xyz, sc.ZERO)

    def test_force_interlock(self):
        for failure in ("no_ft","force_trip"):
            s = Session(sample(), arm_only=True)
            with simulator(s, failure) as calls:
                with self.assertRaisesRegex(RuntimeError, "力"):
                    s.run()
            if failure == "no_ft":
                self.assertFalse(any(c[0] == "ServoMoveStart" for c in calls))
            else:
                self.assertEqual(calls[-1][0], "ServoMoveEnd")

    def test_no_pickup_jump(self):
        s = self.session
        s.arm_only = False
        s.report(gripper.State(0xf9,0,0))
        for _ in range(3):
            s.feed(sample(opening=.98), self.m)
        self.assertTrue(self.m.grip_linked)
        self.assertIsNone(s.grip_goal)
        s.feed(sample(opening=.94), self.m)
        self.assertAlmostEqual(s.grip_goal,37.6)

    def test_epg_fault_stops_servoj(self):
        s = Session(sample(), arm_only=False)
        healthy = gripper.State(0xf9,0,0)
        fault = gripper.State(0,0,8)
        with patch.object(gripper, "connect", return_value=nullcontext(object())), \
                patch.object(gripper, "read",side_effect=[healthy, healthy, fault]), \
                patch.object(gripper, "write") as write, simulator(s, "teleop") as calls:
            with self.assertRaisesRegex(RuntimeError, "夹爪"):
                s.run()
        write.assert_not_called()
        self.assertTrue(s.cancel.is_set())
        self.assertEqual(calls[-1][0], "ServoMoveEnd")

    def test_early_release_and_deadman(self):
        s = Session(sample(), arm_only=False)
        s.stop()
        with patch.object(gripper, "connect") as connect, patch("internal.teleop_live.servo_velocity") as servo:
            s.run()
            connect.assert_not_called()
            servo.assert_not_called()

        with patch("teleop_control.KeyState"), patch("teleop_control.threading.Thread") as thread:
            thread.return_value.is_alive.return_value = False
            ui = Preview(self.m, CAL, live=True)
            self.addCleanup(ui.window.destroy)
            ui.keys = None
            ui.receive(sample(),None)
            f = SimpleNamespace(keyval=ord("f"),state=0,hardware_keycode=41)
            space = SimpleNamespace(keyval=ord(" "))
            with patch.object(ui.window, "is_active", return_value=True):
                thread.assert_not_called()
                ui.press(None,f)
                ui.press(None,f)
                self.assertEqual(thread.call_count, 1)
                ui.receive(None, "USB断连")
                self.assertTrue(ui.session.cancel.is_set() and ui.session.grip_stop.is_set())
                ui.done("stopped", None)
                ui.release(None,f)
                ui.receive(sample(),None)
                ui.press(None,f)
                self.assertEqual(thread.call_count,1)
                ui.release(None,f)
                ui.press(None,space)
                ui.release(None,space)
                ui.press(None,f)
                self.assertEqual(thread.call_count,2)
                ui.release(None,f)
                self.assertTrue(ui.session.released)
                self.assertTrue(ui.session.grip_stop.is_set())

    def test_both_channels(self):
        s = Session(sample(), arm_only=False)
        position = 0
        writes = []
        def read(port):
            return gripper.State(0xf9,position,0)
        def write(port,*words):
            nonlocal position
            writes.append((words, s.stats.count))
            if words[0] == 9:
                position = words[1] >> 8
        done = threading.Event()
        def leader():
            i = 0
            try:
                while not done.wait(.01):
                    if s.started_at:
                        i += 1
                    step = min(i, 25)
                    # Opposite J5 and TCP changes prove ServoJ uses the selected source.
                    current = replace(sample(step*.4, -step*.4, 1-step*.02),
                                      xyz=(step*.4,step*.2,step*.1), tcp_yaw=step*.4)
                    s.feed(current, self.m)
                    if i == 40:
                        return
            finally:
                s.stop()
        with patch.object(gripper, "connect",return_value=nullcontext(object())), \
                patch.object(gripper,"read",side_effect=read), patch.object(gripper,"write",side_effect=write), \
                simulator(s, "teleop") as calls:
            producer = threading.Thread(target=leader)
            producer.start()
            try:
                s.run()
            finally:
                done.set()
                producer.join()
        self.assertEqual([m for m,_,_ in calls if m in ("ServoMoveStart","ServoMoveEnd")],
                         ["ServoMoveStart","ServoMoveEnd"])
        x, y, z = s.stats.actual_xyz
        self.assertLess(x, 0)
        self.assertLess(y, 0)
        self.assertGreater(z, 0)
        self.assertGreater(s.stats.actual_yaw,0)
        self.assertTrue(any(w[0] == 9 and 0 < n < s.stats.count for w,n in writes))
        self.assertFalse(s.grip_thread.is_alive())
        self.assertTrue(s.grip_stop.is_set())
        self.assertTrue(s.stats.stopped)


if __name__ == "__main__":
    unittest.main()
