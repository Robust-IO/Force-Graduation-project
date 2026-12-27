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
from internal.teleop_mapping import Mapping
from .test_servo import simulator
from .test_teleop import CAL, sample, START
from teleop_control import Preview


class LiveTest(unittest.TestCase):
    def setUp(self):
        self.m = Mapping(START)
        self.session = Session(sample(), arm_only=True)
        self.session.monitor = SimpleNamespace(start=START)
        self.session.stats.start_angle = 0
        self.session.started_at = monotonic()

    def test_bounded_and_rebase(self):
        s = self.session
        s.feed(sample(), self.m)
        self.assertEqual(s.snapshot(), ((0.,0.,0.),0.,False))
        for i in range(1, 41):
            s.feed(sample(i, i), self.m)
        v, wz, _ = s.snapshot()
        self.assertLessEqual(math.hypot(*v), 5)
        self.assertAlmostEqual(wz, 1.)
        self.assertAlmostEqual(self.m.xyz[0]-START[0], .5)
        self.assertAlmostEqual(self.m.yaw, .1)
        s.stats.target_xyz = (.2, .1, 0.)
        s.stats.target_yaw = .06
        s.toggle(self.m)
        self.assertEqual(s.snapshot(), ((0.,0.,0.),0.,False))
        self.assertEqual(self.m.scale, 1.)
        s.feed(sample(44., 42), self.m)
        self.assertAlmostEqual(s.snapshot()[0][0], 25.)
        self.assertEqual(s.snapshot()[1], 5.)
        s.stop()
        self.assertTrue(s.grip_stop.is_set())
        self.assertEqual(s.snapshot(), ((0.,0.,0.),0.,True))
        self.assertIsNone(s.goal)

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
        self.assertTrue(all(not any(args[0]) for method,args,_ in calls if method == "ServoJ"))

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
        self.assertIsNone(s.goal[3])
        s.feed(sample(opening=.94), self.m)
        self.assertAlmostEqual(s.goal[3],37.6)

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
                    current = replace(sample(step*.4, step*.4, 1-step*.02), xyz=(step*.4,step*.2,step*.1))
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
        self.assertTrue(all(x>0 for x in s.stats.actual_xyz))
        self.assertGreater(s.stats.actual_yaw,0)
        self.assertTrue(any(w[0] == 9 and 0 < n < s.stats.count for w,n in writes))
        self.assertFalse(s.grip_thread.is_alive())
        self.assertTrue(s.grip_stop.is_set())
        self.assertTrue(s.stats.stopped)


if __name__ == "__main__":
    unittest.main()
