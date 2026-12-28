"""Synthetic feedback, temporary fault logs and offline replay only."""
import csv
from io import BytesIO
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from internal.motion_stats import MotionStats
from internal.servo_joint import JointPath
from internal.servo_control import Monitor, VelocityInput, ZERO
from internal.teleop_live import Session
from internal.teleop_mapping import Mapping
from internal.teleop_trace import Trace, replay
from teleop_control import Preview
from .test_control import packet
from .test_servo import simulator
from .test_teleop import sample, START, feed_samples


class TraceTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)

    def monitor(self, actual, target, angles=(0., 0., 0.)):
        trace = Trace()
        stream = BytesIO(packet(1) + packet(2) + packet(3, actual, orientation=angles))
        m = Monitor(stream, MotionStats(monotonic()), trace=trace)
        m.confirmed = 1, target, 0.
        trace.add("command", m.last, issued_s=m.last-.002, seq=1, cmd=target, cmd_rz=0.)
        m.read()
        return m

    def test_logged_xyz_and_pose_faults(self):
        for actual, target in [((.461, 5.746, .255), (.399, 5.442, .428)),
                               ((-.445, 2.651, -.735), (-.795, 2.578, -.401))]:
            with self.subTest(actual=actual):
                m = self.monitor(actual, target)
                self.assertIn("XYZ 路径偏离", str(m.error))
                self.assertNotIn("XYZ 剩余误差", str(m.error))
                row = m.trace.events[-1]
                self.assertAlmostEqual(row["error_mm"], math.dist(actual, target))
                self.assertGreater(row["path_mm"], .2)
                with patch("builtins.print"):
                    values = replay(m.trace.save(str(m.error), self.folder))
                self.assertEqual(values, [(row["path_mm"], row["path_mm"])])
                m = self.monitor(actual, actual, (.31, -.32, 0.))
                self.assertIn("Rx 偏移", str(m.error))
                self.assertIn("Ry 偏移", str(m.error))
                self.assertNotIn("路径偏离 (>", str(m.error))
        m = self.monitor((.7, 0., 0.), ZERO, (0., 0., .4))
        self.assertIn("XYZ 剩余误差", str(m.error))
        self.assertIn("Rz 跟踪越界", str(m.error))

    def test_path_limit_by_input_and_replay(self):
        def check(source, deviation):
            trace = Trace()
            m = Monitor(BytesIO(packet(1) + packet(2)), MotionStats(monotonic()), trace=trace,
                        path_limit_mm=source.path_limit_mm)
            def one_frame(_):
                m.finished.set()
                return packet(3, (0., deviation, 0.))
            with patch("internal.servo_control.read_packet", side_effect=one_frame):
                m.read()
            return m

        self.assertIn("XYZ 路径偏离", str(check(VelocityInput(), .2027).error))
        s = Session(sample(), arm_only=True)
        for distance in (.2027, .2013, .2007, .59):
            m = check(s, distance)
            self.assertIsNone(m.error)
        self.assertIn("XYZ 剩余误差", str(check(s, .61).error))
        self.assertNotIn("XYZ 路径偏离", str(check(s, 1.).error))
        self.assertIn("XYZ 路径偏离", str(check(s, 1.001).error))
        path = m.trace.save("模拟结束", self.folder)
        with patch("builtins.print") as output:
            replay(path)
        self.assertIn("超限 0 帧", output.call_args.args[0])
        with self.assertRaises(ValueError):
            Monitor(None, None, path_limit_mm=math.nan)

    def test_missing_corner_and_inflight_ack(self):
        trace = Trace()
        trace.add("leader", 6., scale=.2)
        for seq, xyz in enumerate(((.1, .1, 0.), (.2, 0., 0.)), 1):
            trace.add("command", 9.96 + seq*.008, issued_s=9.958 + seq*.008, seq=seq, cmd=xyz)
        trace.add("feedback", 9.98, seq=2, actual=(.1, .1, 0.), path_mm=.1)
        trace.add("feedback", 9.99, seq=2, actual=(.2, .1, 0.), path_mm=.1)
        with patch("internal.teleop_trace.monotonic", return_value=10.):
            trace.fault("模拟故障")
        trace.add("command", 10.001, issued_s=9.989, seq=3, cmd=(.2, .1, 0.))
        path = trace.save("后续异常", self.folder)
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[-2]["reason"], "模拟故障")
        self.assertEqual(rows[-1]["seq"], "3")
        self.assertNotIn("leader", [r["kind"] for r in rows])
        with patch("builtins.print"):
            result = replay(path)
        self.assertEqual(result[0], (.1, 0.))
        self.assertAlmostEqual(result[1][1], .1/math.sqrt(2))

    def test_timing_includes_unsent_timeout(self):
        trace = Trace()
        clock = [0.]
        def query(conn, method, *args, **kwargs):
            if method == "GetJointSoftLimitDeg":
                return (-175., 175.) * 6
            if method == "GetInverseKinRef":
                clock[0] += .005
                return (0.,) * 6
            self.assertEqual(method, "GetForwardKin")
            clock[0] += .004
            return START
        with patch("internal.servo_joint.request", return_value=[0, "FR5-V1-002(V6.0)", "v3.9.3"]), \
                patch("internal.servo_joint.query", side_effect=query), \
                patch("internal.servo_joint.monotonic", side_effect=lambda: clock[0]), \
                patch("internal.servo_joint.call") as send:
            path = JointPath(None, START, (0.,)*6, trace=trace)
            with self.assertRaisesRegex(TimeoutError, "IK 5.000 ms，FK 4.000 ms，含检查 9.000 ms"):
                path.send(START, .008, lambda: None)
            send.assert_not_called()
        row = trace.events[-1]
        self.assertEqual((row["status"], row["seq"]), ("timeout", 1))
        self.assertNotIn("servo_ms", row)
        self.assertAlmostEqual(row["check_ms"], 9.)

    def test_full_trace_early_release(self):
        s = Session(sample(), arm_only=True, full_trace=True)
        s.stop()
        with patch("internal.teleop_trace.DIRECTORY", self.folder), patch("builtins.print"), \
                patch("teleop_control.GLib.idle_add"):
            Preview.run(SimpleNamespace(done=object()), s)
        path, = self.folder.glob("*.csv")
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual([r["kind"] for r in rows], ["session_end"])
        self.assertFalse(s.trace._writer.is_alive())

    def test_lag_and_velocity(self):
        s = Session(sample(), arm_only=True)
        s.monitor = SimpleNamespace(start=START, confirmed=(0, (0., 0., 0.), 0.))
        s.stats.start_angle = 0.
        s.started_at = monotonic()
        mapping = Mapping(START)
        s.feed(sample(), mapping)
        feed_samples(s, mapping, sample(4., 2.))
        s.snapshot()
        self.assertAlmostEqual(s.trace.peak_mm, 1.2)
        self.assertAlmostEqual(s.trace.peak_deg, 2.)
        self.assertEqual((s.trace.cycles, s.trace.saturated, s.trace.yaw_saturated), (1, 1, 1))
        leader = s.trace.events[-2]
        self.assertEqual(leader["requested"], mapping.xyz)
        self.assertAlmostEqual(leader["lag_deg"], 2.)
        self.assertIn("filtered_rz", s.trace.events[-1])
        self.assertNotIn("lost_deg", leader)
        self.assertEqual((leader["scale"], leader["yaw_scale"], leader["master_yaw"]), (.3, 1., 2.))

    def test_fault_export_after_servo_end(self):
        s = Session(sample(), arm_only=True)
        ui = SimpleNamespace(done=object())
        with simulator(s, "force_trip") as calls, patch("internal.teleop_trace.DIRECTORY", self.folder), \
                patch("teleop_control.GLib.idle_add") as done, patch("builtins.print"):
            original = s.trace.save

            def save(message, *, failed):
                self.assertEqual(calls[-1][0], "ServoMoveEnd")
                return original(message, failed=failed)

            with patch.object(s.trace, "save", side_effect=save):
                Preview.run(ui, s)
        self.assertIn("力或力矩", done.call_args.args[-1])
        path, = self.folder.glob("*.csv")
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertIn("origin", [r["kind"] for r in rows])
        self.assertEqual({float(r["path_limit_mm"]) for r in rows if r["kind"] == "feedback"}, {1.})
        timings = [r for r in rows if r["kind"] == "kinematics" and r["status"] == "ok"]
        self.assertEqual(len(timings), s.stats.count)
        self.assertGreater(len(timings), 0)
        for row in timings:
            self.assertGreater(float(row["servo_ms"]), 0)
            self.assertGreaterEqual(float(row["check_ms"]), float(row["ik_ms"])+float(row["fk_ms"]))
        self.assertIn("FK P50/95/99", s.stats.summary())
        self.assertEqual(sum(r["kind"] == "command" for r in rows), s.stats.count)
        self.assertTrue(any(r["kind"] == "feedback" and r["wrench_delta_fx"] == "0.0" for r in rows))
        self.assertTrue(any(r["kind"] == "force_trip" and r["wrench_delta_fx"] == "19.0" for r in rows))

    def test_no_save_on_release_and_disk_error_keeps_fault(self):
        s = Session(sample(), arm_only=True)
        ui = SimpleNamespace(done=object())
        with patch("teleop_control.GLib.idle_add") as done, patch("builtins.print") as log, \
                patch.object(s.trace, "save", side_effect=OSError("磁盘写入失败")) as save:
            s.stop()
            Preview.run(ui, s)
            save.assert_not_called()
            with patch.object(s, "run", side_effect=RuntimeError("原始异常")):
                Preview.run(ui, s)
            self.assertEqual(done.call_args.args[-1], "原始异常")
            self.assertIn("磁盘写入失败", log.call_args.args[0])
