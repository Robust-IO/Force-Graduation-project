"""Joint trace fields verified from synthetic feedback and loopback ServoJ."""
from io import BytesIO
import struct
import time
import unittest
from unittest.mock import patch

from internal import servo_control as sc
from internal.motion_stats import MotionStats
from internal.teleop_trace import Trace
from .test_control import packet
from .test_servo import simulator


class JointTraceTest(unittest.TestCase):
    def test_joint_fault_captures_rejected_sample(self):
        data = packet(3)
        struct.pack_into("<6d", data, 16, 0., 0., 0., 0., 0., 2.1)
        data[-2:] = struct.pack("<H", sum(data[:-2]) % 65536)
        trace = Trace()
        monitor = sc.Monitor(BytesIO(packet(1) + packet(2) + data), MotionStats(time.monotonic()), trace=trace)
        monitor.joint_path = object.__new__(sc.JointPath)
        monitor.joint_path.q = (0.,)*6
        monitor.read()
        self.assertIn("实际关节", str(monitor.error))
        self.assertEqual(trace.events[-1]["kind"], "joint_trip")
        self.assertEqual(trace.events[-1]["actual_j6"], 2.1)

    def test_actual_joint_order_and_sequence(self):
        trace = Trace()
        monitor = sc.Monitor(BytesIO(packet(1) + packet(2)), MotionStats(time.monotonic()), trace=trace)
        values = (1.2, -2.3, 3.4, -4.5, 5.6, -6.7)
        data = packet(3)
        struct.pack_into("<6d", data, 16, *values)
        monitor.confirmed = (7, sc.ZERO, 0.)
        def read(_):
            monitor.finished.set()
            return data
        with patch.object(sc, "read_packet", side_effect=read):
            monitor.read()
        self.assertIsNone(monitor.error)
        row = trace.events[-1]
        self.assertEqual(row["seq"], 7)
        self.assertEqual(tuple(row[f"actual_j{i}"] for i in range(1, 7)), values)

    def test_command_matches_acknowledged_joint_targets(self):
        hold = sc.VelocityInput()
        trace = Trace()
        stats = MotionStats(time.monotonic())
        with simulator(hold, "joint") as calls:
            hold.update(0., 0., 0., 5.)
            sc.servo_velocity("sim", hold, stats, trace=trace)
        targets = [args[0] for method, args, _ in calls if method == "ServoJ"]
        rows = [event for event in trace.events if event["kind"] == "command"]
        self.assertEqual(len(rows), len(targets))
        self.assertGreater(len(rows), 20)
        for seq, (row, target) in enumerate(zip(rows, targets), 1):
            self.assertEqual(row["seq"], seq)
            self.assertEqual([row[f"cmd_j{i}"] for i in range(1, 7)], target)
