import json
import struct
import time
import unittest
from unittest.mock import Mock, patch
from internal.tests.test_control import packet
import reset
from internal import servo_joint


class ResetTest(unittest.TestCase):
    def test_wrapped_roll(self):
        goal = json.loads(reset.START.read_text())
        target = goal['tcp'][:3] + [180., 0., 142.]
        q = goal['joints']
        start = target[:3] + [-179.95, 0., target[5]]
        robot = Mock()
        robot.GetSoftwareVersion.return_value = [0, 'FR5-V1-002(V6.0)', 'v3.9.3']
        robot.GetJointSoftLimitDeg.return_value = [0]+[-180,180]*6
        robot.GetInverseKinRef.return_value = [0]+q
        robot.GetForwardKin.return_value = [0]+target
        result,_ = reset.plan(start,q,target,q,robot)
        self.assertAlmostEqual(result[3],-180)
        self.assertEqual(result[:3],tuple(start[:3]))
        second_read = start[:3] + [179.999, 0., target[5]]
        self.assertAlmostEqual(reset.continuous_target(second_read, result)[3], 180.)
        # More than 50 mm, 6 degrees and 20 joint degrees away, but continuous.
        far = list(target)
        far[0] -= 100
        far[5] -= 10
        start_q = [q[0]+25] + q[1:]
        def ik(mode, point, ref):
            robot.GetForwardKin.return_value = [0] + point
            return [0, q[0]+(target[0]-point[0])/4]+q[1:]
        robot.GetInverseKinRef.side_effect = ik
        result, duration = reset.plan(far,start_q,target,q,robot)
        self.assertEqual(result,tuple(target))
        self.assertAlmostEqual(duration, 6.)
        robot.GetInverseKinRef.side_effect = None
        robot.GetInverseKinRef.return_value = [0,q[0]+3]+q[1:]
        with self.assertRaises(RuntimeError):
            reset.plan(start,q,target,q,robot)

    def test_measured_roll_near_boundary(self):
        start = (0., 0., 0., 179.999, 0., 136.57)
        goal = (0., 0., 0., -179.998, 0., 136.57)
        result = reset.continuous_target(start, goal)
        self.assertAlmostEqual(result[3], 180.002)
        self.assertAlmostEqual(reset.continuous_target(goal, result)[3], goal[3])
        with self.assertRaises(ValueError):
            reset.continuous_target(start, (0., 0., 0., -150., 0., 136.57))

    def test_wrap_across_yaw_boundary(self):
        start = (0.,0.,0.,180.,0.,-128.)
        target = reset.continuous_target(start, (0.,0.,0.,180.,0.,142.))
        self.assertAlmostEqual(target[5], -218.)
        self.assertAlmostEqual(reset.motion_time(start, target), 27.)

    def test_servoj_return(self):
        start = (0.,0.,0.,180.,0.,-179.96)
        target = (*start[:5],179.96)
        raw = (0.,6.,-34.,0.,0.,0.)
        initial = (start, (0.,)*6, raw, 0)
        calls = []
        q = initial[1]
        def query(conn, method, *args):
            if method == "GetSoftwareVersion":
                return [0,'FR5-V1-002(V6.0)','v3.9.3']
            if method == "GetJointSoftLimitDeg":
                return [0]+[-175.,175.]*6
            if method == "GetInverseKinRef":
                self.assertLessEqual(abs(args[1][5]),180)
                return [0, *q[:5], reset.difference(start[5],args[1][5])]
            self.assertEqual(method,"GetForwardKin")
            return [0,*start[:5], reset.wrap(start[5]-args[0][5])]
        def command(conn, method, *args):
            nonlocal q
            calls.append(method)
            if method == "ServoJ":
                self.assertLess(abs(q[5]-args[0][5]),.01)
                q = args[0]
        count = 0
        def sample(stream):
            nonlocal count
            time.sleep(.01)
            count += 1
            data = bytearray(packet(count, orientation=(180.,0.,reset.wrap(start[5]-q[5]))))
            struct.pack_into("<6d",data,16,*q)
            data[548] = 1
            struct.pack_into("<6d",data,452,*raw)
            return data
        with patch.object(reset, "feedback_socket"), patch.object(reset,"snapshot",return_value=initial), \
                patch.object(reset, "read_packet", side_effect=sample), patch.object(reset, "call", side_effect=command), \
                patch.object(servo_joint,"request",side_effect=query), patch.object(servo_joint,"call",side_effect=command):
            reset.execute(initial, target, .8)
        self.assertEqual(calls, ["ServoMoveStart"]+["ServoJ"]*101+["ServoMoveEnd"])
        self.assertAlmostEqual(q[5], .08)

    def test_guard(self):
        data = bytearray(packet(1))
        data[548] = 1
        raw = (0.,6.,-34.,0.,0.,0.)
        struct.pack_into('<6d',data,452,*raw)
        self.assertTrue(reset.check_sample(data,[0]*6,raw,0)[1])
        for off in [549,559,564,565,771,548]:
            bad = data.copy()
            bad[off] ^= 1
            with self.assertRaises(RuntimeError):
                reset.check_sample(bad,[0]*6,raw,0)
        with self.assertRaises(RuntimeError):
            reset.check_sample(data,[0]*6,[0]*6,0)

    def test_combined_rate_limits(self):
        for goal in [(100,0,0,0,0,0), (0,0,0,0,0,20), (0,80,60,8,-6,10)]:
            duration = reset.motion_time([0]*6, goal)
            self.assertLessEqual(1.5 * reset.math.hypot(*goal[:3]) / duration, 25)
            self.assertLessEqual(1.5 * sum(map(abs,goal[3:])) / duration, 5)
        self.assertAlmostEqual(reset.motion_time([0]*6,[0]*5+[20]), 6)

    def test_tracking_lag_requires_actual_progress(self):
        data = bytearray(packet(1, (10,0,0)))
        data[548] = 1
        raw = (0.,6.,-34.,0.,0.,0.)
        struct.pack_into('<6d',data,452,*raw)
        goal = (12,0,0,0,0,0)
        reset.check_sample(data, goal, raw, 0, (8,0,0,0,0,0))
        for previous in [(10,0,0,0,0,0), (12,0,0,0,0,0), (10,2,0,0,0,0)]:
            with self.assertRaises(RuntimeError):
                reset.check_sample(data, goal, raw, 0, previous)

    def test_fixed_tool_checks_but_does_not_close(self):
        target = (0.,)*6
        initial = ((60.,0.,0.,0.,0.,0.),)
        with patch.object(reset.gripper, "connect"), patch.object(reset.gripper, "read") as read, \
                patch.object(reset.gripper, "write") as write, patch.object(reset, "execute") as execute, \
                patch.object(reset, "read_start", return_value=(target,None,None,None)):
            read.return_value = reset.gripper.State(0, 0, 0)
            with self.assertRaises(RuntimeError):
                reset.reset_live(initial, target, 4, fixed_tool=True)
            execute.assert_not_called()
            read.return_value = reset.gripper.State(0xf9, 119, 0)
            reset.reset_live(initial, target, 4, fixed_tool=True)
            execute.assert_called_once_with(initial, target, 4)
            write.assert_not_called()

    def test_gripper_sequence(self):
        target = (0.,)*6
        initial = ((60.,0.,0.,0.,0.,0.),)
        closed = reset.gripper.State(0xf9, 255, 0)
        opened = reset.gripper.State(0xf9, 0, 0)
        with patch.object(reset.gripper,"connect"), patch.object(reset.gripper,"read") as read, \
                patch.object(reset.gripper,"write") as write, patch.object(reset,"execute") as execute, \
                patch.object(reset,"read_start",return_value=(target,None,None,None)):
            read.return_value = reset.gripper.State(0,0,0)
            with self.assertRaises(RuntimeError):
                reset.reset_live(initial, target, 4)
            write.assert_not_called()
            execute.assert_not_called()
            read.return_value = closed
            execute.side_effect = TimeoutError()
            with self.assertRaises(TimeoutError):
                reset.reset_live(initial, target, 4)
            write.assert_not_called()
            execute.side_effect = None
            contact = reset.gripper.State(0xb9, 108, 0)
            read.side_effect = [opened]*4 + [closed]
            reset.reset_live(initial, target, 4)
            self.assertEqual(write.call_args.args[1:], (9, 255 << 8, 0xFA10))
            execute.reset_mock()
            read.side_effect = [opened]*4 + [contact]
            reset.reset_live((target,), target, 0.8)
            execute.assert_not_called()
            self.assertEqual(write.call_count, 2)
            for state in (closed, contact):
                read.side_effect = [state]*4
                reset.reset_live((target,), target, 0.8)
            self.assertEqual(write.call_count, 2)
            read.side_effect = [opened]*4 + [reset.gripper.State(0x79,100,0)]
            with self.assertRaisesRegex(RuntimeError, "未确认夹爪闭合"):
                reset.reset_live((target,), target, 0.8)
