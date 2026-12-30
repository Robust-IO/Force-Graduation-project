import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import reset
import set_start_pose


class StartPoseTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "start_pose.json"
        self.old = json.dumps({"tcp": [1, 2, 3, 180, 0, 142]})
        self.path.write_text(self.old)
        self.initial = ((125., -300., 405., -179.8, .1, 141.9), (0.,)*6, (0.,)*6, 1)
        self.enterContext(patch.object(reset, "START", self.path))
        self.read = self.enterContext(patch.object(reset, "read_start", return_value=self.initial))
        self.execute = self.enterContext(patch.object(reset, "execute"))
        self.execute.side_effect = self.arrive
        self.enterContext(patch.object(reset.gripper, "connect"))
        self.gripper = self.enterContext(patch.object(reset.gripper, "write"))
        self.enterContext(patch.object(reset.gripper, "read", side_effect=[
            reset.gripper.State(0xf9,0,0)] * 4 + [reset.gripper.State(0xb9,120,0)]))
        proxy = self.enterContext(patch.object(reset.xmlrpc.client, "ServerProxy"))
        self.robot = proxy.return_value.__enter__.return_value
        self.robot.GetSoftwareVersion.return_value = [0, 'FR5-V1-002(V6.0)', 'v3.9.3']
        self.robot.GetJointSoftLimitDeg.return_value = [0] + [-180, 180]*6

        def inverse(mode, point, reference):
            self.robot.GetForwardKin.return_value = [0] + point
            return [0] + [v + .1 for v in reference]

        self.robot.GetInverseKinRef.side_effect = inverse

    def arrive(self, initial, target, duration):
        self.read.return_value = (target, *initial[1:])

    def test_fixed_tool_never_closes(self):
        set_start_pose.set_start_pose(True, fixed_tool=True)
        self.execute.assert_called_once()
        self.gripper.assert_not_called()

    def test_save_before_move_and_reset_compatibility(self):
        def verify(initial, target, duration):
            self.gripper.assert_not_called()
            self.read.return_value = (target, *initial[1:])
            saved = json.loads(self.path.read_text())
            self.assertEqual(saved['tcp'], [125, -300, 405, 180, 0, 142])
            self.assertEqual(saved['joints'], [.2]*6)
            self.assertEqual(target[3], -180)
            self.assertEqual(reset.plan(*initial[:2], saved['tcp'], saved['joints'], self.robot),
                             (target, duration))
        self.execute.side_effect = verify
        set_start_pose.set_start_pose(True)
        self.execute.assert_called_once()
        self.assertEqual(self.gripper.call_args.args[1:], (9, 255 << 8, 0xFA10))
        self.assertEqual(self.path.with_suffix(".previous.json").read_text(), self.old)

    def test_crossing_yaw_keeps_canonical_saved_angle(self):
        self.read.return_value = ((125., -300., 405., 180., 0., -179.), *self.initial[1:])
        self.robot.GetInverseKinRef.side_effect = lambda mode, point, ref: self.inverse_constant(point)
        set_start_pose.set_start_pose(True)
        self.assertEqual(json.loads(self.path.read_text())['tcp'][5], 142.)
        self.assertAlmostEqual(self.execute.call_args.args[1][5], -218.)
        self.gripper.assert_called_once()

    def inverse_constant(self, point):
        self.assertLessEqual(abs(point[5]),180)
        self.robot.GetForwardKin.return_value = [0] + point
        return [0]+[0.]*6

    def test_preview_and_rejections(self):
        set_start_pose.set_start_pose()
        self.gripper.assert_not_called()
        self.read.side_effect = [self.initial, ((124., *self.initial[0][1:]), *self.initial[1:])]
        with self.assertRaisesRegex(RuntimeError, "预检后"):
            set_start_pose.set_start_pose(True)
        self.read.side_effect = None
        self.robot.GetInverseKinRef.side_effect = None
        self.robot.GetInverseKinRef.return_value = [14]
        with self.assertRaisesRegex(RuntimeError, "逆解失败"):
            set_start_pose.set_start_pose(True)
        self.assertEqual(self.path.read_text(), self.old)
        self.execute.assert_not_called()

    def test_move_failure_preserves_saved_goal(self):
        self.execute.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            set_start_pose.set_start_pose(True)
        self.assertEqual(json.loads(self.path.read_text())['tcp'][3:], [180, 0, 142])
        self.gripper.assert_not_called()

    def test_preserve_calibrated_yaw(self):
        self.path.write_text(json.dumps({"tcp": [1, 2, 3, -179.999, 0.002, 136.572235]}))
        self.robot.GetInverseKinRef.side_effect = lambda mode, point, ref: self.inverse_constant(point)
        set_start_pose.set_start_pose(True)
        self.assertEqual(json.loads(self.path.read_text())["tcp"], [125, -300, 405, 180, 0, 136.572235])

    def test_aligned_still_saves(self):
        self.read.return_value = ((1., 2., 3., 180., 0., 142.), *self.initial[1:])
        set_start_pose.set_start_pose(True)
        self.assertEqual(json.loads(self.path.read_text())['tcp'][:3], [1, 2, 3])
        self.execute.assert_not_called()
        self.gripper.assert_called_once()
