"""Pure model tests. No robot access."""
import math
import unittest

from internal.fr5_prediction import joint_scale, joints

XYZ = (-410.10809326171875, -144.23565673828125, 359.8697814941406)


class PredictionTest(unittest.TestCase):
    def test_saved_pose_and_continuous_yaw(self):
        expected = (5.807221889495849, -97.8221435546875, 114.4719161987304,
                    -106.6497802734375, -90., -46.19277572631836)
        for a, b in zip(joints(XYZ, 142.), expected):
            self.assertAlmostEqual(a, b, delta=.00001)
        self.assertAlmostEqual(joints(XYZ, 502.)[5], expected[5]-360, delta=.00001)

    def test_uniform_scale_and_identity(self):
        self.assertEqual(joint_scale(XYZ, 142., (0.,)*4, .16), 1.)
        self.assertEqual(joint_scale(XYZ, 142., (.01, 0., 0., .01), .16), 1.)
        initial = joints(XYZ, 142.)
        for step in [(2., -3., 4., 2.), (-5., 3., -8., -3.), (0., 0., 0., 5.)]:
            scale = joint_scale(XYZ, 142., step, .16)
            self.assertTrue(0 < scale < 1)
            target = joints(tuple(x+scale*d for x,d in zip(XYZ,step)),142.+scale*step[3])
            self.assertLessEqual(max(abs(a-b) for a,b in zip(initial,target)), .16+1e-12)

    def test_invalid_or_unreachable(self):
        for xyz in [(0.,0.,0.), (102.,0.,0.), (2000.,0.,0.), (math.nan,0.,0.)]:
            with self.assertRaises(ValueError):
                joints(xyz,142.)
        for maximum in [0., -1., math.inf, True]:
            with self.assertRaises(ValueError):
                joint_scale(XYZ,142.,(0.,)*4,maximum)
        with self.assertRaises(ValueError):
            joint_scale(XYZ,142.,(math.inf,0.,0.,0.),.16)
        with self.assertRaises(ValueError):
            joint_scale(XYZ,142.,(3000.,0.,0.,0.),.16)

    def test_branch_crossing_rejected(self):
        with self.assertRaisesRegex(ValueError, "分支"):
            joint_scale((400., 101.9, 300.),142.,(0.,.2,0.,0.),.16)
