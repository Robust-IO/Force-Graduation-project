"""Exercise coordinated limiting without hardware."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from internal.fr5_prediction import joints
from internal.servo_control import PERIOD, ZERO, ramp, yaw_ramp
from internal.teleop_follow import Follower, CATCH_MM, CATCH_DEG
from internal.teleop_limits import DEFAULT_WORKSPACE, EDGE_MM, Workspace, limit_step
from internal.teleop_live import Session
from internal.teleop_mapping import COARSE, Mapping
from .test_servo import simulator
from .test_teleop import sample, START


class LimitsTest(unittest.TestCase):
    def test_start_pose_and_fixed_envelope(self):
        ws = DEFAULT_WORKSPACE
        q = joints(START[:3], START[5])
        ws.check_start(START, q)
        with self.assertRaisesRegex(ValueError, "构型"):
            ws.check_start(START, (*q[:4], 90., q[-1]))
        for xyz in ((START[0], START[1], ws.low[2]-1), (math.nan, -144., 360.)):
            with self.assertRaises(ValueError):
                limit_step(xyz, 142., (0.,)*4, ws, (0.,)*4)
        with self.assertRaises(ValueError):
            Workspace((0.,0.,0.), (1.,10.,10.))

    def test_workspace_brakes_and_allows_retreat(self):
        ws = DEFAULT_WORKSPACE
        h = ws.low[2]+EDGE_MM
        step = (0.,0.,-.2,.04)
        limited, reason = limit_step((-410.,-144.,h+.7),142.,step,ws,step)
        self.assertIn("工作空间", reason)
        self.assertTrue(-.2 < limited[2] < 0)
        self.assertAlmostEqual(limited[3]/step[3],limited[2]/step[2])
        edge = (-410., -144., h)
        self.assertEqual(limit_step(edge,142.,step,ws,(0.,)*4)[0], (0.,)*4)
        self.assertEqual(limit_step(edge,142.,(0.,0.,.002,0.),ws,(0.,)*4)[0], (0.,0.,.002,0.))

    def test_diagonal_brakes_from_confirmed_velocity(self):
        previous = (0., 25.*PERIOD, 0., 0.)
        step = (.4*PERIOD, 24.49*PERIOD, 0., 0.)
        limited, reason = limit_step((-311., -140., 360.), 142., step, DEFAULT_WORKSPACE, previous)
        self.assertEqual(reason, "工作空间制动")
        self.assertEqual(limited[0], 0.)
        self.assertAlmostEqual(limited[1]/PERIOD, 23.)
        with self.assertRaisesRegex(ValueError, "突变"):
            limit_step(START[:3],142.,(0.,0.,0.,2.),DEFAULT_WORKSPACE,(0.,)*4)

    def test_joint_limiter_keeps_direction(self):
        xyz = START[:3]
        step = (.012, .008, .006, .020)
        previous = (.012, .008, .006, .0195)
        with patch("internal.teleop_limits.PREDICT_STEP", .02):
            bounded, reason = limit_step(xyz,142.,step,DEFAULT_WORKSPACE,previous)
        self.assertIn("关节限速", reason)
        ratio = bounded[0]/step[0]
        self.assertTrue(0 < ratio < 1)
        for b, d in zip(bounded, step):
            self.assertAlmostEqual(b, d*ratio)
        q0 = joints(xyz,142.)
        q1 = joints(tuple(x+d for x,d in zip(xyz,bounded)),142.+bounded[3])
        self.assertLessEqual(max(abs(a-b) for a,b in zip(q0,q1)), .02+1e-10)

    def test_no_servo_start_outside_workspace(self):
        s = Session(sample(), True, workspace=Workspace((-450., -200., 375.),(-350., -100., 410.)))
        with simulator(s, "teleop") as calls, self.assertRaisesRegex(ValueError,"工作空间"):
            s.run()
        self.assertFalse(any(m in ("ServoMoveStart", "ServoJ") for m, *_ in calls))

    def test_catchup_budget_includes_ramp_and_braking(self):
        for gear in (COARSE, replace(COARSE, speed=15., yaw_speed=3.)):
            cmd = (0.,)*4
            f = Follower(0., cmd, gear)
            v, w = ZERO, 0.
            for i in range(1, 201):
                t = PERIOD*i
                u = min(i,100)*PERIOD
                f.update(t, (u*18., -u*16., u*13., u*8.),cmd)
                if i == 100:
                    start = cmd
                    travel = angle = 0.
                desired, rz = f.request(t, cmd)
                v, w = ramp(v,desired), yaw_ramp(w,rz)
                cmd = tuple(x+PERIOD*d for x,d in zip(cmd,(*v,w)))
                if i >= 100:
                    travel += math.hypot(*v)*PERIOD
                    angle += abs(w)*PERIOD
            self.assertGreater(math.dist(cmd[:3],start[:3]),1.)
            self.assertLessEqual(travel,CATCH_MM+1e-6)
            self.assertLessEqual(angle,CATCH_DEG+1e-6)
            self.assertEqual((v,w),(ZERO,0.))

    def test_custom_scale_survives_reset(self):
        m = Mapping(START, fine_scale=.2, coarse_scale=1.1, stage="step2")
        m.toggle(None)
        self.assertEqual(m.gear.xyz_scale,1.1)
        m.toggle(None)
        self.assertEqual((m.gear.xyz_scale,m.gear.speed,m.gear.yaw_speed),(.2,15.,3.))
