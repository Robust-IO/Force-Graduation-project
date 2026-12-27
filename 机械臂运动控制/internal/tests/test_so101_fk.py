"""FK tests use independent sequential point rotations and geometric invariants."""
import math
import unittest

import numpy as np

from internal.so101_fk import ORIGINS, VIRTUAL_TCP_MM, virtual_tcp


def rotate(point, axis, angle):
    """Rodrigues rotation of one point about a canonical axis."""
    unit = np.eye(3)[axis]
    c, s = math.cos(angle), math.sin(angle)
    return point*c + np.cross(unit, point)*s + unit*np.dot(unit, point)*(1-c)


def reverse_point_fk(joints):
    point = np.array(VIRTUAL_TCP_MM)
    for angle, (xyz, rpy) in reversed(list(zip(joints, ORIGINS))):
        point = rotate(point, 2, math.radians(angle))
        for axis, rotation in enumerate(rpy):
            point = rotate(point, axis, rotation)
        point += np.array(xyz)*1000
    return point


class FKTest(unittest.TestCase):
    def test_zero(self):
        np.testing.assert_allclose(virtual_tcp((0,)*5),
                                   (360.700979325319, -0.176093072683, 234.370765721255),
                                   atol=1e-9)
        self.assertTrue(all(type(v) is float for v in virtual_tcp((0,)*5)))

    def test_independent_point_composition(self):
        for joints in ((0,-90,90,0,0), (30,20,-40,50,60), (-90,70,20,-45,-150)):
            np.testing.assert_allclose(virtual_tcp(joints), reverse_point_fk(joints), atol=1e-10)

    def test_wrist_roll_decoupled(self):
        for arm in ((0,0,0,0), (30,20,-40,50)):
            expected = virtual_tcp((*arm,0))
            for roll in (-720, -180, -45, 90, 180, 360, 1000):
                np.testing.assert_allclose(virtual_tcp((*arm,roll)), expected, atol=1e-10)

    def test_base_pan_circle(self):
        pivot = np.array(ORIGINS[0][0])*1000
        initial = np.array(virtual_tcp((0,20,-40,50,0))) - pivot
        # The URDF's first fixed roll is approximately pi, so +J1 turns toward -Y.
        rotated = np.array(virtual_tcp((90,20,-40,50,0))) - pivot
        self.assertAlmostEqual(np.linalg.norm(initial), np.linalg.norm(rotated), places=10)
        np.testing.assert_allclose(rotated, (initial[1], -initial[0], initial[2]), atol=.003)

    def test_invalid_input(self):
        for joints in (None, (), (0,)*6, (0,0,0,0,math.nan),
                       (0,0,math.inf,0,0), (0,0,False,0,0), ("0",)*5,
                       [[0]]*5, (0,0,complex(1,2),0,0)):
            with self.subTest(joints=joints), self.assertRaises(ValueError):
                virtual_tcp(joints)


if __name__ == "__main__":
    unittest.main()
