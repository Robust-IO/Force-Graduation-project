"""SO101 leader virtual TCP, in base-frame millimetres.

Angles follow the upstream new-calibration convention (joint-range midpoints).
The caller must verify encoder zero/sign alignment on the actual Hiwonder arm.
Source checked 2026-12-26:
https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_leader_new_calib.urdf
"""
import math

import numpy as np

# Ordered shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll.
# URDF xyz in metres, rpy in radians, and all five local joint axes are +Z.
ORIGINS = (
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159)),
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.)),
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708)),
    ((-0.1349, 0.0052, 3.62355e-17), (4.02456e-15, 8.67362e-16, -1.5708)),
    ((5.55112e-17, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),
)
VIRTUAL_TCP_MM = (0., 0., -67.46695884)
MAX_TILT_DEG = 60.0


def _rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                     (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                     (-sp, cp*sr, cp*cr)))


_FIXED = tuple((np.array(xyz) * 1000, _rotation(rpy)) for xyz, rpy in ORIGINS)


def tcp_pose(joints_deg):
    """Return wrist-axis XYZ (mm), leveled handle heading and tilt (degrees)."""
    try:
        if len(joints_deg) != 5 or any(isinstance(q, (bool, str)) for q in joints_deg):
            raise ValueError("需要五个有限关节角，单位为度")
        angles = np.asarray(joints_deg, dtype=float)
        if angles.shape != (5,) or not np.isfinite(angles).all():
            raise ValueError("需要五个有限关节角，单位为度")
    except (TypeError, OverflowError) as exc:
        raise ValueError("需要五个有限关节角，单位为度") from exc
    position = np.zeros(3)
    rotation = np.eye(3)
    for angle, (xyz, fixed) in zip(angles, _FIXED):
        position += rotation @ xyz
        rotation = rotation @ fixed @ _rotation((0., 0., math.radians(float(angle) % 360)))
    point = position + rotation @ VIRTUAL_TCP_MM
    xyz = tuple(float(x) for x in point)
    # Local -Z points down in the working pose. Level the wrist, keeping XYZ unchanged.
    tilt = math.degrees(math.acos(float(np.clip(rotation[2, 2], -1., 1.))))
    if tilt > MAX_TILT_DEG:
        return xyz, None, tilt
    # Z twist of R (horizontal polar factor), with the handle pointing along local -X.
    heading = math.degrees(math.atan2(rotation[0, 1] - rotation[1, 0],
                                      -rotation[0, 0] - rotation[1, 1]))
    return xyz, heading, tilt


def virtual_tcp(joints_deg):
    """Position remains defined even when leveled yaw is unavailable."""
    return tcp_pose(joints_deg)[0]
