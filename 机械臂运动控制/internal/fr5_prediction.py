"""Tool-0 FR5 prediction for Rx=180, Ry=0 and the saved elbow-up branch.

DH dimensions from FAIRINO 3.9.2, robot_brief_introduction table 2.4-5.
Controller IK/FK and joint limits must still validate every transmitted target.
"""
import math


def wrap(angle):
    return (angle + 180.) % 360. - 180.


def numbers(values, size):
    if len(values) != size or not all(type(x) in (int, float) and math.isfinite(x) for x in values):
        raise ValueError("无效的运动学数据")
    return tuple(values)


def joints(xyz, rz):
    x, y, z = numbers(xyz, 3)
    rz, = numbers((rz,), 1)
    radial = math.hypot(x, y)
    if radial <= 102.001:
        raise ValueError("FR5 预测接近肩部奇异点或不可达")
    r = math.sqrt((radial-102.)*(radial+102.))
    u, v = r-102., 52.-z
    cosine = (u*u+v*v-425.**2-395.**2)/(2*425.*395.)
    if not -1.+1e-8 < cosine < 1.-1e-8:
        raise ValueError("FR5 预测接近肘部奇异点或不可达")
    q1 = wrap(math.degrees(math.atan2(y, x)-math.atan2(-102., -r)))
    q3 = math.acos(cosine)
    q2 = math.atan2(v, u)-math.atan2(395.*math.sin(q3), 425.+395.*math.cos(q3))
    q2, q3 = math.degrees(q2), math.degrees(q3)
    return numbers((q1, q2, q3, -90.-q2-q3, -90., q1+90.-rz), 6)


def joint_scale(xyz, rz, step, max_step):
    """Uniformly scale XYZ/Rz increments; reject unreachable or branch-crossing requests."""
    xyz = numbers(xyz, 3)
    step = numbers(step, 4)
    max_step, = numbers((max_step,), 1)
    if max_step <= 0:
        raise ValueError("关节步长必须大于零")
    initial = joints(xyz, rz)

    def change(scale):
        q = joints(tuple(x+scale*d for x, d in zip(xyz, step)), rz+scale*step[3])
        # q1 wrapping and q2 branch changes are never treated as short movements.
        if abs(q[0]-initial[0]) > 180 or abs(q[1]-initial[1]) > 180:
            raise ValueError("FR5 预测跨越关节构型分支")
        return max(abs(a-b) for a, b in zip(q, initial))

    delta = change(1.)
    if delta <= max_step:
        return 1.
    scale = max_step/delta
    for _ in range(16):
        delta = change(scale)
        if delta <= max_step:
            return scale
        scale *= min(.9, max_step/delta)
    raise ValueError("FR5 关节步长缩放未收敛")
