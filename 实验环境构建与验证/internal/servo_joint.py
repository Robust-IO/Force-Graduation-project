"""FR5 V3.9.3 joint targets for a continuous tool-0, base-frame trajectory."""
import json
import math
from pathlib import Path

from time import monotonic

from internal.relative_control import call, request

START = Path(__file__).with_name("start_pose.json")
MAX_JOINT_STEP = .16  # degrees per 8 ms


def wrap(angle):
    return (angle + 180.) % 360. - 180.


def numbers(values, size):
    if len(values) != size or not all(type(x) in (int, float) and math.isfinite(x) for x in values):
        raise ValueError("无效的运动学数据")
    return tuple(values)


def query(conn, method, *args, size=6):
    result = request(conn, method, *args)
    if not isinstance(result, (tuple, list)) or not result or type(result[0]) is not int or result[0] != 0:
        raise RuntimeError(f"{method} 失败 {result}")
    return numbers(result[1:], size)


def experiment_angle(start):
    zero = numbers(json.loads(START.read_text())["tcp"], 6)[5]
    angle = wrap(start[5] - zero)
    if abs(angle) > 90.05 or abs(wrap(start[3]-180)) > .3 or abs(start[4]) > .3:
        raise ValueError("键盘 ServoJ 要求竖直向下、实验 Rz 在 ±90° 内")
    return angle


class JointPath:
    def __init__(self, conn, start, joints):
        self.conn = conn
        self.q = numbers(joints, 6)
        version = request(conn, "GetSoftwareVersion")
        if version[:3] != [0, 'FR5-V1-002(V6.0)', 'v3.9.3']:
            raise RuntimeError(f"ServoJ 控制器版本不匹配 {version}")
        self.limits = query(conn, "GetJointSoftLimitDeg", 1, size=12)
        self.solve(start, .03)

    def solve(self, pose, max_step=MAX_JOINT_STEP):
        target = list(numbers(pose, 6))
        target[5] = wrap(target[5])
        q = query(self.conn, "GetInverseKinRef", 0, target, list(self.q))
        for i, (prev, value) in enumerate(zip(self.q, q)):
            lo, hi = self.limits[2*i:2*i+2]
            if not lo+3 < value < hi-3 or abs(value-prev) > max_step:
                raise RuntimeError(f"J{i+1} 逆解跳变或接近限位 {prev:.4f} → {value:.4f}")
        fk = query(self.conn, "GetForwardKin", list(q))
        if math.dist(fk[:3], target[:3]) > .05 or any(abs(wrap(a-b)) > .05 for a,b in zip(fk[3:],target[3:])):
            raise RuntimeError("ServoJ 正解回算偏差超限")
        return q

    def check_joints(self, actual):
        if any(abs(x-y) > 2. for x,y in zip(numbers(actual, 6), self.q)):
            raise RuntimeError("实际关节与 ServoJ 指令偏差超限")

    def send(self, target, period, guard):
        began = monotonic()
        q = self.solve(target)
        guard()
        issued = monotonic()
        if issued - began > period:
            raise TimeoutError("逆解和正解检查超过伺服周期，未发送过期目标")
        call(self.conn, "ServoJ", list(q), [0.] * 4, 0., 0., period, 0., 0., 0)
        self.q = q
        return issued, issued - began
