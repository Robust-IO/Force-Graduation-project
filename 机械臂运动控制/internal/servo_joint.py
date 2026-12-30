"""FR5 V3.9.3 joint targets for a continuous tool-0, base-frame trajectory."""
import json
import math
from pathlib import Path

from time import monotonic

from internal.fr5_prediction import numbers, wrap
from internal.relative_control import call, request

START = Path(__file__).with_name("start_pose.json")
MAX_JOINT_STEP = .16  # degrees per 8 ms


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
    def __init__(self, conn, start, joints, *, trace=None):
        self.conn = conn
        self.trace = trace
        self.seq = 0
        self.q = numbers(joints, 6)
        version = request(conn, "GetSoftwareVersion")
        if version[:3] != [0, 'FR5-V1-002(V6.0)', 'v3.9.3']:
            raise RuntimeError(f"ServoJ 控制器版本不匹配 {version}")
        self.limits = query(conn, "GetJointSoftLimitDeg", 1, size=12)
        self.timing = {}
        began = monotonic()
        try:
            self.solve(start, .03)
        finally:
            if trace is not None:
                trace.add("kinematics", began, seq=0, status="preflight",
                          check_ms=(monotonic()-began)*1000, **self.timing)

    def timed_query(self, key, method, *args):
        began = monotonic()
        try:
            return query(self.conn, method, *args)
        finally:
            self.timing[key] = (monotonic() - began) * 1000

    def solve(self, pose, max_step=MAX_JOINT_STEP):
        target = list(numbers(pose, 6))
        if abs(target[3]) > 180:
            target[3] = wrap(target[3])
        target[5] = wrap(target[5])
        q = self.timed_query("ik_ms", "GetInverseKinRef", 0, target, list(self.q))
        self.check_next(q, max_step)
        fk = self.timed_query("fk_ms", "GetForwardKin", list(q))
        if math.dist(fk[:3], target[:3]) > .05 or any(abs(wrap(a-b)) > .05 for a,b in zip(fk[3:],target[3:])):
            raise RuntimeError("ServoJ 正解回算偏差超限")
        return q

    def check_next(self, q, max_step=MAX_JOINT_STEP):
        for i, (prev, value) in enumerate(zip(self.q, q)):
            lo, hi = self.limits[2*i:2*i+2]
            if not lo+3 < value < hi-3 or abs(value-prev) > max_step:
                raise RuntimeError(f"J{i+1} 逆解跳变或接近限位 {prev:.4f} → {value:.4f}")

    def check_joints(self, actual):
        if any(abs(x-y) > 2. for x,y in zip(numbers(actual, 6), self.q)):
            raise RuntimeError("实际关节与 ServoJ 指令偏差超限")

    def _transmit(self, q, period):
        call(self.conn, "ServoJ", list(q), [0.] * 4, 0., 0., period, 0., 0., 0)
        self.q = q

    def send_verified(self, q, period, guard, deadline):
        """Fixed in-memory trajectory only. Every point already passed solve() before arming."""
        self.seq += 1
        q = numbers(q, 6)
        self.check_next(q)
        guard()
        if monotonic() > deadline:
            raise TimeoutError(f"预检轨迹指令 #{self.seq} 已超过本周期预算，未发令")
        self._transmit(q, period)

    def send(self, target, period, guard):
        self.seq += 1
        self.timing = {}
        began = monotonic()
        status = "check_failed"
        try:
            q = self.solve(target)
            guard()
            issued = monotonic()
            self.timing["check_ms"] = (issued - began) * 1000
            if issued - began > period:
                status = "timeout"
                raise TimeoutError(
                    f"逆解和正解检查超过伺服周期，未发送过期目标 · 指令 #{self.seq} "
                    f"IK {self.timing['ik_ms']:.3f} ms，FK {self.timing['fk_ms']:.3f} ms，"
                    f"含检查 {self.timing['check_ms']:.3f} ms，预算 {period*1000:g} ms")
            status = "rpc_failed"
            try:
                self._transmit(q, period)
            finally:
                self.timing["servo_ms"] = (monotonic() - issued) * 1000
            status = "ok"
            return issued, issued - began
        finally:
            if self.trace is not None:
                self.timing.setdefault("check_ms", (monotonic() - began) * 1000)
                self.trace.add("kinematics", began, seq=self.seq, status=status, **self.timing)
