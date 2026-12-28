"""Online four-axis reference and trajectory. Absolute base XYZ, continuous experiment yaw."""

from collections import deque
import math

from internal.fr5_prediction import joints, joint_scale
from internal.servo_control import (
    INPUT_TIMEOUT,
    PERIOD as DT,
    ZERO,
    MotionLimits,
    braking_speed,
    clamp_length,
    yaw_ramp,
)
from internal.servo_joint import numbers
from internal.teleop_follow import (
    CATCH_MM,
    CATCH_DEG,
    CATCH_UP,
    FEEDFORWARD_TTL,
    MAX_MISMATCH_MM,
    MAX_MISMATCH_DEG,
)
from internal.teleop_limits import EDGE_MM, PREDICT_STEP, WORKSPACE_BRAKE

REST = (*ZERO, 0.0)


def approach(current, desired, limits):
    """Slew a Cartesian vector. Brake to rest before a full reversal."""
    speed = math.hypot(*current)
    change = tuple(y - x for x, y in zip(current, desired))
    if not speed:
        return clamp_length(desired, limits.accel * DT)
    direction = tuple(x / speed for x in current)
    along = sum(x * y for x, y in zip(desired, direction))
    if along <= 0:
        change = clamp_length(tuple(-x for x in current), limits.decel * DT)
    elif math.hypot(*desired) < speed:
        # Strong braking is only available along the velocity, not for steering.
        side = clamp_length(tuple(x - along * y for x, y in zip(desired, direction)), limits.accel * DT)
        change = clamp_length(
            tuple((along - speed) * x + y for x, y in zip(direction, side)), limits.decel * DT
        )
    else:
        change = clamp_length(change, limits.accel * DT)
    return tuple(x + d for x, d in zip(current, change))


class _SimulationLimits(MotionLimits):
    # Offline sensitivity study only. Neither Session nor ServoJ accepts this profile.
    ceilings = (150.0, 45.0, 450.0, 120.0, 900.0, 240.0)


class Adaptive:
    """One engagement. update() consumes new data, step() runs at the actuator cadence."""

    def __init__(self, stamp, pose, gear, *, design=False):
        self.limits = (
            _SimulationLimits(gear.speed, gear.yaw_speed, 450.0, 120.0, 900.0, 240.0)
            if design
            else gear.limits
        )
        m = self.limits
        # Three-tick FIR. The change of acceleration is (a[k]-a[k-3])/3.
        self.jerk = 2 * m.decel / (3 * DT)
        self.yaw_jerk = 2 * m.yaw_decel / (3 * DT)
        self.budget = (
            (
                max(CATCH_MM, 2 * DT * m.speed + m.speed**2 / (2 * m.decel)),
                max(CATCH_DEG, 2 * DT * m.yaw_speed + m.yaw_speed**2 / (2 * m.yaw_decel)),
            )
            if design
            else (CATCH_MM, CATCH_DEG)
        )
        self.prev = self.last = self.velocity = REST
        self.q_accel_limit = 500.0 if design else 180.0
        self.q_rate = (0.0,) * 6
        self.reason = self.pause = ""
        self.requested = (0.0, 0.0)
        self.available = (m.speed, m.yaw_speed)
        self.rebase(stamp, pose, gear)

    def rebase(self, stamp, pose, gear):
        """Gear changes discard old intent, preserving velocity and smoothing state."""
        self.gear = gear
        (self.stamp,) = numbers((stamp,), 1)
        self.reference = self.raw = numbers(pose, 4)
        self.history = deque([(stamp, self.raw)], maxlen=9)
        self.filtered = REST
        self.frontier = list(pose)
        self.sign = [0] * 4
        self.retreat = [0] * 4
        self.smooth = self.raw
        self.until = [stamp] * 4
        self.remaining = list(self.budget)
        self.drift = (0.0, 0.0)
        self.saturated_since = None

    def update(self, stamp, target, command):
        target, command = numbers(target, 4), numbers(command, 4)
        if self.pause:
            return
        if not 0 < stamp - self.stamp < INPUT_TIMEOUT:
            raise ValueError("遥操作输入时间戳异常")
        while len(self.history) > 1 and self.history[1][0] <= stamp - 0.060:
            self.history.popleft()
        then, old = self.history[0]
        self.filtered = tuple((x - y) / max(0.060, stamp - then) for x, y in zip(target, old))
        self.history.append((stamp, target))
        alpha = -math.expm1(-(stamp - self.stamp) / 0.020)
        self.smooth = tuple(y + alpha * (x - y) for x, y in zip(target, self.smooth))
        error = []
        for i, (goal, current) in enumerate(zip(target, command)):
            yaw = i == 3
            dead = self.gear.dead_deg if yaw else self.gear.dead_mm
            d = goal - self.raw[i]
            advance = goal - self.frontier[i]
            e = self.reference[i] + d - current
            # A confirmed retreat cancels saturated position debt on this axis only.
            back = -self.sign[i] * advance
            self.retreat[i] = self.retreat[i] + 1 if back >= (0.12 if yaw else 0.25) else 0
            crossed = back > dead and self.sign[i] * e < -dead and d * e > 0
            if (
                crossed
                or back >= (0.3 if yaw else 0.9)
                or (self.retreat[i] >= 2 and self.sign[i] * self.filtered[i] < 0)
            ):
                self.retreat[i] = 0
                if abs(self.raw[i] - self.reference[i]) > dead:
                    e = advance
                self.until[i] = stamp
                self.sign[i] = 0
            if abs(advance) > dead and (not self.sign[i] or self.sign[i] * advance > 0):
                if self.sign[i] and stamp >= self.until[i] and abs(e - advance) > dead:
                    # A new nudge cannot revive a large, expired correction.
                    e = advance
                self.sign[i] = 1 if advance > 0 else -1
                self.frontier[i] = goal
                self.until[i] = stamp + CATCH_UP
                self.remaining[int(yaw)] = self.budget[int(yaw)]
            error.append(e)
        # Incremental anti-windup. Discarded displacement never re-enters the reference.
        fine = self.gear.name == "精调"
        room, twist = (8.0, 1.5) if fine else (6.0, 1.0)
        bounded = (*clamp_length(tuple(error[:3]), room), max(-twist, min(twist, error[3])))
        self.reference = tuple(x + d for x, d in zip(command, bounded))
        self.stamp, self.raw = stamp, target
        self.drift = math.dist(target[:3], self.reference[:3]), abs(target[3] - self.reference[3])
        if math.dist(bounded, error) > 1e-8:
            if self.saturated_since is None:
                self.saturated_since = stamp
        else:
            self.saturated_since = None
        if self.drift[0] > MAX_MISMATCH_MM or self.drift[1] > MAX_MISMATCH_DEG:
            self.pause = "参考点偏移过大，请松 F 重新接合"
        elif self.saturated_since is not None and stamp - self.saturated_since >= 1.5:
            self.pause = "持续饱和，请松 F 重新接合"

    def _request(self, now, command):
        rates = []
        for i, (target, current) in enumerate(zip(self.reference, command)):
            yaw = i == 3
            dead = self.gear.dead_deg if yaw else self.gear.dead_mm
            e = target - current
            if now >= self.until[i] or e * self.sign[i] <= dead:
                rates.append(0.0)
                continue
            # Never allow the smoothed coordinate to command motion beyond the raw target.
            if not yaw:
                lag = self.raw[i] - self.smooth[i]
                if lag * e > 0:
                    e -= math.copysign(min(abs(lag), 0.5 * abs(e)), e)
            gain = self.gear.yaw_gain if yaw else self.gear.xyz_gain
            ff = self.filtered[i] if now - self.stamp < FEEDFORWARD_TTL else 0.0
            rate = gain * e + (0.75 * ff if ff * e > 0 else 0.0)
            rates.append(math.copysign(min(abs(rate), abs(e) / DT), e))
        v = clamp_length(tuple(rates[:3]), self.gear.speed)
        w = max(-self.gear.yaw_speed, min(self.gear.yaw_speed, rates[3]))
        self.requested = math.hypot(*v), abs(w)
        return v, w

    def step(
        self,
        now,
        command,
        yaw_zero,
        workspace,
        *,
        released=False,
        limit=None,
        soft_limits=None,
        confirmed_q=None,
    ):
        command = numbers(command, 4)
        xyz, yaw = command[:3], command[3]
        workspace.check(xyz)
        if not released and not self.pause and not -1e-10 <= now - self.stamp < INPUT_TIMEOUT:
            raise TimeoutError("主臂输入过期")
        m = self.limits
        self.reason = "参考点限幅" if self.saturated_since is not None else ""
        if released or self.pause:
            self.requested = (0.0, 0.0)
            v, w = ZERO, 0.0
        else:
            v, w = self._request(now, command)
        # Pending FIR travel must be reserved before spending any more of the stop budget.
        pending = tuple((2 * a + b) * DT / 3 for a, b in zip(self.last, self.prev))
        reserved = DT * (2 * math.hypot(*self.last[:3]) + math.hypot(*self.prev[:3])) / 3
        cap = min(m.speed, braking_speed(self.remaining[0] - reserved, m.decel))
        angular = min(
            m.yaw_speed,
            braking_speed(
                self.remaining[1] - DT * (2 * abs(self.last[3]) + abs(self.prev[3])) / 3, m.yaw_decel
            ),
        )
        if w:
            angular = min(
                angular, braking_speed(90.0 - math.copysign(1.0, w) * (yaw + pending[3]), m.yaw_decel)
            )
        self.available = cap, angular
        if math.hypot(*v) > cap or abs(w) > angular:
            self.reason = "速度或制动约束"
        v, w = clamp_length(v, cap), max(-angular, min(angular, w))
        rz = yaw_zero + yaw
        proposed = approach(self.last[:3], v, m)
        if limit is not None:
            limited = limit(proposed, m)
            if limited != proposed:
                self.reason = "反馈限速"
                proposed = approach(self.last[:3], limited, m)
        raw = (*proposed, yaw_ramp(self.last[3], w, m))
        # Test the combined post-ramp candidate. A bound on the *desired* vector
        # alone misses J1/J6 cancellation when translation and yaw ramp differently.
        scale = joint_scale(xyz, rz, tuple(u * DT for u in raw), 0.97 * PREDICT_STEP)
        if scale < 1.0:
            self.reason = "关节限速"
            scaled = tuple(u * scale for u in raw)
            if (
                math.dist(scaled[:3], self.last[:3]) > m.decel * DT
                or abs(scaled[3] - self.last[3]) > m.yaw_decel * DT
            ):
                raw = (*approach(self.last[:3], ZERO, m), yaw_ramp(self.last[3], 0.0, m))
            else:
                raw = scaled
        # If there is insufficient room to coast through a turn, brake straight.
        if math.hypot(*raw[:3]) > cap + 1e-9:
            raw = (*approach(self.last[:3], ZERO, m), raw[3])
        speed = math.hypot(*raw[:3])
        # A full stop along the candidate vector includes the two outstanding FIR taps.
        stop = tuple(x + d + u * (DT + speed / (2 * m.decel)) for x, d, u in zip(xyz, pending, raw))
        if any(
            (u < 0 and end < lo + EDGE_MM) or (u > 0 and end > hi - EDGE_MM)
            for u, end, lo, hi in zip(raw, stop, workspace.low, workspace.high)
        ):
            self.pause = self.reason = WORKSPACE_BRAKE
        q = joints(xyz, rz)
        if soft_limits is not None and not self.pause:
            stop_rz = rz + pending[3] + raw[3] * (DT + abs(raw[3]) / (2 * m.yaw_decel))
            q_stop = joints(stop, stop_rz)
            # Controller and local yaw can differ by one turn after crossing ±180°.
            base = numbers(confirmed_q, 6) if confirmed_q is not None else q
            for i, (a, b) in enumerate(zip(q, q_stop)):
                lo, hi = soft_limits[2 * i : 2 * i + 2]
                projected = base[i] + (b - a)
                if (b < a and projected < lo + 4.0) or (b > a and projected > hi - 4.0):
                    self.pause = self.reason = f"J{i + 1} 接近关节软限位"
                    break
        if self.pause:
            raw = (*approach(self.last[:3], ZERO, m), yaw_ramp(self.last[3], 0.0, m))
        velocity = tuple((a + b + c) / 3 for a, b, c in zip(raw, self.last, self.prev))
        step = tuple(x * DT for x in velocity)
        dest = tuple(x + d for x, d in zip(command, step))
        workspace.check(dest[:3])
        if abs(dest[3]) > 90.0 + 1e-8:
            raise ValueError("Rz 制动余量不足")
        after = joints(dest[:3], yaw_zero + dest[3])
        q_rate = tuple((b - a) / DT for a, b in zip(q, after))
        for i, (prev, rate) in enumerate(zip(self.q_rate, q_rate)):
            if abs(rate) * DT > PREDICT_STEP + 1e-9 or abs(rate - prev) > self.q_accel_limit * DT:
                raise ValueError(f"J{i + 1} 预测速度或加速度超限")
        self.q_rate = q_rate
        self.prev, self.last, self.velocity = self.last, raw, velocity
        self.remaining[0] = max(0.0, self.remaining[0] - math.hypot(*step[:3]))
        self.remaining[1] = max(0.0, self.remaining[1] - abs(step[3]))
        return step
