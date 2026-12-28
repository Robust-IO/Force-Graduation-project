"""FR5 V3.9.3 base-frame ServoJ and optional ServoCart. One session follows a changing XYZ velocity and base-frame yaw rate."""
from collections import deque
from contextlib import nullcontext
from dataclasses import dataclass
import http.client
import math
import struct
import threading
from time import monotonic

from internal.fr5 import read_packet
from internal.servo_joint import JointPath, experiment_angle
from internal.feedback_stream import feedback_socket
from internal.motion_stats import xyz_text
from internal.relative_control import call, check_cancel, feedback, preflight
from internal.teleop_feedback import AlignedFeedback

PERIOD = 0.008
SPEED = 25.0            # mm/s
YAW_SPEED = 5.0         # degrees/s, independent of translation speed
YAW_ACCEL = 10.0        # degrees/s²
ACCEL = 50.0            # mm/s²
RELEASE_DECEL = SPEED / 0.1  # retain a 100 ms command ramp on release
YAW_DECEL = YAW_SPEED / .1
FEEDBACK_TIMEOUT = 0.05
INPUT_TIMEOUT = 0.1
TRACK_LIMIT = 0.6     # mm beyond measured forward progress
PATH_LIMIT = 0.2      # mm from recent sampled target segments
PATH_WINDOW = 0.20    # seconds
LEAD_BUDGET = 0.55
PROGRESS_WINDOW = 0.12  # seconds of actual TCP feedback
MAX_LAG_ALLOWANCE = SPEED * 0.1  # at most 2.5 mm, never applied to overshoot
FINAL_TOL = 0.15      # mm
SETTLE_TIME = 0.1     # s of idle feedback with little TCP motion
SETTLE_RANGE = 0.015  # mm per axis


@dataclass(frozen=True)
class MotionLimits:
    """Per-input operating limits, bounded independently of feedback tolerances."""
    ceilings = (SPEED, YAW_SPEED, ACCEL, YAW_ACCEL, RELEASE_DECEL, YAW_DECEL)
    speed: float
    yaw_speed: float
    accel: float
    yaw_accel: float
    decel: float
    yaw_decel: float

    def __post_init__(self):
        names = ("speed", "yaw_speed", "accel", "yaw_accel", "decel", "yaw_decel")
        for name, ceiling in zip(names, self.ceilings, strict=True):
            value = getattr(self, name)
            if type(value) not in (float, int) or not 0 < value <= ceiling:
                raise ValueError(f"{name} 必须在 (0, {ceiling}] 内")


SERVO_LIMITS = MotionLimits(SPEED, YAW_SPEED, ACCEL, YAW_ACCEL, RELEASE_DECEL, YAW_DECEL)


class Hold:
    """The input owner renews the lease while the direction is still current."""
    def __init__(self):
        self.cancel = threading.Event()
        self.released = False
        self.renew()

    def renew(self):
        self.expires = monotonic() + INPUT_TIMEOUT

    def check(self):
        check_cancel(self.cancel)
        if not self.released and monotonic() >= self.expires:
            raise TimeoutError("输入心跳超时")


ZERO = (0., 0., 0.)
SWITCH_GRACE = 0.08  # seconds at zero velocity for back-to-back key events


def clamp_length(vector, maximum):
    length = math.hypot(*vector)
    if length <= maximum:
        return vector
    return tuple(x * (maximum / length) for x in vector)


class VelocityInput(Hold):
    """Latest base-frame XYZ (mm/s) and Rz rate (degrees/s). Refresh from the input owner, never queue commands."""
    path_limit_mm = PATH_LIMIT

    def __init__(self, limits=SERVO_LIMITS):
        super().__init__()
        self.limits = limits
        self.velocity = ZERO
        self.yaw_rate = 0.
        self.lock = threading.Lock()

    def update(self, vx, vy, vz, wz=0., *, released=False):
        values = (vx, vy, vz)
        try:
            valid = (all(type(x) in (float, int) for x in (*values, wz))
                     and math.isfinite(math.hypot(*values)) and math.isfinite(wz))
        except OverflowError:
            valid = False
        if not valid or type(released) is not bool or (released and any((*values, wz))):
            self.cancel.set()
            raise ValueError("XYZ 或 Rz 速度无效或松键时速度非零")
        with self.lock:
            if not self.released and monotonic() >= self.expires:
                self.cancel.set()
                return
            self.velocity = clamp_length(values, self.limits.speed)
            self.yaw_rate = max(-self.limits.yaw_speed, min(self.limits.yaw_speed, wz))
            self.released = released
            self.renew()

    def snapshot(self):
        with self.lock:
            self.check()
            if self.released:
                return ZERO, 0., True
            return self.velocity, self.yaw_rate, False


def ramp(current, desired, limits=SERVO_LIMITS):
    # Brake each reversing component to zero before accelerating in the other direction.
    slower = tuple(0. if x*y <= 0 else math.copysign(min(abs(x), abs(y)), x)
                   for x, y in zip(current, desired))
    braking = tuple(b - x for b, x in zip(slower, current))
    rising = clamp_length(tuple(y - b if x*y >= 0 else 0.
                                for x, y, b in zip(current, desired, slower)), limits.accel * PERIOD)
    change = clamp_length(tuple(a + b for a, b in zip(rising, braking)), limits.decel * PERIOD)
    return clamp_length(tuple(x + d for x, d in zip(current, change)), limits.speed)


def yaw_ramp(current, desired, limits=SERVO_LIMITS):
    desired = max(-limits.yaw_speed, min(limits.yaw_speed, desired))
    if current * desired < 0:
        desired = 0.
    rate = limits.yaw_accel if abs(desired) > abs(current) else limits.yaw_decel
    return current + max(-rate * PERIOD, min(rate * PERIOD, desired - current))


def braking_speed(room, decel, *, tolerance=1e-6):
    """Reserve one tick plus a constant-deceleration stop in command space."""
    if room <= tolerance:
        return 0.
    tick = decel * PERIOD
    return math.sqrt(tick*tick + 2*decel*room) - tick


def experimental_yaw_rate(current, desired, angle, limits):
    remaining = max(0., 90. - math.copysign(1., desired)*angle)
    desired = math.copysign(min(abs(desired), braking_speed(remaining, limits.yaw_decel, tolerance=0.)), desired)
    rate = yaw_ramp(current, desired, limits)
    remaining = max(0., 90. - math.copysign(1., rate)*angle)
    return math.copysign(min(abs(rate), remaining/PERIOD), rate)


def stream_velocity(hold, send, monitor=None, *, angle_stats=None, constrain=None):
    velocity = ZERO
    yaw_rate = 0.

    def next_step():
        nonlocal velocity, yaw_rate
        desired, wz, released = hold.snapshot()
        limits = hold.limits
        requested = ramp(velocity, desired, limits)
        if monitor is not None:
            limited = monitor.limit(requested, limits)
            if limited != requested:
                requested = ramp(velocity, limited, limits)
        velocity = requested
        if angle_stats is not None:
            angle = angle_stats.start_angle + angle_stats.target_yaw
            yaw_rate = experimental_yaw_rate(yaw_rate, wz, angle, limits)
        else:
            yaw_rate = yaw_ramp(yaw_rate, wz, limits)
        step = tuple(v * PERIOD for v in (*velocity, yaw_rate))
        if constrain is not None:
            step = constrain(step)
            # Ramp from the constrained motion, including when braking after release.
            velocity = tuple(d / PERIOD for d in step[:3])
            yaw_rate = step[3] / PERIOD
        return step, released and math.hypot(*velocity) < 1e-9 and abs(yaw_rate) < 1e-9

    run_ticks(hold, send, next_step)


def run_ticks(hold, send, next_step):
    """Shared deadline and transport cadence. The producer owns trajectory generation."""
    due = monotonic()
    stopped_at = None
    while True:
        hold.cancel.wait(max(0., due - monotonic()))
        now = monotonic()
        if now - due > 2 * PERIOD:
            raise TimeoutError("伺服周期严重超时")
        step, stopped = next_step()
        if stopped:
            if stopped_at is None:
                stopped_at = now
            if now - stopped_at >= SWITCH_GRACE:
                return
        else:
            stopped_at = None
        send(step)
        due += PERIOD
        if due < now + 0.9 * PERIOD:
            due = now + PERIOD


def tracking_gap(target, actual, progress):
    # Only progress on the matching axis and in the error direction offsets lag.
    error = tuple(t - x for t, x in zip(target, actual))
    covered = tuple(math.copysign(min(abs(e), abs(p)), e) if e*p > 0 else 0.
                    for e, p in zip(error, progress))
    return math.dist(error, covered)


def path_error(actual, path):
    """Distance to the nearest recent commanded segment, including corners."""
    start = next(path)
    best = math.dist(actual, start)
    for end in path:
        segment = tuple(b - a for a, b in zip(start, end))
        squared = sum(v*v for v in segment)
        if squared:
            fraction = sum((x-a)*v for x, a, v in zip(actual, start, segment)) / squared
            t = min(1., max(0., fraction))
            best = min(best, math.dist(actual, tuple(a + t*v for a, v in zip(start, segment))))
        start = end
    return best


def feedback_limit(desired, limits, target, sample):
    """Same progress-based lead guard for the execution loop and delayed replay."""
    actual, progress, travel = sample
    gap = tracking_gap(target, actual, progress)
    movement = math.hypot(*progress)
    blocked = gap >= 0.45 and movement < 0.01
    if gap >= LEAD_BUDGET or blocked:
        reason = "几乎无进展 (≥0.45 mm 且进展 <0.01 mm)" if blocked else f"指令领先超限 (≥{LEAD_BUDGET} mm)"
        message = f"伺服跟踪越界 · {reason} · 剩余 {gap:.4f} mm，近期进展 {movement:.4f} mm"
        raise RuntimeError(message)
    # The 2.5 mm error credit stays capped. Only measured forward speed can
    # support a faster request, never lateral travel or the pre-reversal speed.
    speed = math.hypot(*desired)
    if limits.speed > SPEED and speed > SPEED:
        forward = sum(x*v for x, v in zip(travel, desired)) / speed
        movement = max(movement, min(forward, limits.speed * PROGRESS_WINDOW))
    limit = movement / PROGRESS_WINDOW + math.sqrt(2 * ACCEL * (LEAD_BUDGET - gap))
    limit *= min(1., (LEAD_BUDGET - gap) / 0.35)
    return clamp_length(desired, limit)


class Monitor:
    """Read 100 Hz feedback independently of the command loop and latch faults."""
    def __init__(self, stream, stats, on_packet=None, trace=None, *, path_limit_mm=PATH_LIMIT, aligned=False):
        if type(path_limit_mm) not in (float, int) or not 0 < path_limit_mm <= 1.:
            raise ValueError("路径偏离阈值须在 (0, 1] mm 内")
        self.path_limit_mm = path_limit_mm
        self.on_packet = on_packet
        self.trace = trace
        self.confirmed = (0, ZERO, 0.)
        self.stream, self.stats = stream, stats
        self.sample = ZERO, ZERO, ZERO
        self.start, self.count = preflight(stream, base_pose=True)
        self.joints = None
        self.joint_path = None
        self.last = monotonic()
        self.alignment = AlignedFeedback(self.last) if aligned else None
        self.feedback_rates = (0., 0.)
        self.error = None
        self.finished = threading.Event()
        self.still = threading.Event()
        self.ended = None
        self.reader = threading.Thread(target=self.read)

    def read(self):
        stable = deque()
        history = deque([(self.last, ZERO, 0.)])
        path = deque([(self.last, ZERO)])
        previous = ZERO
        try:
            while not self.finished.is_set():
                packet = read_packet(self.stream)
                now = monotonic()
                if packet[2] == self.count or now - self.last > FEEDBACK_TIMEOUT:
                    raise TimeoutError("伺服反馈未更新")
                self.count = packet[2]
                pose, idle = feedback(packet, moving=True)
                if struct.unpack_from("<ii", packet, 432) != (0, 0):
                    raise RuntimeError("伺服中工具或工件坐标系变化")
                wrench = self.on_packet(packet) if self.on_packet else None
                self.joints = struct.unpack_from("<6d", packet, 16)
                if self.joint_path:
                    try:
                        self.joint_path.check_joints(self.joints)
                    except (RuntimeError, ValueError):
                        if self.trace is not None:
                            self.trace.add("joint_trip", now, seq=self.confirmed[0], frame=self.count,
                                           **{f"actual_j{i}": q for i, q in enumerate(self.joints, 1)})
                        raise
                diff = tuple(pose[i] - self.start[i] for i in range(3))
                seq, target, expected = self.confirmed
                # Unwrap feedback around the commanded angle, never wrap a wire target.
                yaw = expected + ((pose[5] - self.start[5] - expected + 180) % 360 - 180)
                history.append((now, diff, yaw))
                while history[0][0] < now - PROGRESS_WINDOW:
                    history.popleft()
                travel = tuple(x-y for x,y in zip(diff, history[0][1]))
                progress = clamp_length(travel, MAX_LAG_ALLOWANCE)
                yaw_progress = clamp_length((yaw - history[0][2],), YAW_SPEED * .1)
                yaw_gap = tracking_gap((expected,), (yaw,), yaw_progress)
                path.append((now, target))
                while len(path) > 2 and path[1][0] < now - PATH_WINDOW:
                    path.popleft()
                error = math.dist(diff, target)
                gap = tracking_gap(target, diff, progress)
                rx, ry = ((pose[i] - self.start[i] + 180) % 360 - 180 for i in (3, 4))
                deviation = path_error(diff, (v for _, v in reversed(path)))
                self.stats.peak_error = max(self.stats.peak_error, error)
                self.stats.actual_yaw = yaw
                dt_ms = (now - self.last) * 1000
                aligned_fields, aligned_reasons = (self.alignment.observe(now, diff, yaw)
                                                   if self.alignment else ({}, []))
                if self.trace is not None:
                    self.trace.add("feedback", now, frame=self.count, seq=seq, dt_ms=dt_ms,
                                   actual=diff, actual_rz=yaw, cmd=target, cmd_rz=expected,
                                   error_mm=error, gap_mm=gap, path_mm=deviation, path_limit_mm=self.path_limit_mm,
                                   rx_deg=rx, ry_deg=ry, rz_error_deg=yaw-expected,
                                   rz_gap_deg=yaw_gap, wrench_delta=wrench,
                                   **aligned_fields,
                                   **{f"actual_j{i}": q for i, q in enumerate(self.joints, 1)})
                reasons = aligned_reasons
                if yaw_gap > .3:
                    reasons.append("Rz 跟踪越界 (>0.3°)")
                if gap > TRACK_LIMIT:
                    reasons.append(f"XYZ 剩余误差 (>{TRACK_LIMIT} mm)")
                if error > self.path_limit_mm and deviation > self.path_limit_mm + 1e-9:
                    reasons.append(f"XYZ 路径偏离 (>{self.path_limit_mm:g} mm)")
                if abs(rx) > .3:
                    reasons.append("Rx 偏移 (>0.3°)")
                if abs(ry) > .3:
                    reasons.append("Ry 偏移 (>0.3°)")
                if reasons:
                    raise RuntimeError(
                        f"伺服跟踪越界 · {'、'.join(reasons)} · 帧 {self.count}，指令 #{seq}，间隔 {dt_ms:.2f} ms"
                        f" · 实际 {xyz_text(diff)}，目标 {xyz_text(target)}"
                        f" · 瞬时 {error:.4f} mm，剩余 {gap:.4f} mm，路径偏离 {deviation:.4f} mm"
                        f" · Rx {rx:+.4f}°，Ry {ry:+.4f}°，Rz 目标变化 {expected:+.4f}°，"
                        f"实际 {yaw:+.4f}°，偏差 {yaw-expected:+.4f}°，剩余 {yaw_gap:.4f}°")
                if now - self.last >= 0.005:
                    self.stats.speeds.append(math.dist(diff, previous) / (now - self.last))
                if self.alignment and now > history[0][0]:
                    span = now-history[0][0]
                    self.feedback_rates = math.hypot(*travel)/span, (yaw-history[0][2])/span
                self.sample = diff, progress, travel
                previous = self.stats.actual_xyz = diff
                self.last = now
                if self.ended is not None and now > self.ended:
                    # FR5 can flag idle while measured TCP position is still settling.
                    if not idle or error > FINAL_TOL or abs(yaw - expected) > .05:
                        stable.clear()
                        continue
                    stable.append((now, (*diff, yaw)))
                    while len(stable) > 1 and now - stable[1][0] >= SETTLE_TIME:
                        stable.popleft()
                    if now - stable[0][0] >= SETTLE_TIME and all(
                            max(axis) - min(axis) <= SETTLE_RANGE
                            for axis in zip(*(xyz for _, xyz in stable))):
                        self.stats.stopped = now
                        self.still.set()
                        return
        except Exception as exc:
            if self.trace is not None:
                self.trace.fault(str(exc))
            self.error = exc
            self.still.set()

    def limit(self, desired, limits=SERVO_LIMITS):
        self.check()
        try:
            limited = feedback_limit(desired, limits, self.stats.target_xyz, self.sample)
        except RuntimeError as exc:
            if self.trace is not None:
                self.trace.fault(str(exc))
            raise
        if limited != desired:
            self.stats.limited += 1
        return limited

    def check(self):
        if self.error:
            raise self.error
        if monotonic() - self.last > FEEDBACK_TIMEOUT:
            raise TimeoutError("伺服反馈超时")


def servo_velocity(ip, hold, stats, *, joint=True, on_packet=None, active=None, trace=None,
                   check_start=None, constrain=None, trajectory=None):
    """Run one Cartesian or joint servo session. The producer updates a VelocityInput concurrently."""
    if not isinstance(hold, VelocityInput):
        raise TypeError("伺服需要 VelocityInput")
    if stats.count or stats.target_xyz != ZERO or stats.target_yaw:
        raise ValueError("每段伺服会话需独立的 MotionStats")
    hold.check()
    began = monotonic()
    with feedback_socket(ip) as sock, sock.makefile("rb") as stream:
        sock.settimeout(FEEDBACK_TIMEOUT)
        monitor = Monitor(stream, stats, on_packet, trace, path_limit_mm=hold.path_limit_mm,
                          aligned=getattr(hold, "stage", None) == "adaptive")
        stats.checks.append(monotonic() - began)
        hold.check()
        if hold.released:
            return "松键早于启动，未发送运动指令"
        conn = http.client.HTTPConnection(ip, 20003, timeout=0.1)

        def guard():
            monitor.check()
            hold.check()

        def send(step):
            guard()
            # Anchor every target to the same measured pose, independent of dropped setpoints.
            target = list(monitor.start)
            offset = tuple(a+b for a,b in zip(stats.target_xyz, step[:3]))
            path = monitor.joint_path
            target[5] += stats.target_yaw + step[3]
            limits = hold.limits
            if (not path and not -180 <= target[5] <= 180) or abs(step[3]) > limits.yaw_speed * PERIOD + 1e-10:
                raise ValueError("Rz 将越过 ±180° 表示边界或单周期转角超限，终止伺服")
            if not all(map(math.isfinite, offset)) or math.hypot(*step[:3]) > limits.speed * PERIOD + 1e-10:
                raise ValueError("伺服目标或单周期位移异常")
            for i in range(3):
                target[i] += offset[i]
            if path:
                issued, elapsed = path.send(target, PERIOD, guard)
                stats.kinematics.append(elapsed)
                stats.ik.append(path.timing["ik_ms"] / 1000)
                stats.fk.append(path.timing["fk_ms"] / 1000)
            else:
                issued = monotonic()
                call(conn, "ServoCart", 0, target, [1.] * 6, [0.] * 4, 0., 0., PERIOD, 0., 0.)
            stats.sent(issued, step)
            confirmed_at = monotonic()
            if monitor.alignment is not None:
                monitor.alignment.record_command(confirmed_at, stats.target_xyz, stats.target_yaw)
            # Publish all three values together so a feedback frame cannot mix two commands.
            monitor.confirmed = stats.count, stats.target_xyz, stats.target_yaw
            if trace is not None:
                trace.add("command", confirmed_at, seq=stats.count, issued_s=issued,
                          cmd=stats.target_xyz, cmd_rz=stats.target_yaw,
                          **({f"cmd_j{i}": q for i, q in enumerate(path.q, 1)} if path else {}))

        monitor.reader.start()
        try:
            if joint:
                while monitor.joints is None:
                    monitor.check()
                    hold.check()
                    monitor.finished.wait(.001)
                stats.start_angle = experiment_angle(monitor.start)
                if check_start is not None:
                    check_start(monitor.start, monitor.joints)
                monitor.joint_path = JointPath(conn, monitor.start, monitor.joints, trace=trace)
                if hold.released:
                    return "松键早于启动，未发送运动指令"
            monitor.check()
            hold.check()
            try:
                call(conn, "ServoMoveStart")
                try:
                    with active(monitor) if active else nullcontext():
                        if trajectory is None:
                            stream_velocity(hold, send, monitor, angle_stats=stats if joint else None, constrain=constrain)
                        else:
                            run_ticks(hold, send, trajectory)
                except InterruptedError:
                    if not hold.cancel.is_set():
                        raise
                monitor.check()
            except BaseException:
                conn.close()
                raise
            finally:
                # Even a lost start reply may mean the controller entered servo mode.
                try:
                    call(conn, "ServoMoveEnd")
                except Exception as exc:
                    raise RuntimeError(f"无法确认伺服结束，请立即检查设备！{exc}") from exc
            monitor.ended = monotonic()
            if not monitor.still.wait(1):
                raise TimeoutError(f"伺服结束后未确认收敛，目标 {xyz_text(stats.target_xyz)}，"
                                   f"反馈 {xyz_text(stats.actual_xyz)}，Rz 目标变化 {stats.target_yaw:+.3f}°，"
                                   f"实际变化 {stats.actual_yaw:+.3f}°")
            monitor.check()
            reason = "已取消并确认静止" if hold.cancel.is_set() else "松键"
            return f"{reason} · 实测 {xyz_text(stats.actual_xyz)} · ΔRz {stats.actual_yaw:+.3f}°"
        finally:
            monitor.finished.set()
            conn.close()
            monitor.reader.join()
