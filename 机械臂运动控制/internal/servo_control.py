"""FR5 V3.9.3 base-frame ServoJ and optional ServoCart. One session follows a changing XYZ velocity and base-frame yaw rate."""
from collections import deque
from contextlib import nullcontext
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

PERIOD = 0.008
SPEED = 25.0            # mm/s
YAW_SPEED = 5.0         # degrees/s, independent of translation speed
YAW_ACCEL = 10.0        # degrees/s²
ACCEL = 50.0            # mm/s²
RELEASE_DECEL = SPEED / 0.1  # retain a 100 ms command ramp on release
FEEDBACK_TIMEOUT = 0.05
INPUT_TIMEOUT = 0.1
TRACK_LIMIT = 0.6     # mm beyond measured forward progress
LEAD_BUDGET = 0.55
PROGRESS_WINDOW = 0.12  # seconds of actual TCP feedback
MAX_LAG_ALLOWANCE = SPEED * 0.1  # at most 2.5 mm, never applied to overshoot
FINAL_TOL = 0.15      # mm
SETTLE_TIME = 0.1     # s of idle feedback with little TCP motion
SETTLE_RANGE = 0.015  # mm per axis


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
    def __init__(self):
        super().__init__()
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
            self.velocity = clamp_length(values, SPEED)
            self.yaw_rate = max(-YAW_SPEED, min(YAW_SPEED, wz))
            self.released = released
            self.renew()

    def snapshot(self):
        with self.lock:
            self.check()
            if self.released:
                return ZERO, 0., True
            return self.velocity, self.yaw_rate, False


def ramp(current, desired):
    # Brake each reversing component to zero before accelerating in the other direction.
    slower = tuple(0. if x*y <= 0 else math.copysign(min(abs(x), abs(y)), x)
                   for x, y in zip(current, desired))
    braking = tuple(b - x for b, x in zip(slower, current))
    rising = clamp_length(tuple(y - b if x*y >= 0 else 0.
                                for x, y, b in zip(current, desired, slower)), ACCEL * PERIOD)
    change = clamp_length(tuple(a + b for a, b in zip(rising, braking)), RELEASE_DECEL * PERIOD)
    return clamp_length(tuple(x + d for x, d in zip(current, change)), SPEED)


def yaw_ramp(current, desired):
    if current * desired < 0:
        desired = 0.
    rate = YAW_ACCEL if abs(desired) > abs(current) else YAW_SPEED / .1
    return current + max(-rate * PERIOD, min(rate * PERIOD, desired - current))


def stream_velocity(hold, send, monitor=None, *, angle_stats=None):
    velocity = ZERO
    yaw_rate = 0.
    due = monotonic()
    stopped_at = None
    while True:
        hold.cancel.wait(max(0., due - monotonic()))
        desired, wz, released = hold.snapshot()
        now = monotonic()
        if now - due > 2 * PERIOD:
            raise TimeoutError("伺服周期严重超时")
        requested = ramp(velocity, desired)
        if monitor is not None:
            limited = monitor.limit(requested)
            if limited != requested:
                requested = ramp(velocity, limited)
        velocity = requested
        if angle_stats is not None:
            angle = angle_stats.start_angle + angle_stats.target_yaw
            remaining = max(0., 90. - math.copysign(1., wz)*angle)
            wz = math.copysign(min(abs(wz), math.sqrt(2 * (YAW_SPEED/.1) * remaining)), wz)
        yaw_rate = yaw_ramp(yaw_rate, wz)
        if angle_stats is not None:
            # Clamp the last increment without accumulating out-of-range targets.
            remaining = max(0., 90. - math.copysign(1., yaw_rate)*angle)
            yaw_rate = math.copysign(min(abs(yaw_rate), remaining/PERIOD), yaw_rate)
        if released and math.hypot(*velocity) < 1e-9 and abs(yaw_rate) < 1e-9:
            if stopped_at is None:
                stopped_at = now
            if now - stopped_at >= SWITCH_GRACE:
                return
        else:
            stopped_at = None
        send(tuple(v * PERIOD for v in (*velocity, yaw_rate)))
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


class Monitor:
    """Read 100 Hz feedback independently of the command loop and latch faults."""
    def __init__(self, stream, stats, on_packet=None):
        self.on_packet = on_packet
        self.stream, self.stats = stream, stats
        self.sample = ZERO, ZERO
        self.start, self.count = preflight(stream, base_pose=True)
        self.joints = None
        self.joint_path = None
        self.last = monotonic()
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
                if self.on_packet:
                    self.on_packet(packet)
                self.joints = struct.unpack_from("<6d", packet, 16)
                if self.joint_path:
                    self.joint_path.check_joints(self.joints)
                diff = tuple(pose[i] - self.start[i] for i in range(3))
                target = self.stats.target_xyz
                # Unwrap feedback around the commanded angle, never wrap a wire target.
                expected = self.stats.target_yaw
                yaw = expected + ((pose[5] - self.start[5] - expected + 180) % 360 - 180)
                history.append((now, diff, yaw))
                while history[0][0] < now - PROGRESS_WINDOW:
                    history.popleft()
                progress = clamp_length(tuple(x-y for x,y in zip(diff, history[0][1])), MAX_LAG_ALLOWANCE)
                yaw_progress = clamp_length((yaw - history[0][2],), YAW_SPEED * .1)
                yaw_gap = tracking_gap((expected,), (yaw,), yaw_progress)
                if yaw_gap > .3:
                    raise RuntimeError(f"Rz 跟踪越界，目标变化 {expected:+.3f}°，实际 {yaw:+.3f}°")
                self.stats.actual_yaw = yaw
                path.append((now, target))
                while len(path) > 2 and path[1][0] < now - 0.20:
                    path.popleft()
                error = math.dist(diff, target)
                self.stats.peak_error = max(self.stats.peak_error, error)
                if (tracking_gap(target, diff, progress) > TRACK_LIMIT
                        or (error > 0.2 and path_error(diff, (v for _,v in reversed(path))) > 0.2 + 1e-9)
                        or any(abs((pose[i] - self.start[i] + 180) % 360 - 180) > 0.3 for i in (3, 4))):
                    raise RuntimeError(f"伺服跟踪越界，实际 {xyz_text(diff)}，目标 {xyz_text(target)}")
                if now - self.last >= 0.005:
                    self.stats.speeds.append(math.dist(diff, previous) / (now - self.last))
                self.sample = diff, progress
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
            self.error = exc
            self.still.set()

    def limit(self, desired):
        self.check()
        actual, progress = self.sample
        gap = tracking_gap(self.stats.target_xyz, actual, progress)
        movement = math.hypot(*progress)
        if gap >= LEAD_BUDGET or (gap >= 0.45 and movement < 0.01):
            raise RuntimeError(f"伺服跟踪越界，扣除近期进展后仍相差 {gap:.3f} mm")
        limit = movement / PROGRESS_WINDOW + math.sqrt(2 * ACCEL * (LEAD_BUDGET - gap))
        limit *= min(1., (LEAD_BUDGET - gap) / 0.35)
        if limit < math.hypot(*desired):
            self.stats.limited += 1
        return clamp_length(desired, limit)

    def check(self):
        if self.error:
            raise self.error
        if monotonic() - self.last > FEEDBACK_TIMEOUT:
            raise TimeoutError("伺服反馈超时")


def servo_velocity(ip, hold, stats, *, joint=True, on_packet=None, active=None):
    """Run one Cartesian or joint servo session. The producer updates a VelocityInput concurrently."""
    if not isinstance(hold, VelocityInput):
        raise TypeError("伺服需要 VelocityInput")
    if stats.count or stats.target_xyz != ZERO or stats.target_yaw:
        raise ValueError("每段伺服会话需独立的 MotionStats")
    hold.check()
    began = monotonic()
    with feedback_socket(ip) as sock, sock.makefile("rb") as stream:
        sock.settimeout(FEEDBACK_TIMEOUT)
        monitor = Monitor(stream, stats, on_packet)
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
            if (not path and not -180 <= target[5] <= 180) or abs(step[3]) > YAW_SPEED * PERIOD + 1e-10:
                raise ValueError("Rz 将越过 ±180° 表示边界或单周期转角超限，终止伺服")
            if not all(map(math.isfinite, offset)) or math.hypot(*step[:3]) > SPEED * PERIOD + 1e-10:
                raise ValueError("伺服目标或单周期位移异常")
            for i in range(3):
                target[i] += offset[i]
            if path:
                issued, elapsed = path.send(target, PERIOD, guard)
                stats.kinematics.append(elapsed)
            else:
                issued = monotonic()
                call(conn, "ServoCart", 0, target, [1.] * 6, [0.] * 4, 0., 0., PERIOD, 0., 0.)
            stats.sent(issued, step)

        monitor.reader.start()
        try:
            if joint:
                while monitor.joints is None:
                    monitor.check()
                    hold.check()
                    monitor.finished.wait(.001)
                stats.start_angle = experiment_angle(monitor.start)
                monitor.joint_path = JointPath(conn, monitor.start, monitor.joints)
                if hold.released:
                    return "松键早于启动，未发送运动指令"
            monitor.check()
            hold.check()
            try:
                call(conn, "ServoMoveStart")
                try:
                    with active(monitor) if active else nullcontext():
                        stream_velocity(hold, send, monitor, angle_stats=stats if joint else None)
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
