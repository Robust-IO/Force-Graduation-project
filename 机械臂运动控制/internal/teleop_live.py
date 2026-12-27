"""One clutch engagement. The GTK thread publishes fresh mapped positions."""
from contextlib import contextmanager, nullcontext
import math
import threading
from time import monotonic

from internal import gripper, teleop_grip
from internal.fr5 import IP, decode
from internal.motion_stats import MotionStats
from internal.relative_control import ready_gripper
from internal.servo_control import INPUT_TIMEOUT, SPEED, YAW_SPEED, VelocityInput, ZERO, clamp_length, servo_velocity


class Session(VelocityInput):
    def __init__(self, sample, arm_only):
        super().__init__()
        self.arm_only = arm_only
        self.stats = MotionStats(monotonic())
        self.latest = sample
        self.monitor = None
        self.started_at = None
        self.initial_force = None
        self.goal = None
        self.grip_state = None
        self.pickup = None
        self.trigger_moved = False
        self.grip_stop = threading.Event()
        self.grip_thread = None
        self.grip_error = None
        self.last_grip = None

    def check(self):
        super().check()
        if not self.released and monotonic() - self.latest.stamp >= INPUT_TIMEOUT:
            raise TimeoutError("主臂输入过期")
        if not self.grip_stop.is_set() and self.last_grip is not None and monotonic() - self.last_grip > .25:
            raise TimeoutError("夹爪反馈超时")

    def stop(self, *, abort=False):
        self.grip_stop.set()
        if abort:
            self.cancel.set()
        with self.lock:
            self.released = True
            self.stats.released = monotonic()
            self.goal = None

    def check_force(self, packet):
        _, (_, _, raw, _), active = decode(packet)
        if not active or not any(raw):
            raise RuntimeError("力传感器未激活或读数无效")
        if self.initial_force is None:
            self.initial_force = raw
        if (math.dist(raw[:3], self.initial_force[:3]) > 4 or
                math.dist(raw[3:], self.initial_force[3:]) > .4):
            raise RuntimeError(f"力或力矩相对接合时变化过大 {raw}")

    def command(self):
        return (tuple(x + d for x, d in zip(self.monitor.start[:3], self.stats.target_xyz)),
                self.stats.start_angle + self.stats.target_yaw)

    def feed(self, sample, mapping):
        """Consume a new measurement only. The operator may move during preflight."""
        if self.released or self.cancel.is_set() or self.grip_stop.is_set():
            return
        self.check()
        if not 0 <= sample.opening <= 1 or not all(math.isfinite(x) for x in (*sample.xyz, *sample.degrees, sample.stamp)):
            raise ValueError("主臂样本无效")
        dt = sample.stamp - self.latest.stamp
        if not 0 < dt < INPUT_TIMEOUT or not 0 <= monotonic() - sample.stamp < INPUT_TIMEOUT:
            raise TimeoutError("主臂时间戳异常或断流")
        if (math.dist(sample.xyz, self.latest.xyz) > 5 + 1500 * dt
                or abs(sample.degrees[4] - self.latest.degrees[4]) > 3 + 720 * dt
                or abs(sample.opening - self.latest.opening) > .1 + 10 * dt):
            raise ValueError("主臂位姿或扳机跳变，请重新接合")
        self.latest = sample
        self.expires = sample.stamp + INPUT_TIMEOUT
        if self.started_at is None or sample.stamp <= self.started_at:
            return
        xyz, yaw = self.command()
        if mapping.anchor is None:
            mapping.xyz, mapping.yaw = xyz, yaw
            if self.grip_state:
                mapping.opening_mm = self.grip_state.opening
            mapping.engage(sample)
        else:
            mapping.update(sample)
            mapping.bound(xyz, yaw)
        self.publish(mapping)

    def publish(self, mapping):
        opening = None
        if not self.arm_only and mapping.grip_linked:
            # Picking up within 1 mm must not move the jaws until the trigger changes.
            if self.pickup is None:
                self.pickup = self.latest.opening
            if self.trigger_moved or abs(self.latest.opening - self.pickup) >= .01:
                self.trigger_moved = True
                opening = mapping.opening_mm
        self.goal = mapping.xyz, mapping.yaw, mapping.scale, opening

    def toggle(self, mapping):
        if mapping.anchor is None or self.released or self.cancel.is_set():
            return
        mapping.xyz, mapping.yaw = self.command()
        mapping.rebase(self.latest)
        mapping.scale = 1. if mapping.scale == .2 else .2
        self.publish(mapping)

    def snapshot(self):
        with self.lock:
            self.check()
            goal = self.goal
            if self.released or goal is None:
                return ZERO, 0., self.released
            xyz, yaw, scale, _ = goal
            command, angle = self.command()
            error = tuple(x - c for x, c in zip(xyz, command))
            # Proportional tracking of the most recent bounded position, never integrate stale samples.
            v = ZERO if math.hypot(*error) <= .04 else clamp_length(tuple(10*e for e in error), SPEED*scale)
            wz = 0. if abs(yaw-angle) <= .04 else max(-YAW_SPEED*scale, min(YAW_SPEED*scale, 10*(yaw-angle)))
            return v, wz, False

    def report(self, state):
        self.grip_state = state
        self.last_grip = monotonic()

    def grip_worker(self):
        def target():
            goal = self.goal
            return goal[3] if goal is not None and self.stats.count else None

        def guard():
            if not self.grip_stop.is_set():
                self.monitor.check()
                self.check()

        try:
            teleop_grip.follow(self.port, target, guard, self.grip_stop, self.report)
        except Exception as exc:
            self.grip_error = exc
            self.cancel.set()
            self.grip_stop.set()

    @contextmanager
    def active(self, monitor):
        self.monitor = monitor
        try:
            if not self.released:
                self.check()
                if not self.arm_only:
                    self.grip_thread = threading.Thread(target=self.grip_worker)
                    self.grip_thread.start()
                self.started_at = monotonic()
            yield
        finally:
            self.grip_stop.set()

    def run(self):
        self.check()
        if self.released:
            return "已脱离，未启动"
        with nullcontext() if self.arm_only else gripper.connect() as port:
            self.port = port
            if not self.arm_only:
                self.report(ready_gripper(port))
            try:
                result = servo_velocity(IP, self, self.stats, joint=True,
                                        on_packet=self.check_force, active=self.active)
            finally:
                self.grip_stop.set()
                if self.grip_thread:
                    self.grip_thread.join()
            if self.grip_error:
                raise RuntimeError(f"夹爪联锁停止：{self.grip_error}") from self.grip_error
            return result
