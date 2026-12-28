"""One clutch engagement. The GTK thread publishes fresh mapped positions."""
from contextlib import contextmanager, nullcontext
import math
import threading
from time import monotonic

from internal import gripper, teleop_grip
from internal.fr5 import IP, decode
from internal.motion_stats import MotionStats
from internal.relative_control import ready_gripper
from internal.servo_control import INPUT_TIMEOUT, PERIOD, VelocityInput, ZERO, servo_velocity
from internal.teleop_adaptive import Adaptive, REST
from internal.teleop_mapping import SO101_LIMITS
from internal.teleop_limits import WORKSPACE_BRAKE, limit_step, workspace_from_args
from internal.teleop_follow import Follower, MAX_MISMATCH_MM, MAX_MISMATCH_DEG
from internal.teleop_trace import Trace


class Session(VelocityInput):
    path_limit_mm = 1.

    def __init__(self, sample, arm_only, *, full_trace=False, workspace=None, stage="baseline"):
        super().__init__(SO101_LIMITS)
        self.workspace = workspace if workspace is not None else workspace_from_args(None, stage)
        self.stage = stage
        self.limit_reason = ""
        self.previous_step = (*ZERO, 0.)
        self.arm_only = arm_only
        self.stats = MotionStats(monotonic())
        self.trace = Trace(full=full_trace)
        self.latest = sample
        self.monitor = None
        self.started_at = None
        self.initial_force = None
        self.follower = self.grip_goal = None
        self.pause_reason = None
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
            self.grip_goal = None
            if self.stage != "adaptive":
                self.follower = None

    def check_force(self, packet):
        _, (_, pose, raw, _), active = decode(packet)
        self.workspace.check(pose[:3])
        if not active or not any(raw):
            raise RuntimeError("力传感器未激活或读数无效")
        if self.initial_force is None:
            self.initial_force = raw
        delta = tuple(a-b for a, b in zip(raw, self.initial_force))
        if (math.dist(raw[:3], self.initial_force[:3]) > 4 or
                math.dist(raw[3:], self.initial_force[3:]) > .4):
            self.trace.add("force_trip", monotonic(), frame=packet[2], wrench_delta=delta)
            raise RuntimeError(f"力或力矩相对接合时变化过大 {raw}")
        return delta

    def command(self):
        _, offset, yaw = self.monitor.confirmed
        return tuple(x + d for x, d in zip(self.monitor.start[:3], offset)), self.stats.start_angle + yaw

    def constrain(self, step):
        xyz, yaw = self.command()
        rz = self.monitor.start[5] + (yaw - self.stats.start_angle)
        bounded, self.limit_reason = limit_step(xyz, rz, step, self.workspace, self.previous_step, self.limits)
        self.previous_step = bounded
        if self.limit_reason:
            self.trace.add("limit", monotonic(), reason=self.limit_reason, seq=self.stats.count+1,
                           before=step[:3], before_rz=step[3], after=bounded[:3], after_rz=bounded[3])
            if self.limit_reason == WORKSPACE_BRAKE and not self.released:
                self.pause_reason = "已到工作空间边缘，请松 F 后重新接合并向内移动"
                self.stop()
                self.trace.add("pause", monotonic(), reason=self.pause_reason)
        return bounded

    def feed(self, sample, mapping):
        """Consume a new measurement only. The operator may move during preflight."""
        if self.released or self.cancel.is_set() or self.grip_stop.is_set():
            return
        if mapping.stage != self.stage:
            raise ValueError("运行级别与当前映射不符，请重新接合")
        self.check()
        if not 0 <= sample.opening <= 1 or not all(math.isfinite(x) for x in (*sample.xyz, *sample.degrees, sample.stamp)):
            raise ValueError("主臂样本无效")
        dt = sample.stamp - self.latest.stamp
        if not 0 < dt < INPUT_TIMEOUT or not 0 <= monotonic() - sample.stamp < INPUT_TIMEOUT:
            raise TimeoutError("主臂时间戳异常或断流")
        if (math.dist(sample.xyz, self.latest.xyz) > 5 + 1500 * dt
                or abs(sample.degrees[4] - self.latest.degrees[4]) > 3 + 720 * dt
                or abs(mapping.angle(sample) - mapping.angle(self.latest)) > 3 + 720 * dt
                or abs(sample.opening - self.latest.opening) > .1 + 10 * dt):
            raise ValueError("主臂位姿或扳机跳变，请重新接合")
        self.latest = sample
        self.expires = sample.stamp + INPUT_TIMEOUT
        if self.started_at is None or sample.stamp <= self.started_at:
            return
        xyz, yaw = self.command()
        first = mapping.anchor is None
        if first:
            mapping.xyz, mapping.yaw = xyz, yaw
            if self.grip_state:
                mapping.opening_mm = self.grip_state.opening
            mapping.engage(sample)
        else:
            mapping.update(sample)
        lag = math.dist(mapping.xyz, xyz)
        yaw_lag = abs(mapping.yaw - yaw)
        self.trace.peak_mm = max(self.trace.peak_mm, lag)
        self.trace.peak_deg = max(self.trace.peak_deg, yaw_lag)
        self.trace.add("leader", sample.stamp, scale=mapping.gear.xyz_scale, yaw_scale=mapping.gear.yaw_scale,
                       mode=mapping.mode, master=sample.xyz, master_yaw=mapping.angle(sample),
                       **{f"j{i}": code for i, code in enumerate(sample.raw, 1)},
                       requested=mapping.xyz, requested_rz=mapping.yaw, lag_mm=lag, lag_deg=yaw_lag)
        if self.stage != "adaptive" and (lag > MAX_MISMATCH_MM or yaw_lag > MAX_MISMATCH_DEG):
            self.pause_reason = f"目标落差过大（{lag:.2f} mm、{yaw_lag:.2f}°），请松 F 重新接合"
            self.stop()
            mapping.detach()
            self.trace.add("pause", sample.stamp, reason=self.pause_reason)
            return
        self.publish(mapping, (*xyz, yaw), reset=first)

    def publish(self, mapping, command, *, reset):
        opening = None
        if not self.arm_only and mapping.grip_linked:
            # Picking up within 1 mm must not move the jaws until the trigger changes.
            if self.pickup is None:
                self.pickup = self.latest.opening
            if self.trigger_moved or abs(self.latest.opening - self.pickup) >= .01:
                self.trigger_moved = True
                opening = mapping.opening_mm
        target = (*mapping.xyz, mapping.yaw)
        with self.lock:
            if self.released or self.cancel.is_set() or self.grip_stop.is_set():
                return
            if reset and self.stage == "adaptive":
                if self.follower is None:
                    self.follower = Adaptive(self.latest.stamp, target, mapping.gear)
                else:
                    self.follower.rebase(self.latest.stamp, target, mapping.gear)
                self.limits = mapping.gear.limits
            elif reset:
                self.follower = Follower(self.latest.stamp, target, mapping.gear)
            else:
                self.follower.update(self.latest.stamp, target, command)
            if self.stage == "adaptive" and self.follower.pause:
                self.grip_stop.set()
                self.grip_goal = None
            else:
                self.grip_goal = opening

    def toggle(self, mapping):
        if mapping.anchor is None or self.released or self.cancel.is_set():
            return
        mapping.xyz, mapping.yaw = self.command()
        mapping.toggle(self.latest, live=True)
        self.publish(mapping, (*mapping.xyz, mapping.yaw), reset=True)
        self.trace.add("gear", monotonic(), scale=mapping.gear.xyz_scale, yaw_scale=mapping.gear.yaw_scale,
                       requested=mapping.xyz, requested_rz=mapping.yaw)

    def adaptive_step(self):
        with self.lock:
            self.check()
            f = self.follower
            if f is None:
                return REST, self.released
            xyz, yaw = self.command()
            now = monotonic()
            step = f.step(now, (*xyz, yaw), self.monitor.start[5]-self.stats.start_angle,
                          self.workspace, released=self.released, limit=self.monitor.limit,
                          soft_limits=self.monitor.joint_path.limits, confirmed_q=self.monitor.joint_path.q)
            self.previous_step = step
            self.limit_reason = f.reason
            if f.pause and not self.released:
                self.grip_stop.set()
                self.grip_goal = None
                self.released = True
                self.stats.released = now
                self.pause_reason = f.pause
                self.trace.add("pause", now, reason=f.pause)
            self.log_velocity(now, f, f.velocity[:3], f.velocity[3],
                           reason=f.reason, reference=f.reference[:3],
                           reference_rz=f.reference[3], drift_mm=f.drift[0], drift_deg=f.drift[1],
                           effective_lag_mm=math.dist(xyz, f.reference[:3]),
                           effective_lag_deg=abs(yaw-f.reference[3]))
            return step, self.released and f.last == f.prev == f.velocity == REST

    def snapshot(self):
        with self.lock:
            self.check()
            follower = self.follower
            if self.released or follower is None:
                return ZERO, 0., self.released
            # Only the servo thread changes limits. When leaving final, decelerate
            # under the old profile until the last step fits the lower ceiling.
            next_limits = follower.gear.limits
            if next_limits is not self.limits:
                if (math.hypot(*self.previous_step[:3]) > next_limits.speed*PERIOD
                        or abs(self.previous_step[3]) > next_limits.yaw_speed*PERIOD):
                    return ZERO, 0., False
                self.limits = next_limits
            xyz, yaw = self.command()
            now = monotonic()
            v, wz = follower.request(now, (*xyz, yaw))
            self.log_velocity(now, follower, v, wz, held=follower.held, smoothed=follower.target[:3])
            return v, wz, False

    def log_velocity(self, now, follower, v, wz, **details):
        requested, yaw = follower.requested
        at_speed = requested >= follower.gear.speed-1e-9
        at_yaw = yaw >= follower.gear.yaw_speed-1e-9
        self.trace.cycles += 1
        self.trace.saturated += at_speed
        self.trace.yaw_saturated += at_yaw
        self.trace.add("velocity", now, velocity=v, yaw_rate=wz, gear=follower.gear.name,
                       requested_mm_s=requested, requested_deg_s=yaw,
                       available_mm_s=follower.available[0], available_deg_s=follower.available[1],
                       filtered=follower.filtered[:3], filtered_rz=follower.filtered[3],
                       xyz_at_limit=int(at_speed), rz_at_limit=int(at_yaw), **details)

    def report(self, state):
        self.grip_state = state
        self.last_grip = monotonic()

    def grip_worker(self):
        def target():
            return self.grip_goal if self.stats.count else None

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
        self.trace.origin = dict(kind="origin", t_s=monotonic(), base=monitor.start[:3],
                                 base_rz=self.stats.start_angle, stage=self.stage,
                                 workspace_low=self.workspace.low, workspace_high=self.workspace.high)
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
                                        on_packet=self.check_force, active=self.active, trace=self.trace,
                                        check_start=self.workspace.check_start, constrain=self.constrain,
                                        trajectory=self.adaptive_step if self.stage == "adaptive" else None)
            finally:
                self.grip_stop.set()
                if self.grip_thread:
                    self.grip_thread.join()
            if self.grip_error:
                raise RuntimeError(f"夹爪联锁停止：{self.grip_error}") from self.grip_error
            return self.pause_reason or result
