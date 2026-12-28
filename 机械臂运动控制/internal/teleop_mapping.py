"""Position intent only. This module has no actuator or communication interface."""
from dataclasses import dataclass, replace
import math

from internal.servo_control import MotionLimits, braking_speed
from internal.servo_joint import wrap
from internal.so101_fk import MAX_TILT_DEG
from internal.teleop_follow import CATCH_DEG, CATCH_MM

DEFAULT_BASE_YAW = 180.
SO101_LIMITS = MotionLimits(speed=25., yaw_speed=5., accel=50., yaw_accel=10., decel=250., yaw_decel=50.)


class _TeleopLimits(MotionLimits):
    ceilings = (35., 8., 75., 20., 300., 80.)


FINAL_LIMITS = _TeleopLimits(*_TeleopLimits.ceilings)


class _TrackingLimits(MotionLimits):
    # Even a fresh command must be able to brake inside the existing catch-up budget.
    ceilings = (braking_speed(CATCH_MM, FINAL_LIMITS.decel),
                braking_speed(CATCH_DEG, FINAL_LIMITS.yaw_decel),
                FINAL_LIMITS.accel, FINAL_LIMITS.yaw_accel, FINAL_LIMITS.decel, FINAL_LIMITS.yaw_decel)


TRACKING_LIMITS = _TrackingLimits(*_TrackingLimits.ceilings)


@dataclass(frozen=True)
class Gear:
    name: str
    xyz_scale: float
    yaw_scale: float
    speed: float
    yaw_speed: float
    xyz_gain: float = 14.
    yaw_gain: float = 14.
    dead_mm: float = .04
    dead_deg: float = .04
    limits: MotionLimits = SO101_LIMITS


FINE = Gear("精调", xyz_scale=.3, yaw_scale=1., speed=5., yaw_speed=1.)
COARSE = Gear("粗调", xyz_scale=1.5, yaw_scale=1., speed=SO101_LIMITS.speed,
              yaw_speed=SO101_LIMITS.yaw_speed)
STAGES = {"baseline": (FINE.speed, FINE.yaw_speed), "step1": (10., 2.), "step2": (15., 3.),
          "step3": (SO101_LIMITS.speed, SO101_LIMITS.yaw_speed),
          "final": (FINAL_LIMITS.speed, FINAL_LIMITS.yaw_speed),
          "trial": (FINAL_LIMITS.speed, FINAL_LIMITS.yaw_speed),
          "tracking": (70., 45.), "adaptive": (70., 45.)}


class Mapping:
    def __init__(self, start_tcp, base_yaw=DEFAULT_BASE_YAW, reverse_wrist=False, *, mode="tcp",
                 fine_scale=FINE.xyz_scale, coarse_scale=COARSE.xyz_scale, stage="baseline"):
        if mode not in ("tcp", "wrist"):
            raise ValueError("未知的旋转映射")
        if (any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
                for v in (fine_scale, coarse_scale)) or fine_scale > coarse_scale):
            raise ValueError("平移倍率须为正有限数，且精调不大于粗调")
        if stage not in STAGES:
            raise ValueError("未知的实机测试级别")
        self.stage = stage
        speed, yaw_speed = STAGES[stage]
        limits = FINAL_LIMITS if stage in ("final", "trial") else SO101_LIMITS
        self.fine = (FINE if fine_scale == FINE.xyz_scale and stage == "baseline" else
                     replace(FINE, xyz_scale=fine_scale, speed=speed, yaw_speed=yaw_speed, limits=limits))
        self.coarse = COARSE if coarse_scale == COARSE.xyz_scale else replace(COARSE, xyz_scale=coarse_scale)
        if stage == "trial":
            self.coarse = replace(self.coarse, speed=limits.speed, yaw_speed=limits.yaw_speed, limits=limits)
        elif stage in ("tracking", "adaptive"):
            self.fine = replace(self.fine, limits=TRACKING_LIMITS)
            self.coarse = replace(self.coarse, speed=150., yaw_speed=yaw_speed, limits=TRACKING_LIMITS)
        self.mode = mode
        if len(start_tcp) != 6 or not all(math.isfinite(v) for v in (*start_tcp, base_yaw)):
            raise ValueError("起点或坐标系角度无效")
        self.xyz = tuple(start_tcp[:3])
        self.yaw_zero = start_tcp[5]
        self.yaw = 0.
        self.opening_mm = 40.
        self.gear = self.fine
        self.sign = -1 if reverse_wrist else 1
        self.cos, self.sin = math.cos(math.radians(base_yaw)), math.sin(math.radians(base_yaw))
        self.detach()

    @property
    def rz(self):
        return wrap(self.yaw_zero + self.yaw)

    def detach(self):
        self.anchor = None
        self.grip_linked = False
        self.delta = (0., 0., 0., 0.)

    def angle(self, sample):
        if self.mode == "wrist":
            return sample.degrees[4]
        if (sample.tcp_yaw is None or not math.isfinite(sample.tcp_yaw)
                or not 0 <= sample.tilt <= MAX_TILT_DEG):
            raise ValueError("TCP 偏航无效，请松开 F 并将手腕调整到竖直向下")
        return sample.tcp_yaw

    def rebase(self, sample):
        self.last_angle = self.angle(sample)
        self.anchor = sample
        self.origin = self.xyz
        self.origin_yaw = self.yaw
        self.delta = (0., 0., 0., 0.)

    def engage(self, sample):
        self.rebase(sample)
        self.previous_gap = 40 * sample.opening - self.opening_mm
        self.grip_linked = abs(self.previous_gap) <= 1.

    def toggle(self, sample, *, live=False):
        if self.anchor is not None:
            if not live:
                self.update(sample)
            self.rebase(sample)
        self.gear = self.coarse if self.gear is self.fine else self.fine

    def update(self, sample):
        if self.anchor is None:
            return
        dx, dy, dz = (p - p0 for p, p0 in zip(sample.xyz, self.anchor.xyz))
        angle = self.angle(sample)
        twist = angle - self.angle(self.anchor)
        self.delta = (dx, dy, dz, twist)
        offset = (self.cos * dx - self.sin * dy, self.sin * dx + self.cos * dy, dz)
        self.xyz = tuple(x + self.gear.xyz_scale * v for x, v in zip(self.origin, offset))
        requested = self.yaw + self.sign * self.gear.yaw_scale * (angle - self.last_angle)
        self.yaw = max(-90., min(90., requested))
        self.last_angle = angle  # Do not accumulate twist beyond the limit.

        opening = 40 * sample.opening
        gap = opening - self.opening_mm
        if abs(gap) <= 1. or gap * self.previous_gap <= 0:
            self.grip_linked = True
        if self.grip_linked:
            self.opening_mm = opening
        self.previous_gap = gap
