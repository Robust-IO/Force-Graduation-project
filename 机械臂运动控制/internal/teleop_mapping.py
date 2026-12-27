"""Position intent only. This module has no actuator or communication interface."""
import math

from internal.servo_control import clamp_length
from internal.servo_joint import wrap


class Mapping:
    def __init__(self, start_tcp, base_yaw=0., reverse_wrist=False):
        if len(start_tcp) != 6 or not all(math.isfinite(v) for v in (*start_tcp, base_yaw)):
            raise ValueError("起点或坐标系角度无效")
        self.xyz = tuple(start_tcp[:3])
        self.yaw_zero = start_tcp[5]
        self.yaw = 0.
        self.opening_mm = 40.
        self.scale = 0.2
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

    def rebase(self, sample):
        self.anchor = sample
        self.origin = self.xyz
        self.reference = self.xyz
        self.origin_yaw = self.yaw
        self.last_roll = sample.degrees[4]
        self.delta = (0., 0., 0., 0.)

    def engage(self, sample):
        self.rebase(sample)
        self.previous_gap = 40 * sample.opening - self.opening_mm
        self.grip_linked = abs(self.previous_gap) <= 1.

    def toggle(self, sample):
        if self.anchor is not None:
            self.update(sample)
            self.rebase(sample)
        self.scale = 1. if self.scale == 0.2 else 0.2

    def update(self, sample):
        if self.anchor is None:
            return
        dx, dy, dz = (p - p0 for p, p0 in zip(sample.xyz, self.anchor.xyz))
        twist = sample.degrees[4] - self.anchor.degrees[4]
        self.delta = (dx, dy, dz, twist)
        offset = (self.cos * dx - self.sin * dy, self.sin * dx + self.cos * dy, dz)
        self.xyz = tuple(x + self.scale * v for x, v in zip(self.reference, offset))
        requested = self.yaw + self.sign * self.scale * (sample.degrees[4] - self.last_roll)
        self.yaw = max(-90., min(90., requested))
        self.last_roll = sample.degrees[4]  # Do not accumulate twist beyond the limit.

        opening = 40 * sample.opening
        gap = opening - self.opening_mm
        if abs(gap) <= 1. or gap * self.previous_gap <= 0:
            self.grip_linked = True
        if self.grip_linked:
            self.opening_mm = opening
        self.previous_gap = gap

    def bound(self, command, angle):
        """Discard excess leader travel instead of accumulating a catch-up queue."""
        error = tuple(x - c for x, c in zip(self.xyz, command))
        bounded = clamp_length(error, self.scale * 2.5)
        self.reference = tuple(r + b - e for r, b, e in zip(self.reference, bounded, error))
        self.xyz = tuple(c + b for c, b in zip(command, bounded))
        self.yaw = max(angle - self.scale * .5, min(angle + self.scale * .5, self.yaw))
