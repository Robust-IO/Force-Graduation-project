"""Bounded time alignment for acknowledged commands. No device access.

62 ms fits the forward runs. Multi-axis logs showed delays up to about 85 ms.
These checks supplement the existing independent execution protections.
"""

from collections import deque
import math
import threading

DELAY = 0.062
WINDOW = 0.12
# Never search the whole trajectory or use independent times for different axes.
DELAYS = (DELAY, 0.054, 0.070, 0.078, 0.086, 0.046, 0.038, 0.030, 0.022, 0.014, 0.006, 0.0)


def interpolate(commands, stamp):
    for i in range(len(commands) - 1, -1, -1):
        t, pose = commands[i]
        if t <= stamp:
            if i + 1 == len(commands):
                return pose
            end, target = commands[i + 1]
            fraction = (stamp - t) / (end - t)
            return tuple(a + fraction * (b - a) for a, b in zip(pose, target))
    return commands[0][1]


class AlignedFeedback:
    def __init__(self, stamp):
        if not math.isfinite(stamp):
            raise ValueError("反馈对齐起始时间无效")
        self.commands = deque([(stamp, (0.0,) * 4)], maxlen=256)
        self.samples = deque(maxlen=32)
        self.lock = threading.Lock()

    def record_command(self, stamp, xyz, yaw):
        pose = (*xyz, yaw)
        if len(pose) != 4 or not all(map(math.isfinite, (stamp, *pose))):
            raise ValueError("反馈对齐指令无效")
        with self.lock:
            if stamp <= self.commands[-1][0]:
                raise ValueError("反馈对齐指令时间未递增")
            self.commands.append((stamp, pose))

    def observe(self, stamp, xyz, yaw):
        actual = (*xyz, yaw)
        if len(actual) != 4 or not all(map(math.isfinite, (stamp, *actual))):
            raise ValueError("反馈对齐样本无效")
        if self.samples and not 0 < stamp - self.samples[-1][0] <= 0.05:
            raise TimeoutError("反馈对齐样本未更新或超时")
        with self.lock:
            commands = tuple(self.commands)
        # A concurrent acknowledgement can postdate this feedback packet.
        while len(commands) > 1 and commands[-1][0] > stamp:
            commands = commands[:-1]
        ready = stamp - DELAY >= commands[0][0]
        expected = interpolate(commands, stamp - DELAY)

        def residual(pose):
            return math.dist(actual[:3], pose[:3]), abs(actual[3] - pose[3])

        error, angle_error = residual(expected)
        reasons = []
        fields = dict(
            aligned_ready=int(ready),
            aligned_delay_ms=DELAY * 1000,
            aligned_cmd=expected[:3],
            aligned_cmd_rz=expected[3],
            aligned_error_mm=error,
            aligned_error_deg=angle_error,
        )
        if ready:
            # A single time must explain translation AND yaw. Keep progress on
            # the fixed clock so variable matching cannot hide a frozen arm.
            best = (max(error / 0.6, angle_error / 0.3), DELAY, error, angle_error)
            if best[0] > 1:
                for delay in DELAYS[1:]:
                    if stamp - delay < commands[0][0]:
                        continue
                    mm, deg = residual(interpolate(commands, stamp - delay))
                    best = min(best, (max(mm / 0.6, deg / 0.3), delay, mm, deg))
            _, delay, mm, deg = best
            fields.update(matched_delay_ms=delay * 1000, matched_error_mm=mm, matched_error_deg=deg)
            latest_mm, latest_deg = residual(commands[-1][1])
            if mm > 0.6:
                reasons.append("时间对齐 XYZ 偏差 (>0.6 mm)")
            if deg > 0.3:
                reasons.append("时间对齐 Rz 偏差 (>0.3°)")
        self.samples.append((stamp, actual, expected, ready))
        while len(self.samples) > 1 and self.samples[1][0] <= stamp - WINDOW:
            self.samples.popleft()
        then, previous, reference, was_ready = self.samples[0]
        if ready and was_ready and stamp - then >= WINDOW - 1e-9:
            wanted = tuple(b - a for a, b in zip(reference, expected))
            travelled = tuple(b - a for a, b in zip(previous, actual))
            distance = math.hypot(*wanted[:3])
            if distance >= 0.45 and min(error, latest_mm) > 0.1:
                progress = sum(a * b for a, b in zip(wanted[:3], travelled[:3])) / distance
                fields["aligned_progress_mm"] = progress
                if math.hypot(*travelled[:3]) < 0.01:
                    reasons.append("时间对齐 XYZ 停滞")
                elif progress < -0.05:
                    reasons.append("时间对齐 XYZ 反向异常")
            if abs(wanted[3]) >= 0.2 and min(angle_error, latest_deg) > 0.05:
                progress = math.copysign(1.0, wanted[3]) * travelled[3]
                fields["aligned_progress_deg"] = progress
                if abs(travelled[3]) < 0.01:
                    reasons.append("时间对齐 Rz 停滞")
                elif progress < -0.03:
                    reasons.append("时间对齐 Rz 反向异常")
        return fields, reasons
