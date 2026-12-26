"""Per-hold monotonic timing. Summarize after motion, never print in the servo loop."""
from collections import deque
from math import ceil, dist, hypot
from statistics import mean, pstdev
from time import monotonic, process_time


def xyz_text(xyz):
    return "XYZ (" + ", ".join(f"{v:+.3f}" for v in xyz) + ") mm"


def percentiles(samples):
    ordered = sorted(samples)
    return "/".join(f"{ordered[ceil(q * len(ordered)) - 1] * 1000:.2f}" for q in (.5, .95, .99))


class MotionStats:
    def __init__(self, pressed):
        self.pressed = pressed
        self.cpu_start = process_time()
        self.released = self.stopped = self.first = self.last = None
        self.count = 0
        self.distance = self.target = 0.
        self.peak_error = 0.
        self.target_xyz = self.actual_xyz = (0., 0., 0.)
        self.target_yaw = self.actual_yaw = 0.
        self.vector = False
        self.limited = 0
        self.intervals = deque(maxlen=4096)
        self.rtts = deque(maxlen=4096)
        self.checks = deque(maxlen=4096)
        self.steps = deque(maxlen=4096)
        self.speeds = deque(maxlen=4096)

    def sent(self, start, increment):
        if self.first is None:
            self.first = start
        if self.last is not None:
            self.intervals.append(start - self.last)
        self.last = start
        self.count += 1
        if isinstance(increment, tuple):
            self.vector = True
            self.target_xyz = tuple(x + dx for x, dx in zip(self.target_xyz, increment))
            self.target += hypot(*increment[:3])
            if len(increment) == 4:
                self.target_yaw += increment[3]
        else:
            self.target += increment
        self.rtts.append(monotonic() - start)

    def summary(self, preview=False):
        if not self.count:
            return "未收到运动指令成功回执"
        action = "预演生成" if preview else "收到成功回执"
        parts = [f"{action} {self.count} 次", f"首次请求 {(self.first-self.pressed)*1000:.1f} ms"]
        if self.intervals:
            parts.append(f"{1/mean(self.intervals):.1f} Hz")
        for label, samples in (("周期", self.intervals), ("RPC", self.rtts),
                               ("前检", self.checks), ("单步", self.steps)):
            if samples and not (preview and label == "RPC"):
                parts.append(f"{label} P50/95/99={percentiles(samples)} ms")
        if self.vector:
            parts.append(f"指令路径 {self.target:.3f} mm，目标 {xyz_text(self.target_xyz)}，ΔRz {self.target_yaw:+.3f}°")
        else:
            parts.append(f"指令合计 {self.target:+.3f} mm")
        if self.peak_error or self.limited:
            parts.append(f"峰值跟踪差 {self.peak_error:.3f} mm，限速 {self.limited} 周期")
        if self.stopped is not None:
            if self.vector:
                parts.append(f"实测 {xyz_text(self.actual_xyz)}，偏差 {dist(self.actual_xyz, self.target_xyz):.3f} mm，"
                             f"ΔRz {self.actual_yaw:+.3f}°，角偏差 {self.actual_yaw-self.target_yaw:+.3f}°")
            else:
                parts.append(f"实测 {self.distance:+.3f} mm，偏差 {self.distance-self.target:+.3f} mm")
            if self.released is not None:
                parts.append(f"松键至确认静止 {max(0, self.stopped-self.released)*1000:.1f} ms")
        if self.speeds:
            name = "合速度" if self.vector else "轴速度"
            parts.append(f"{name}均值/标准差 {mean(self.speeds):.2f}/{pstdev(self.speeds):.2f} mm/s")
        elapsed = monotonic() - self.pressed
        if elapsed > 0:
            parts.append(f"本进程 CPU {(process_time()-self.cpu_start)/elapsed*100:.1f}% 单核")
        return " | ".join(parts)
