"""Bounded teleop diagnostics. Export and replay only after motion, without device access."""
import argparse
from collections import deque
import csv
import json
import math
from queue import Empty, Full, Queue
from tempfile import TemporaryFile
import threading
from datetime import datetime
from pathlib import Path
from time import monotonic

from internal.servo_control import PATH_LIMIT, PATH_WINDOW, PERIOD, ZERO, path_error

DIRECTORY = Path(__file__).resolve().parents[1] / "teleop_faults"


class Trace:
    def __init__(self, full=False):
        self.full = full
        self.write_error = None
        self._spool = None
        self._closing = threading.Event()
        self._queue = Queue(maxsize=2048)
        self._writer = None
        self.events = deque(maxlen=1536)
        self.origin = None
        self.failure = None
        self.saturated = self.yaw_saturated = self.cycles = 0
        self.peak_mm = self.peak_deg = 0.
        if full:
            self._writer = threading.Thread(target=self._write, daemon=True)
            self._writer.start()

    def _write(self):
        try:
            self._spool = TemporaryFile(mode="w+t", encoding="utf-8")
            while not self._closing.is_set() or not self._queue.empty():
                try:
                    event = self._queue.get(timeout=.05)
                except Empty:
                    continue
                self._spool.write(json.dumps(event, ensure_ascii=False) + "\n")
            self._spool.flush()
        except Exception as exc:
            self.write_error = str(exc)

    def add(self, kind, stamp, **fields):
        event = dict(kind=kind, t_s=stamp, **fields)
        self.events.append(event)
        if self.full and self.write_error is None and not self._closing.is_set():
            try:
                self._queue.put_nowait(event)
            except Full:
                self.write_error = "后台日志队列已满"

    def fault(self, message):
        if self.failure is None:
            self.failure = dict(kind="fault", t_s=monotonic(), reason=message)

    def summary(self):
        return (f"上层速度达限 XYZ {self.saturated}/{self.cycles}、Rz {self.yaw_saturated}/{self.cycles} 周期"
                f" | 理想目标与指令最大差 {self.peak_mm:.3f} mm、{self.peak_deg:.3f}°")

    def save(self, message, directory=None, *, failed=True):
        if failed:
            self.fault(message)
        ended = dict(kind="session_end", t_s=monotonic(), reason=message, full=int(self.full))
        self._closing.set()
        if self._writer is not None:
            self._writer.join()
        if self.write_error:
            ended["full"] = 0
            ended["recording_error"] = self.write_error
            print(f"完整会话记录失败 · {self.write_error} · 保存最近环形记录")
        cutoff = (self.failure or ended)["t_s"] - 2. - PATH_WINDOW - .05

        def events():
            extras = [e for e in (self.origin, self.failure, ended if self.full or not failed else None)
                      if e is not None]
            if self.full and self.write_error is None:
                if self.origin is not None:
                    yield self.origin
                self._spool.seek(0)
                yield from (json.loads(line) for line in self._spool)
                if self.failure is not None:
                    yield self.failure
                yield ended
            else:
                recent = [e for e in self.events if e["t_s"] >= cutoff]
                yield from sorted((*recent, *extras), key=lambda e: e["t_s"])

        def flatten(event):
            row = {}
            for key, value in event.items():
                if isinstance(value, (tuple, list)):
                    axes = "xyz" if len(value) == 3 else ("fx", "fy", "fz", "mx", "my", "mz")
                    row.update((f"{key}_{axis}", v) for axis, v in zip(axes, value, strict=True))
                else:
                    row[key] = value
            return row

        folder = directory or DIRECTORY
        path = folder / datetime.now().strftime("teleop_%Y%m%d_%H%M%S_%f.csv")
        try:
            fields = dict.fromkeys(k for event in events() for k in flatten(event))
            folder.mkdir(parents=True, exist_ok=True)
            with path.open("x", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                writer.writerows(flatten(event) for event in events())
            return path
        finally:
            if self._spool is not None:
                self._spool.close()


def replay(path):
    """Compare the live sampled path with every acknowledged point known at each frame."""
    with path.open(encoding="utf-8", newline="") as stream:
        rows = sorted(csv.DictReader(stream), key=lambda r: float(r["t_s"]))
    fault = next((r for r in rows if r["kind"] == "fault"), None)
    ended = next((r for r in rows if r["kind"] == "session_end"), None)
    if fault is None and ended is None:
        raise ValueError("缺少故障或会话结束事件")
    full = ended is not None and ended.get("full") == "1"
    end = float((ended if full or fault is None else fault)["t_s"])
    start = float("-inf") if full else end - 2.
    commands = [r for r in rows if r["kind"] == "command"]
    points = deque([(0., ZERO)])
    index = 0
    compared = []
    for row in rows:
        now = float(row["t_s"])
        if row["kind"] != "feedback" or not start <= now <= end:
            continue
        seq = int(row["seq"])
        while index < len(commands) and int(commands[index]["seq"]) <= seq:
            cmd = commands[index]
            points.append((float(cmd["issued_s"]), tuple(float(cmd["cmd_"+k]) for k in "xyz")))
            index += 1
        if seq and (not index or int(commands[index-1]["seq"]) != seq):
            continue
        while len(points) > 1 and points[1][0] < now - PATH_WINDOW:
            points.popleft()
        actual = tuple(float(row["actual_"+k]) for k in "xyz")
        complete_path = path_error(actual, (xyz for _, xyz in reversed(points)))
        compared.append((float(row["path_mm"]), complete_path))
    if fault is not None:
        print(f"故障事件 · {fault['reason']}")
    if ended is not None:
        print(f"会话结束 · {ended['reason']}")
        if ended.get("recording_error"):
            print(f"记录不完整 · {ended['recording_error']}")
    window = "完整会话" if full else "结束前 2 秒"
    origin = next((r for r in rows if r["kind"] == "origin"), None)
    if origin and origin.get("stage"):
        print(f"测试级别 {origin['stage']} · 预测限幅或工作空间制动 {sum(r['kind']=='limit' for r in rows)} 周期")
    print(f"已确认指令 {len(commands)} 条（含预留历史及在途回执），{window}可比较反馈 {len(compared)} 帧")
    feedback = [r for r in rows if r["kind"] == "feedback"]
    for group, key, stride, label in ((commands, "cmd", 1, "指令（按 8 ms 步长）"),
                                      (feedback, "actual", 6, "实测（约 60 ms 差分）")):
        peaks = [0., 0.]
        valid = 0
        for first, last in zip(group, group[stride:]):
            if float(first["t_s"]) < start or float(last["t_s"]) > end or not first.get(key+"_rz"):
                continue
            dt = PERIOD if key == "cmd" else float(last["t_s"])-float(first["t_s"])
            if not 0 < dt < .1:
                continue
            step = [float(last[key+"_"+k])-float(first[key+"_"+k]) for k in ("x","y","z","rz")]
            peaks[0] = max(peaks[0], math.hypot(*step[:3])/dt)
            peaks[1] = max(peaks[1], abs(step[3])/dt)
            valid += 1
        if valid:
            print(f"{label}峰值 · XYZ {peaks[0]:.2f} mm/s，Rz {peaks[1]:.2f}°/s")
    timing = [r for r in rows if r["kind"] == "kinematics" and r.get("status") != "preflight"]
    if timing:
        peaks = []
        for key, name in (("ik_ms", "IK"), ("fk_ms", "FK"), ("check_ms", "含检查"), ("servo_ms", "ServoJ")):
            peak = max((float(r[key]) for r in timing if r.get(key)), default=None)
            if peak is not None:
                peaks.append(f"{name} {peak:.3f} ms")
        print("各项耗时峰值 · " + "，".join(peaks))
    velocity = [r for r in rows if r["kind"] == "velocity" and start <= float(r["t_s"]) <= end]
    if velocity:
        xyz = sum(int(r["xyz_at_limit"]) for r in velocity)
        yaw = sum(int(r["rz_at_limit"]) for r in velocity)
        print(f"请求速度达限 · XYZ {xyz}/{len(velocity)}，Rz {yaw}/{len(velocity)} 周期")
        if velocity[0].get("effective_lag_mm"):
            from collections import Counter
            reasons = Counter(r["reason"] for r in velocity if r.get("reason"))
            print("轨迹约束周期 ·", dict(reasons))
            for key, label in (("effective_lag", "有效目标与指令最大差"), ("drift", "参考点最大偏移")):
                print(f"{label} · {max(float(r[key+'_mm']) for r in velocity):.3f} mm"
                      f" / {max(float(r[key+'_deg']) for r in velocity):.3f}°")
        if velocity[0].get("available_mm_s"):
            for channel, unit in (("XYZ", "mm_s"), ("Rz", "deg_s")):
                pairs = [(float(r[f"requested_{unit}"]), float(r[f"available_{unit}"])) for r in velocity]
                count = sum(want > cap + 1e-9 for want, cap in pairs)
                print(f"{channel} · 请求峰值 {max(x for x,_ in pairs):.2f} {unit.replace('_s','/s')}，"
                      f"制动预算限速 {count}/{len(pairs)} 周期")
    leader = [r for r in rows if r["kind"] == "leader" and r.get("lag_mm") and start <= float(r["t_s"]) <= end]
    if leader:
        peak = max(float(r["lag_mm"]) for r in leader)
        angle = max(float(r["lag_deg"]) for r in leader)
        print(f"理想目标与指令最大差 · XYZ {peak:.3f} mm，Rz {angle:.3f}°")
    aligned = [r for r in feedback if r.get("aligned_ready") == "1" and start <= float(r["t_s"]) <= end]
    if aligned:
        print(f"时间对齐误差峰值 · {max(float(r['aligned_error_mm']) for r in aligned):.3f} mm"
              f" / {max(float(r['aligned_error_deg']) for r in aligned):.3f}°")
    if compared:
        # Traces made before per-input thresholds all used 0.2 mm.
        limit = next((float(r["path_limit_mm"]) for r in rows if r.get("path_limit_mm")), PATH_LIMIT)
        print(f"记录时路径偏离阈值 · {limit:g} mm")
        for label, values in zip(("在线采样路径", "完整指令路径"), zip(*compared)):
            count = sum(x > limit + 1e-9 for x in values)
            print(f"{label} · 末帧 {values[-1]:.4f} mm，峰值 {max(values):.4f} mm，超限 {count} 帧")
    return compared


def main():
    parser = argparse.ArgumentParser(description="只读回放遥操作 CSV，默认读取最近一份，不连接设备")
    parser.add_argument("path", nargs="?", type=Path)
    args = parser.parse_args()
    path = args.path or max(DIRECTORY.glob("teleop_*.csv"), default=None)
    if path is None:
        parser.error(f"没有遥操作日志 · {DIRECTORY}")
    print(path)
    try:
        replay(path)
    except (OSError, csv.Error, ValueError, TypeError, KeyError) as exc:
        parser.error(f"无法回放 {path} · {exc}")


if __name__ == "__main__":
    main()
