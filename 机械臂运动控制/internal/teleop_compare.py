"""Deterministic 125 Hz input replay. No actuator, socket or serial access."""

import argparse
import csv
from dataclasses import dataclass, replace
from collections import Counter
import json
import math
from pathlib import Path
from time import perf_counter

import numpy as np

from internal.fr5_prediction import joints
from internal.servo_control import (
    PERIOD,
    ZERO,
    MAX_LAG_ALLOWANCE,
    PROGRESS_WINDOW,
    clamp_length,
    experimental_yaw_rate,
    feedback_limit,
    ramp,
    tracking_gap,
)
from internal.servo_joint import START, numbers
from internal.teleop_benchmark import read_samples
from internal.teleop_follow import Follower, MAX_MISMATCH_DEG, MAX_MISMATCH_MM
from internal.teleop_limits import WORKSPACE_BRAKE, TRIAL_WORKSPACE, Workspace, limit_step
from internal.teleop_mapping import Mapping

ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class Input:
    name: str
    times: np.ndarray
    targets: np.ndarray
    start: tuple
    yaw_zero: float
    coarse: bool
    workspace: Workspace = TRIAL_WORKSPACE


def recorded_feedback(path):
    """Replay the measured feedback against its own command stream, never simulated positions."""
    from internal.teleop_feedback import AlignedFeedback

    with path.open(encoding="utf-8", newline="") as stream:
        rows = sorted(csv.DictReader(stream), key=lambda r: float(r["t_s"]))
    guard = AlignedFeedback(float(rows[0]["t_s"]) - PERIOD)
    residuals, matched, failures = [], [], Counter()
    for row in rows:
        if row["kind"] not in ("command", "feedback"):
            continue
        stamp = float(row["t_s"])
        key = "cmd" if row["kind"] == "command" else "actual"
        pose = tuple(float(row[f"{key}_{a}"]) for a in ("x", "y", "z", "rz"))
        if key == "cmd":
            guard.record_command(stamp, pose[:3], pose[3])
        else:
            fields, reasons = guard.observe(stamp, pose[:3], pose[3])
            if fields["aligned_ready"]:
                residuals.append((fields["aligned_error_mm"], fields["aligned_error_deg"]))
                matched.append((fields["matched_error_mm"], fields["matched_error_deg"]))
                failures.update(reasons)
    if residuals:
        return dict(
            source=path.name,
            frames=len(residuals),
            fixed_delay=summary(residuals),
            bounded_delay=summary(matched),
            faults=dict(failures),
        )


def read_inputs(path, start, segment_seconds=2.0):
    """Measured sessions retain their origin. Speed trials use fixed, rebased segments."""
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or ()
        if "kind" in fields:
            rows = list(reader)
            origin = next(row for row in rows if row["kind"] == "origin")
            leaders = [row for row in rows if row["kind"] == "leader"]
            if len(leaders) < 2:
                raise ValueError("此会话没有足够的主臂位姿")
            times = np.array([float(row["t_s"]) for row in leaders])
            targets = np.array(
                [
                    [float(row[k]) for k in ("requested_x", "requested_y", "requested_z", "requested_rz")]
                    for row in leaders
                ]
            )
            scales = {float(row["scale"]) for row in leaders}
            if len(scales) != 1 or next(iter(scales)) not in (0.3, 1.5):
                raise ValueError("会话须使用单一标准档位，切档记录请分段导出")
            base = tuple(float(origin[f"base_{axis}"]) for axis in ("x", "y", "z", "rz"))
            bounds = [
                tuple(float(origin[f"workspace_{side}_{axis}"]) for axis in "xyz") for side in ("low", "high")
            ]
            case = Input(
                path.name, times - times[0], targets, base, start[5], scales == {1.5}, Workspace(*bounds)
            )
            validate(case)
            return [case]
    samples = read_samples(path)
    if not math.isfinite(segment_seconds) or segment_seconds <= 0:
        raise ValueError("分段时长须为正有限数")
    cases = []
    start_time = samples[0].stamp
    groups = {}
    for sample in samples:
        index = int((sample.stamp - start_time) / segment_seconds)
        groups.setdefault(index, []).append(sample)
    for coarse in (False, True):
        for index, group in groups.items():
            if len(group) < 2:
                continue
            mapping = Mapping(start, stage="tracking")
            if coarse:
                mapping.toggle(None)
            mapping.engage(group[0])
            targets = []
            for sample in group:
                mapping.update(sample)
                targets.append((*mapping.xyz, mapping.yaw))
            case = Input(
                f"{path.name}#{index + 1}",
                np.array([s.stamp - group[0].stamp for s in group]),
                np.array(targets),
                (*start[:3], 0.0),
                start[5],
                coarse,
            )
            validate(case)
            cases.append(case)
    return cases


def validate(case):
    if (
        len(case.times) < 2
        or case.targets.shape != (len(case.times), 4)
        or not np.isfinite(case.targets).all()
        or not np.isfinite(case.times).all()
        or case.times[0] != 0
        or np.any(np.diff(case.times) <= 0)
        or np.any(np.diff(case.times) >= 0.1)
    ):
        raise ValueError("输入需至少两帧有限位姿，时间递增且帧间隔小于 100 ms")
    numbers(case.start, 4)
    case.workspace.check(case.start[:3])


def summary(values):
    values = np.asarray(values, dtype=float)
    return {
        key: np.asarray(value).tolist()
        for key, value in (
            ("mean", values.mean(axis=0)),
            ("p95", np.percentile(values, 95, axis=0)),
            ("peak", values.max(axis=0)),
        )
    }


def errors(left, right):
    delta = np.asarray(left) - np.asarray(right)
    return np.column_stack((np.linalg.norm(delta[:, :3], axis=1), abs(delta[:, 3])))


def reversal_response(times, targets, velocity):
    """A new direction must persist 40 ms. Sub-noise displacements are ignored."""
    delays = []
    missed = 0
    dt = 5 * PERIOD
    if len(times) < 12:
        return dict(count=0, missed=0, p95_ms=None, peak_ms=None)
    rates = (targets[5:] - targets[:-5]) / dt
    for axis in range(4):
        minimum = 0.1 if axis == 3 else 0.25
        signs = np.where(abs(rates[:, axis]) * dt >= minimum, np.sign(rates[:, axis]), 0)
        previous = 0
        last_event = -1.0
        for i in range(4, len(signs)):
            sign = signs[i]
            if not sign or not np.all(signs[i - 4 : i + 1] == sign):
                continue
            if previous and sign != previous and times[i + 5] - last_event >= 0.1:
                at = i + 1
                last_event = times[at]
                end = min(len(times), at + int(0.5 / PERIOD) + 1)
                response = np.flatnonzero(sign * velocity[at:end, axis] > 0.1)
                if len(response):
                    delays.append((times[at + response[0]] - times[at]) * 1000)
                else:
                    missed += 1
            previous = sign
    return dict(
        count=len(delays) + missed,
        missed=missed,
        p95_ms=float(np.percentile(delays, 95)) if delays else None,
        peak_ms=max(delays) if delays else None,
    )


def evaluate(case, stage, delay=0.062, *, design=False, feedback=False):
    validate(case)
    if stage not in ("tracking", "adaptive") or not math.isfinite(delay) or not 0 <= delay <= 0.2:
        raise ValueError("仅比较 tracking/adaptive，虚拟延迟须在 0 至 200 ms 内")
    mapping = Mapping((*case.start[:3], 180.0, 0.0, case.yaw_zero), stage=stage)
    gear = mapping.coarse if case.coarse else mapping.fine
    if stage == "adaptive":
        from internal.teleop_adaptive import Adaptive

        controller = Adaptive(0.0, case.start, gear, design=design)
    else:
        controller = Follower(0.0, case.start, gear)
    pose = tuple(case.start)
    step = (*ZERO, 0.0)
    velocity, omega = ZERO, 0.0
    index = 0
    points, ideals, references, steps, timings, times = [], [], [], [], [], []
    limited = outside = mismatch = 0
    reason = ""
    first_mismatch = None

    def delayed(t):
        # Ideal acknowledgement at tick end, sampled by a separate 100 Hz clock.
        tick = (t - delay) / PERIOD
        if tick <= 0:
            return case.start
        if tick >= len(points):
            return pose
        i = int(tick)
        previous = points[i - 1] if i else case.start
        return tuple(x + (tick - i) * (y - x) for x, y in zip(previous, points[i]))

    def limit(desired, motion):
        frame = math.floor(now * 100 + 1e-8) / 100
        actual = delayed(frame)
        old = delayed(frame - PROGRESS_WINDOW)
        travel = tuple(x - y for x, y in zip(actual[:3], old[:3]))
        progress = clamp_length(travel, MAX_LAG_ALLOWANCE)
        yaw_progress = clamp_length((actual[3] - old[3],), 0.5)
        if tracking_gap((pose[3],), (actual[3],), yaw_progress) > 0.3:
            raise RuntimeError("Rz 跟踪越界")
        return feedback_limit(desired, motion, pose[:3], (actual[:3], progress, travel))

    for tick in range(math.ceil(case.times[-1] / PERIOD) + 1):
        now = tick * PERIOD
        while index + 1 < len(case.times) and case.times[index + 1] <= now + 1e-10:
            index += 1
            controller.update(float(case.times[index]), tuple(map(float, case.targets[index])), pose)
        target = case.targets[index]
        lag = errors([target], [pose])[0]
        exceeds = lag[0] > MAX_MISMATCH_MM or lag[1] > MAX_MISMATCH_DEG
        mismatch += int(exceeds)
        if exceeds and first_mismatch is None:
            first_mismatch = now
        outside += not case.workspace.contains(target[:3])
        began = perf_counter()
        try:
            if stage == "adaptive":
                step = controller.step(
                    now, pose, case.yaw_zero, case.workspace, limit=limit if feedback else None
                )
                reference = controller.reference
                limited += bool(controller.reason)
                reason = controller.pause or ""
            else:
                if exceeds:
                    reason = "目标落差过大"
                    break
                desired, wz = controller.request(now, pose)
                proposed = ramp(velocity, desired, gear.limits)
                velocity = ramp(velocity, limit(proposed, gear.limits), gear.limits) if feedback else proposed
                omega = experimental_yaw_rate(omega, wz, pose[3], gear.limits)
                step, constrained = limit_step(
                    pose[:3],
                    case.yaw_zero + pose[3],
                    tuple(v * PERIOD for v in (*velocity, omega)),
                    case.workspace,
                    step,
                    gear.limits,
                )
                reference = target
                limited += bool(
                    constrained
                    or controller.held
                    or any(a > b + 1e-9 for a, b in zip(controller.requested, controller.available))
                )
                if constrained == WORKSPACE_BRAKE:
                    reason = constrained
            pose = tuple(x + d for x, d in zip(pose, step))
            velocity, omega = tuple(v / PERIOD for v in step[:3]), step[3] / PERIOD
        except (RuntimeError, ValueError, TimeoutError) as exc:
            reason = f"{type(exc).__name__}: {exc}"
            break
        timings.append((perf_counter() - began) * 1000)
        times.append(now)
        points.append(pose)
        ideals.append(target)
        references.append(reference)
        steps.append(step)
        if reason:
            break
    if not points:
        return dict(
            source=case.name,
            stage=stage,
            gear=gear.name,
            samples=0,
            source_seconds=float(case.times[-1]),
            simulated_seconds=0.0,
            stop_reason=reason,
        )
    release = pose
    release_path = release_angle = 0.0
    stop_error = ""
    for stop_tick in range(1, 1001):
        try:
            if stage == "adaptive":
                step = controller.step(
                    times[-1] + stop_tick * PERIOD, pose, case.yaw_zero, case.workspace, released=True
                )
            else:
                velocity = ramp(velocity, ZERO, gear.limits)
                omega = experimental_yaw_rate(omega, 0.0, pose[3], gear.limits)
                step, _ = limit_step(
                    pose[:3],
                    case.yaw_zero + pose[3],
                    tuple(v * PERIOD for v in (*velocity, omega)),
                    case.workspace,
                    step,
                    gear.limits,
                )
                velocity, omega = tuple(v / PERIOD for v in step[:3]), step[3] / PERIOD
            pose = tuple(x + d for x, d in zip(pose, step))
            release_path += math.hypot(*step[:3])
            release_angle += abs(step[3])
            if max(map(abs, step)) < 1e-9 and (
                stage != "adaptive" or not any((*controller.prev, *controller.last))
            ):
                break
        except (RuntimeError, ValueError, TimeoutError) as exc:
            stop_error = str(exc)
            break
    else:
        stop_error = "模拟停止超过 8 秒"
    points = np.asarray(points)
    velocity = np.asarray(steps) / PERIOD
    acceleration = np.diff(velocity, axis=0, prepend=np.zeros((1, 4))) / PERIOD
    jerk = np.diff(acceleration, axis=0, prepend=np.zeros((1, 4))) / PERIOD
    command_times = np.asarray(times) + PERIOD
    actual = np.column_stack(
        [
            np.interp(command_times - delay, np.r_[0.0, command_times], np.r_[case.start[i], points[:, i]])
            for i in range(4)
        ]
    )
    q = np.array([joints(p[:3].tolist(), float(case.yaw_zero + p[3])) for p in points])
    qdot = np.diff(q, axis=0, prepend=[joints(case.start[:3], case.yaw_zero + case.start[3])]) / PERIOD
    return dict(
        source=case.name,
        stage=stage,
        design=design,
        gear=gear.name,
        samples=len(points),
        source_seconds=float(case.times[-1]),
        simulated_seconds=float(command_times[-1]),
        stop_reason=reason,
        first_mismatch_s=first_mismatch,
        mismatch_ticks=mismatch,
        limited_ticks=limited,
        outside_ticks=outside,
        ideal_error=summary(errors(ideals, points)),
        effective_error=summary(errors(references, points)),
        delayed_feedback_error=summary(errors(points, actual)),
        reversal=reversal_response(np.asarray(times), np.asarray(ideals), velocity),
        peak_speed=errors(velocity, np.zeros_like(velocity)).max(axis=0).tolist(),
        peak_acceleration=errors(acceleration, np.zeros_like(acceleration)).max(axis=0).tolist(),
        peak_jerk=errors(jerk, np.zeros_like(jerk)).max(axis=0).tolist(),
        peak_joint_speed=float(abs(qdot).max()),
        peak_joint_acceleration=float(abs(np.diff(qdot, axis=0, prepend=np.zeros((1, 6))) / PERIOD).max()),
        compute_ms=dict(
            zip(("p50", "p95", "p99", "max"), np.percentile(timings, [50, 95, 99, 100]).tolist())
        ),
        release_mm=release_path,
        release_deg=release_angle,
        release_net_mm=math.dist(release[:3], pose[:3]),
        release_seconds=stop_tick * PERIOD,
        release_error=stop_error,
    )


def compare(case, delay=0.062, *, design=False, feedback=False):
    pair = [
        evaluate(case, stage, delay, feedback=feedback, design=design if stage == "adaptive" else False)
        for stage in ("tracking", "adaptive")
    ]
    horizon = min(row["simulated_seconds"] for row in pair) - PERIOD
    keep = case.times <= horizon + 1e-10
    if sum(keep) >= 2:
        common = replace(case, times=case.times[keep], targets=case.targets[keep])
        for row in pair:
            matched = evaluate(
                common, row["stage"], delay, feedback=feedback, design=row.get("design", False)
            )
            row["common_seconds"] = matched["simulated_seconds"]
            row["common_ideal_error"] = matched.get("ideal_error")
            row["common_effective_error"] = matched.get("effective_error")
    return pair


def main():
    parser = argparse.ArgumentParser(description="离线 A/B 回放，无设备访问")
    parser.add_argument("paths", nargs="*", type=Path)
    parser.add_argument(
        "--segment-seconds", type=float, default=2.0, help="测速记录固定分段并复位到实验起点，默认 2 秒"
    )
    parser.add_argument("--delay-ms", type=float, default=62.0, help="虚拟反馈延迟，默认 62 ms")
    parser.add_argument("--feedback", action="store_true", help="加入 100 Hz 延迟反馈限速及 Rz 剩余误差检查")
    parser.add_argument("--output", type=Path, help="写入完整 JSON 指标")
    parser.add_argument("--design", action="store_true", help="仅离线评估 70/150 mm/s 与 45°/s 能力假设")
    args = parser.parse_args()
    paths = args.paths or [
        ROOT / "so101_speeds/so101_20261228_144418_917625.csv",
        *sorted((ROOT / "teleop_faults").glob("teleop_20261228_1708*.csv"))[-5:],
    ]
    results, observed = [], []
    try:
        start = numbers(json.loads(START.read_text())["tcp"], 6)
        for path in paths:
            cases = read_inputs(path, start, args.segment_seconds)
            if cases and cases[0].name == path.name:
                measurement = recorded_feedback(path)
                if measurement:
                    observed.append(measurement)
                    print(
                        f"{path.name} · 已记录反馈对齐 {measurement['frames']} 帧 · 触发 {measurement['faults']}"
                    )
            for case in cases:
                for result in compare(case, args.delay_ms / 1000, design=args.design, feedback=args.feedback):
                    stage = "adaptive(仅离线提速)" if result.get("design") else result["stage"]
                    results.append(result)
                    if result["samples"]:
                        error = result["ideal_error"]["p95"]
                        print(
                            f"{case.name} {stage} {result['gear']} · {result['simulated_seconds']:.3f}/{result['source_seconds']:.3f} s"
                            f" · P95 理想落差 {error[0]:.3f} mm/{error[1]:.3f}°"
                            f" · 停止 {result['stop_reason'] or '输入结束'} · 停车 {result['release_mm']:.3f} mm/{result['release_deg']:.3f}°"
                        )
                    else:
                        print(f"{case.name} {stage} · {result['stop_reason']}")
        report = dict(
            model="理想回执，固定 125 Hz，首次保护结束该段，测速片段独立复位。"
            + ("模拟 100 Hz 反馈限速与角度误差。" if args.feedback else "反馈延迟只用于统计。")
            + "未模拟完整联锁、网络、负载或硬件动态。",
            units="误差与运动峰值按 XYZ 合量/Rz 成对，mm 与度；时间为秒，compute_ms 为毫秒",
            segment_seconds=args.segment_seconds,
            feedback_delay_ms=args.delay_ms,
            results=results,
            recorded_feedback=observed,
        )
        if args.output:
            if args.output.suffix.lower() != ".json" or args.output.resolve() in {p.resolve() for p in paths}:
                parser.error("报告须写入独立的 .json 文件")
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
                stream.write("\n")
        print(report["model"])
    except (OSError, ValueError, KeyError, StopIteration, IndexError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
