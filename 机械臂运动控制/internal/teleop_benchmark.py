"""Offline SO-101 input replay with ideal acknowledgements, without robot access."""
import argparse
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from internal.fr5_prediction import joints
from internal.teleop_adaptive import Adaptive
from internal.servo_control import PERIOD, ZERO, ramp, experimental_yaw_rate
from internal.servo_joint import START, numbers
from internal.so101 import load_calibration
from internal.teleop_follow import Follower, MAX_MISMATCH_MM, MAX_MISMATCH_DEG
from internal.teleop_mapping import FINE, COARSE, STAGES, Mapping
from internal.teleop_limits import WORKSPACE_BRAKE, limit_step, workspace_from_args

DIRECTORY = Path(__file__).resolve().parents[1] / "so101_speeds"


def read_samples(path):
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    result = []
    previous = None
    for row in rows:
        values = tuple(float(row[k]) for k in ("t_s", "master_x", "master_y", "master_z", "master_yaw", "tilt_deg"))
        if not all(map(math.isfinite, values)) or (previous is not None and not 0 < values[0]-previous < .03):
            raise ValueError("回放要求连续有效样本，时间间隔须小于 30 ms")
        previous = values[0]
        result.append(SimpleNamespace(stamp=values[0], xyz=values[1:4], tcp_yaw=values[4],
                                      tilt=values[5], opening=0., raw=tuple(int(row[f"j{i}"]) for i in range(1,7))))
    if len(result) < 7:
        raise ValueError("至少需要七帧样本")
    return result


def evaluate(samples, start, stage, coarse, workspace, limiter=limit_step, **scales):
    mapping = Mapping(start, stage=stage, **scales)
    if coarse:
        mapping.toggle(None)
    mapping.engage(samples[0])
    motion = mapping.gear.limits
    pose = (*start[:3], 0.)
    adaptive = stage == "adaptive"
    follower = (Adaptive if adaptive else Follower)(samples[0].stamp, pose, mapping.gear)
    velocity, rate = ZERO, 0.
    step = (*ZERO, 0.)
    index = 0
    points = []
    ideals = []
    q_prev = np.array(joints(pose[:3], start[5]))
    qspeed_prev = np.zeros(6)
    max_qspeed = max_qaccel = 0.
    limits = outside = 0
    first_pause = edge_stop = None
    now = samples[0].stamp
    end = samples[-1].stamp
    while now <= end:
        while index + 1 < len(samples) and samples[index+1].stamp <= now:
            index += 1
            sample = samples[index]
            mapping.update(sample)
            follower.update(sample.stamp, (*mapping.xyz, mapping.yaw), pose)
        target = (*mapping.xyz, mapping.yaw)
        lag = math.dist(pose[:3], target[:3]), abs(pose[3]-target[3])
        if not adaptive and first_pause is None and (lag[0] > MAX_MISMATCH_MM or lag[1] > MAX_MISMATCH_DEG):
            first_pause = now-samples[0].stamp
        outside += not workspace.contains(target[:3])
        if adaptive:
            step = follower.step(now, pose, start[5], workspace)
            reason = follower.reason
            if follower.pause and first_pause is None:
                first_pause = now-samples[0].stamp
        else:
            v, w = follower.request(now, pose)
            velocity = ramp(velocity, v, motion)
            rate = experimental_yaw_rate(rate, w, pose[3], motion)
            step, reason = limiter(pose[:3], start[5]+pose[3], tuple(u*PERIOD for u in (*velocity,rate)), workspace, step, motion)
        limits += bool(reason)
        if reason == WORKSPACE_BRAKE and edge_stop is None:
            edge_stop = now - samples[0].stamp
        pose = tuple(x+dx for x,dx in zip(pose,step))
        velocity, rate = tuple(x/PERIOD for x in step[:3]), step[3]/PERIOD
        q = np.array(joints(pose[:3], start[5]+pose[3]))
        qspeed = (q-q_prev)/PERIOD
        max_qspeed = max(max_qspeed, float(np.max(np.abs(qspeed))))
        max_qaccel = max(max_qaccel, float(np.max(np.abs(qspeed-qspeed_prev)))/PERIOD)
        q_prev, qspeed_prev = q, qspeed
        points.append(pose)
        ideals.append(target)
        now += PERIOD
    release = pose
    for _ in range(1000):
        if adaptive:
            step = follower.step(now, pose, start[5], workspace, released=True)
            velocity, rate = follower.velocity[:3], follower.velocity[3]
        else:
            velocity = ramp(velocity, ZERO, motion)
            rate = experimental_yaw_rate(rate, 0., pose[3], motion)
            step, _ = limiter(pose[:3], start[5]+pose[3], tuple(u*PERIOD for u in (*velocity,rate)), workspace, step, motion)
        pose = tuple(x+dx for x,dx in zip(pose,step))
        velocity, rate = tuple(x/PERIOD for x in step[:3]), step[3]/PERIOD
        if not any(step) and (not adaptive or not any((*follower.prev, *follower.last))):
            break
    else:
        raise ValueError("离线松手未收敛")
    error = np.asarray(points)-np.asarray(ideals)
    err = np.column_stack((np.linalg.norm(error[:,:3],axis=1),abs(error[:,3])))
    return dict(stage=stage, gear=mapping.gear.name, mean=err.mean(0).tolist(), peak=err.max(0).tolist(),
                joint_speed=max_qspeed, joint_accel=max_qaccel, workspace_ticks=int(outside),
                limited_ticks=limits, first_pause_s=first_pause, edge_stop_s=edge_stop,
                release_mm=math.dist(pose[:3],release[:3]), release_deg=abs(pose[3]-release[3]))


def main():
    parser = argparse.ArgumentParser(description="只读 SO-101 测速 CSV，125 Hz 理想回执回放，不连接设备")
    parser.add_argument("path", nargs="?", type=Path)
    parser.add_argument("--stage", choices=tuple(STAGES), help="只比较指定级别的精调和粗调")
    parser.add_argument("--fine-scale", type=float, default=FINE.xyz_scale)
    parser.add_argument("--coarse-scale", type=float, default=COARSE.xyz_scale)
    parser.add_argument("--workspace", nargs=6, type=float, metavar=("XMIN","XMAX","YMIN","YMAX","ZMIN","ZMAX"))
    args = parser.parse_args()
    path = args.path or max(DIRECTORY.glob("so101_*.csv"), default=None)
    if path is None:
        parser.error("找不到 SO-101 测速日志")
    try:
        samples = read_samples(path)
        start = numbers(json.loads(START.read_text())["tcp"], 6)
        scales = dict(fine_scale=args.fine_scale, coarse_scale=args.coarse_scale)
        mapping = Mapping(start, stage=args.stage or "trial", **scales)
        calibration = load_calibration()
        print(path)
        print("全程开环比较，adaptive 在首次保护后模拟停车并保持静止，其他档继续统计。未模拟网络、反馈联锁、负载或实际停止距离。")
        for j, (_,lo,hi) in enumerate(calibration):
            times = [s.stamp-samples[0].stamp for s in samples if not lo-8 <= s.raw[j] <= hi+8]
            if times:
                print(f"J{j+1} 超标定容差 {len(times)} 帧，首次 {times[0]:.3f} s")
        xyz = np.array([s.xyz for s in samples])
        yaw = np.array([s.tcp_yaw for s in samples])
        times = np.array([s.stamp for s in samples])
        dt = times[6:]-times[:-6]
        speed = np.linalg.norm((xyz[6:]-xyz[:-6])/dt[:,None],axis=1)
        omega = abs(yaw[6:]-yaw[:-6])/dt
        print(f"样本 {len(samples)}，时长 {times[-1]-times[0]:.3f} s")
        print("原始理想需求 · 约 60 ms 差分，不裁剪工作空间，峰值乘 1.30 仅供离线评估")
        for gear in (mapping.fine, mapping.coarse):
            demand = speed * gear.xyz_scale
            peak = demand.max()
            height = start[2] + (xyz[:,2]-xyz[0,2]) * gear.xyz_scale
            print(f"{gear.name} ×{gear.xyz_scale:g} · 速度峰值 {peak:.3f} mm/s、{omega.max():.3f}°/s"
                  f" · 乘 1.30 后 {peak*1.30:.3f} mm/s、{omega.max()*1.30:.3f}°/s"
                  f" · 理想法兰最低 Z {height.min():.2f} mm · 平移需求达到 250 mm/s 的窗口 {sum(demand>=250)}")
        print("位置/角度按 mm 和 ° 成对显示。关节速度、加速度单位 °/s、°/s²。")
        cases = ([(args.stage, False), (args.stage, True)] if args.stage else
                 [(s, False) for s in STAGES if s != "adaptive"] + [("final", True), ("trial", True), ("tracking", True)])
        for stage, coarse in cases:
            workspace = workspace_from_args(args.workspace, stage)
            workspace.check(start[:3])
            r = evaluate(samples, start, stage, coarse, workspace, **scales)
            stop = "无" if r["first_pause_s"] is None else f'{r["first_pause_s"]:.2f} s'
            edge = "无" if r["edge_stop_s"] is None else f'{r["edge_stop_s"]:.2f} s'
            print(f"{r['gear']} {stage} · Z 上界 {workspace.high[2]:g} mm · 平均差 {r['mean'][0]:.2f}/{r['mean'][1]:.2f}"
                  f" · 最大差 {r['peak'][0]:.2f}/{r['peak'][1]:.2f}"
                  f" · 关节峰值 {r['joint_speed']:.2f}/{r['joint_accel']:.2f}"
                  f" · 末帧松键后 {r['release_mm']:.3f}/{r['release_deg']:.3f}"
                  f" · 理想目标越界 {r['workspace_ticks']} 周期 · 指令限幅 {r['limited_ticks']} 周期"
                  f" · 首次失配 {stop} · 首次边界停发 {edge}")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
