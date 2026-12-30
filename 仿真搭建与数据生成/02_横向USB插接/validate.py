"""Small seeded physical trials, independent sensor loads and rigid clearance scans."""

import argparse
import csv
import json
from datetime import datetime
from pathlib import Path

import av
import mujoco as mj
import numpy as np
import zarr
from episodes import CASES, N, classify_geoms, run, save, write_json
from render import FPS, NAMES, frame_indices
from scene import APPROACH, HERE, PORT_Z, SEATED, E, H, P, S, initialize, scene_xml


def load_test():
    m = mj.MjModel.from_xml_string(scene_xml())
    d = initialize(m)
    mj.mj_step(m, d, nstep=350)
    body = m.body("downstream").id
    site = d.site("ft")

    def response(load, lever):
        # Hold the parent still by cancelling the generalized disturbance above the cell.
        force, torque = load[:3], load[3:]
        at = site.xpos + lever
        d.xfrc_applied[body, :3] = force
        d.xfrc_applied[body, 3:] = torque + np.cross(at - d.xipos[body], force)
        d.qfrc_applied[:] = 0
        mj.mj_applyFT(m, d, -force, -torque, at, body, d.qfrc_applied)
        mj.mj_forward(m, d)
        return d.sensordata.copy()

    origin = np.zeros(3)
    baseline = response(np.zeros(6), origin)
    values = np.array([response(load, origin) - baseline for load in np.eye(6)])
    lever = np.array([0, 0, -0.148])
    offset = response(np.eye(6)[1], lever) - baseline
    assert np.allclose(values, -np.eye(6), atol=1e-7)
    assert np.allclose(offset, [0, -1, 0, -0.148, 0, 0], atol=1e-7)
    return {
        "rest": baseline.tolist(),
        "unit_loads": values.tolist(),
        "lever_m": lever.tolist(),
        "force_plus_y_offset_response": offset.tolist(),
    }


def scan(clearance=0.1, flipped=False):
    """Prescribe poses only for collision tests. Exclude soft springs and grasp contacts."""
    m = mj.MjModel.from_xml_string(scene_xml(clearance=clearance, flipped=flipped))
    d = initialize(m)
    tags = classify_geoms(m)
    rows = []
    for dim, values in (("x", np.arange(-0.40, 0.401, 0.025)), ("z", np.arange(-0.30, 0.301, 0.025))):
        for distance in values:
            for depth in (0.75, 2.0, 4.5, 9.0, SEATED):
                x, z = (distance, 0.0) if dim == "x" else (0.0, distance)
                d.joint("plug_free").qpos[:3] = np.array([x, depth, PORT_Z + z]) * 0.001
                d.qpos[:3] = np.array([x, depth + APPROACH, z]) * 0.001
                mj.mj_forward(m, d)
                pairs = tags[d.contact.geom1] | tags[d.contact.geom2]
                penetration = max(0.0, -np.min(d.contact.dist[pairs == 9], initial=0) * 1000)
                rows.append(
                    {
                        "clearance_mm": clearance,
                        "flipped": flipped,
                        "axis": dim,
                        "offset_mm": round(float(distance), 4),
                        "depth_mm": depth,
                        "penetration_mm": float(penetration),
                        "clear": bool(penetration < 1e-6),
                    }
                )
    return rows


def csv_file(path, rows):
    with path.open("x", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def readback(root, rgb_root=None):
    """Check every stored physics/control timeline and decode each video to the final frame."""
    batch = json.loads((root / "summary.json").read_text())
    expected = len(batch["examples"]) + sum(v["total"] for v in batch["matched_trials"].values())
    files = sorted(root.glob("*/episode.json"))
    if not files or len(files) != expected:
        raise ValueError(f"回合不完整，期望 {expected} 个，找到 {len(files)} 个")
    physics = controls = frames = successes = 0
    for file in files:
        folder, meta = file.parent, json.loads(file.read_text())
        rgb = rgb_root / folder.name if rgb_root else folder / "rgb"
        rendered = json.loads((rgb / "render.json").read_text())
        with np.load(folder / "physics.npz", allow_pickle=False) as trace:
            stamps = trace["timestamp"]
            if len(stamps) != meta["steps"] or not np.allclose(
                stamps, np.arange(len(stamps)) / meta["physics_hz"]
            ):
                raise ValueError(f"{folder} 物理时间轴错误")
            raw = trace["wrist_wrench_raw"]
            if raw.shape != (len(stamps), 6) or not np.isfinite(raw).all():
                raise ValueError(f"{folder} 六维力无效")
        z = zarr.open_group(str(folder / "control.zarr"), mode="r")["data"]
        np.testing.assert_allclose(z["timestamp"][:, 0], stamps[::N], atol=1e-10)
        np.testing.assert_allclose(z["wrist_wrench_raw"][1:], raw[N - 1 : -1 : N])
        times, idx = frame_indices(stamps)
        if rendered["preview"] or rendered["count"] != len(idx) or rendered["fps"] != FPS:
            raise ValueError(f"{rgb} 不是完整的 30 Hz 回放")
        with np.load(rgb / "frame_times.npz", allow_pickle=False) as timeline:
            np.testing.assert_allclose(timeline["nominal_s"], times)
            np.testing.assert_array_equal(timeline["physics_index"], idx)
            np.testing.assert_allclose(timeline["timestamp_s"], stamps[idx])
        for name in (*NAMES, "overview"):
            with av.open(str(rgb / (name + ".mp4"))) as reader:
                actual = []
                for frame in reader.decode(video=0):
                    if (frame.width, frame.height) != ((1280, 1080) if name == "overview" else (640, 480)):
                        raise ValueError(f"{folder}/{name} 视频尺寸不符")
                    actual.append(frame.time)
            np.testing.assert_allclose(actual, times, atol=1e-6, err_msg=str(folder / name))
        physics += len(stamps)
        controls += len(z["timestamp"])
        frames += len(times)
        successes += int(meta["success"])
    return {
        "episodes": len(files),
        "successes": successes,
        "physics_steps": physics,
        "controls": controls,
        "videos": len(files) * 4,
        "frames_per_stream": frames,
        "rgb_hz": FPS,
    }


def trials(root, count, seed):
    if count < 0:
        raise ValueError("配对组数不能为负")
    root.mkdir(parents=True, exist_ok=False)
    axis = load_test()
    write_json(root / "unit_loads.json", axis)
    scans = []
    for c in (0.0, 0.05, 0.10, 0.20):
        scans.extend(scan(c))
    scans.extend(scan(0.10, True))
    csv_file(root / "rigid_scan.csv", scans)
    print("fixed geometry samples", len(scans), flush=True)
    named = {}

    def sample(name, **params):
        episode = run(**params)
        summary = episode[-1]
        save(root / name, episode)
        return dict(name=name, **{k: v for k, v in summary.items() if k != "events"})

    for case in CASES:
        named[case] = sample(case, case=case)
    named["yaw"] = sample("yaw", case="direct", yaw=4.0)
    named["retry_moment"] = sample("retry_moment", case="retry", search="moment")
    assert all(d["physics_ok"] for d in named.values())
    assert all(named[k]["success"] for k in ("direct", "adjust", "retry", "retry_moment"))
    assert all(not named[k]["success"] for k in ("blocked", "flipped", "height", "yaw"))
    assert named["flipped"]["max_depth_mm"] < E["tongue_start_from_face"] + 0.1
    csv_file(root / "examples.csv", list(named.values()))
    rng = np.random.default_rng(seed)
    matched = []
    for j in range(count):
        p = float(rng.uniform(*P["protrusion_range"]))
        # Exercise both limits explicitly before uniform draws.
        if j < 2:
            p = P["protrusion_range"][j]
        common = {
            "protrusion": p,
            "port": j % 3,
            "offset": float(rng.uniform(-1.18, 1.18)),
            "height": float(rng.uniform(-0.018, 0.018)),
            "yaw": float(rng.uniform(-0.35, 0.35)),
        }
        for key in ("no_correction", "axial", "moment"):
            case = "direct" if key == "no_correction" else "retry"
            r = sample(
                f"pair_{j:03d}_{key}", case=case, search="moment" if key == "moment" else "axial", **common
            )
            matched.append(dict(group=j, method=key, **r))
        print("pair", j, [int(r["success"]) for r in matched[-3:]], flush=True)
    comparison = {}
    if matched:
        csv_file(root / "paired.csv", matched)
        for key in ("no_correction", "axial", "moment"):
            entries = [v for v in matched if v["method"] == key]
            successes = [v for v in entries if v["success"]]
            comparison[key] = {
                "total": len(entries),
                "successes": len(successes),
                "invalid": sum(not v["physics_ok"] for v in entries),
                "successes_after_retry": sum(v["retries"] > 0 for v in successes),
                "mean_success_s": float(np.mean([v["duration_s"] for v in successes])) if successes else None,
                "max_axial_N": max(v["peak_axial_N"] for v in entries),
            }
    write_json(
        root / "summary.json",
        {
            "seed": seed,
            "matched_trials": comparison,
            "examples": named,
            "scan_count": len(scans),
            "geometry_mm": {
                "port_z": PORT_Z,
                "pitch": H["pitch"],
                "outer_lateral_each": (S["width"] - P["shell_width"]) / 2,
                "outer_vertical_each": (S["height"] - P["shell_height"]) / 2,
            },
        },
    )
    print(root, comparison)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--readback", type=Path, help="只读验收已渲染的批次，逐帧解码和核对时间戳")
    parser.add_argument("--rgb-root", type=Path, help="核对使用 --batch --output 单独生成的视频目录")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--pairs", type=int, default=12)
    parser.add_argument("--seed", type=int, default=20261229)
    args = parser.parse_args()
    if args.readback:
        print(json.dumps(readback(args.readback, args.rgb_root), indent=2))
    else:
        trials(
            args.output or HERE / "outputs" / datetime.now().strftime("validation_%Y%m%d_%H%M%S_%f"),
            args.pairs,
            args.seed,
        )
