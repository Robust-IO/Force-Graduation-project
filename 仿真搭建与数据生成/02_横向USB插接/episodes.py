"""Force-triggered horizontal insertion. No robot drivers, no online rendering."""

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

import mujoco as mj
import numpy as np
import zarr
from scene import APPROACH, FREQ, HERE, JAW_HALF, SEATED, D, P, initialize, scene_xml

sys.path.insert(0, str(HERE.parents[1] / "FINEST"))
from benchmark.storage import ZarrEpisodeStore

CONTROL_HZ = 125
N = FREQ // CONTROL_HZ
CASES = {
    "direct": (0.0, 0.0, False, 0),
    "adjust": (0.32, 0.0, False, 8),
    "retry": (0.92, 0.0, False, 8),
    "blocked": (0.92, 0.0, False, 0),
    "flipped": (0.0, 0.0, True, 0),
    "height": (0.0, 0.4, False, 0),
}
PHASES = ("approach", "withdraw", "adjust", "retry", "hold", "stop")
FIELDS = (
    "timestamp",
    "qpos",
    "qvel",
    "qacc_warmstart",
    "ctrl",
    "wrist_wrench_raw",
    "tip_error_mm",
    "angle_deg",
    "pad_contacts",
    "rigid_penetration_mm",
    "hub_contacts",
    "finger_hub_contacts",
    "spring_contacts",
    "slip_mm",
    "phase",
)


def write_json(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")


def drive(max_retries, search):
    """Only see the previous wrench window and integrated commands, no tip/site truth."""
    phase = "approach"
    x, depth, next_x = 0.0, -APPROACH, 0.0
    attempts, held = 0, 0
    wrench = yield
    while held < 50:
        if phase in ("approach", "retry"):
            if wrench[1] > 0.65 and depth < SEATED - 0.25:
                # A positive axial reaction on the right edge induces positive Mz.
                phase = "withdraw"
                if search == "axial" and attempts < max_retries:
                    # Alternate left/right after a blockage. This variant never reads torque.
                    next_x = (-1) ** (attempts + 1) * 0.32 * (attempts // 2 + 1)
                    attempts += 1
                elif search == "moment" and attempts < max_retries and abs(wrench[5]) > 0.0015:
                    next_x = x - np.sign(wrench[5]) * 0.32
                    attempts += 1
                else:
                    next_x = None
            elif depth >= SEATED + 0.08:
                phase = "hold"
        if phase == "withdraw" and depth <= -1.25:
            phase = "adjust" if next_x is not None else "stop"
        if phase == "adjust" and abs(x - next_x) < 1e-9:
            phase = "retry"
        if phase in ("hold", "stop"):
            held += 1
        dx = np.clip(next_x - x, -0.04, 0.04) if phase == "adjust" else 0.0
        dy = 0.0
        if phase in ("approach", "retry"):
            dy = min(8 / CONTROL_HZ, SEATED + 0.08 - depth)
        elif phase == "withdraw":
            dy = max(-10 / CONTROL_HZ, -1.25 - depth)
        x += dx
        depth += dy
        wrench = yield phase, np.array([dx, dy, 0.0, 0.0])


def classify_geoms(m):
    tags = np.zeros(m.ngeom, dtype=np.int8)
    for j in range(m.ngeom):
        g = m.geom(j)
        if g.contype[0] == 1:
            tags[j] = 4 if g.name.startswith("spring_") else 1
        elif g.contype[0] == 2:
            tags[j] = 2
        elif g.contype[0] == 4:
            tags[j] = 8
    return tags


def run(
    case="retry", protrusion=12.0, port=1, clearance=0.1, offset=None, height=None, search="axial", yaw=0.0
):
    dx, dz, reverse, retries = CASES[case]
    dx = dx if offset is None else offset
    dz = dz if height is None else height
    if not (abs(dx) <= 2 and abs(dz) <= 1):
        raise ValueError("本实验只支持 ±2 mm 横向、±1 mm 高度扰动")
    if search not in ("axial", "moment") or not abs(yaw) <= 10:
        raise ValueError("未知搜索方式或偏航角超过 10°")
    xml = scene_xml(protrusion, port, clearance, reverse)
    m = mj.MjModel.from_xml_string(xml)
    d = initialize(m)
    # Apply initial uncertainty to the hand and the free plug together, before settling.
    a = np.deg2rad(yaw)
    reach = protrusion + JAW_HALF
    shift = np.array([dx + reach * np.sin(a), reach * (1 - np.cos(a)), dz]) * 0.001
    d.qpos[:3] = shift
    d.ctrl[:3] += shift
    d.qpos[3] = d.ctrl[3] = a
    plug_pose = d.joint("plug_free").qpos
    plug_pose[[0, 2]] += np.array([dx, dz]) * 0.001
    mj.mju_mulQuat(plug_pose[3:], np.array([np.cos(a / 2), 0, 0, np.sin(a / 2)]), plug_pose[3:].copy())
    mj.mj_step(m, d, nstep=250)
    rest = []
    for _ in range(100):
        mj.mj_step(m, d)
        rest.append(d.sensordata.copy())
    tare = np.mean(rest, axis=0)
    if np.max(np.std(rest, axis=0)) > 0.05:
        raise RuntimeError("预夹持状态不稳定")
    entry, tip, grip = (d.site(name) for name in (f"entry_{port}", "tip", "grip"))
    tags = classify_geoms(m)
    controller = drive(retries, search)
    next(controller)
    wrench = np.zeros(6)
    rows, commands, events = [], [], []
    start = d.time
    for k in range(1500):
        try:
            phase, delta = controller.send(wrench)
        except StopIteration:
            break
        if not events or phase != events[-1]["phase"]:
            events.append({"t": round(d.time - start, 6), "phase": phase, "previous_window": wrench.tolist()})
        commands.append(delta)
        total = np.zeros(6)
        for _ in range(N):
            d.ctrl[:3] += delta[:3] / (1000 * N)
            d.ctrl[3] += np.deg2rad(delta[3]) / N
            # mj_step evaluates sensors at t before integrating to t+dt. Save that input state.
            time, qpos, qvel = d.time, d.qpos.copy(), d.qvel.copy()
            warm = d.qacc_warmstart.copy()
            mj.mj_step(m, d)
            if d.time <= time or any(w.number for w in d.warning):
                raise RuntimeError("MuJoCo dynamics warning or time reset")
            total += d.sensordata
            pairs = tags[d.contact.geom1] | tags[d.contact.geom2]
            rigid = pairs == 9
            finger = pairs == 3
            pad_ids = d.contact.geom[pairs == 10].ravel()
            pads = np.unique(pad_ids[tags[pad_ids] == 2]).size
            penetration = max(0.0, -np.min(d.contact.dist[rigid | finger], initial=0.0) * 1000)
            error = (tip.xpos - entry.xpos) * 1000
            angle = np.degrees(np.arccos(np.clip((tip.xmat.reshape(3, 3).trace() - 1) / 2, -1, 1)))
            relative = grip.xmat.reshape(3, 3).T @ (tip.xpos - grip.xpos) * 1000
            slip = np.linalg.norm(relative - [0, protrusion + JAW_HALF, 0])
            rows.append(
                (
                    time - start,
                    qpos,
                    qvel,
                    warm,
                    d.ctrl.copy(),
                    d.sensordata.copy(),
                    error,
                    angle,
                    pads,
                    penetration,
                    rigid.sum(),
                    finger.sum(),
                    (pairs == 12).sum(),
                    slip,
                    PHASES.index(phase),
                )
            )
        wrench = total / N - tare
    else:
        raise RuntimeError("trajectory exceeded 12 s")
    log = {name: np.asarray(items) for name, items in zip(FIELDS, zip(*rows), strict=True)}
    log["time_origin_s"] = np.asarray(start)
    log["tare"] = tare
    log["initial_raw"] = rest[-1]
    if not all(np.isfinite(v).all() for v in log.values()):
        raise RuntimeError("non-finite trajectory")
    x, depth, z = log["tip_error_mm"].T
    valid = (log["pad_contacts"] == 2) & (log["slip_mm"] < 0.5) & (log["rigid_penetration_mm"] < 0.15)
    valid &= log["finger_hub_contacts"] == 0
    seated = (np.abs(x) <= 0.20) & (np.abs(z) <= 0.15) & (np.abs(depth - SEATED) <= 0.15)
    seated &= (log["angle_deg"] < 2) & valid
    held = int(np.sum(np.cumprod(seated[::-1])))
    success = bool(held >= FREQ * 0.25 and valid.all() and events[-1]["phase"] == "hold")
    spring = np.flatnonzero(log["spring_contacts"])
    summary = {
        "case": case,
        "search": search,
        "initial_yaw_deg": yaw,
        "protrusion_mm": protrusion,
        "port": port,
        "clearance_mm": clearance,
        "initial_offset_mm": [dx, dz],
        "flipped": reverse,
        "steps": len(rows),
        "duration_s": len(rows) / FREQ,
        "success": success,
        "physics_ok": bool(valid.all()),
        "stable_ms": 1000 * held / FREQ,
        "retries": sum(e["phase"] == "retry" for e in events),
        "max_depth_mm": float(depth.max()),
        "final_tip_mm": log["tip_error_mm"][-1].tolist(),
        "peak_axial_N": float(np.max(log["wrist_wrench_raw"][:, 1] - tare[1])),
        "peak_rigid_penetration_mm": float(log["rigid_penetration_mm"].max()),
        "max_slip_mm": float(log["slip_mm"].max()),
        "min_pads": int(log["pad_contacts"].min()),
        "first_spring_depth_mm": float(depth[spring[0]]) if spring.size else None,
        "events": events,
    }
    return xml, log, np.array(commands), summary


def save(folder, episode):
    xml, log, commands, summary = episode
    folder.mkdir(parents=True, exist_ok=False)
    (folder / "scene.xml").write_text(xml)
    np.savez_compressed(folder / "physics.npz", **log)
    # FINEST's time-major storage, with independent physics and control rates.
    sl = slice(None, None, N)
    # Preserve causality. The wrench at t already depends on the new actuation at t.
    previous = log["wrist_wrench_raw"].reshape(-1, N, 6)[:-1]
    raw = np.vstack([log["initial_raw"], previous[:, -1]])
    processed = np.vstack([np.zeros(6), previous.mean(axis=1) - log["tare"]])
    model = mj.MjModel.from_xml_string(xml)
    xyz = log["qpos"][sl, :3] + model.body("stage").pos
    xyz[:, 2] += model.site("flange").pos[2]
    half = log["qpos"][sl, 3] / 2
    rotation = np.zeros((len(commands), 4))
    rotation[:, 0] = np.cos(half)
    rotation[:, 3] = np.sin(half)
    controls = {
        "timestamp": log["timestamp"][sl, None],
        "stage_pose": log["qpos"][sl, :4],
        "gripper_width": (P["body_width"] * 0.001 + log["qpos"][sl, 4:6].sum(axis=1, keepdims=True)),
        "wrist_wrench_raw": raw,
        "wrist_wrench_processed": processed,
        "wrench_timestamp": log["timestamp"][sl, None] - 1 / FREQ,
        "eef_pos": xyz,
        "eef_quat_wxyz": rotation,
        "wrist_wrench_tare": np.broadcast_to(log["tare"], raw.shape),
        "delta_xyz_rz_mm_deg": commands,
    }
    store = ZarrEpisodeStore.create_empty(storage=zarr.DirectoryStore(str(folder / "control.zarr")))
    store.append_episode(controls)
    assert store.total_steps == len(commands) and all(
        np.array_equal(store.data[k][:], v) for k, v in controls.items()
    )
    write_json(
        folder / "episode.json",
        dict(
            schema="horizontal_usb.v1",
            mujoco=mj.__version__,
            physics_hz=FREQ,
            control_hz=CONTROL_HZ,
            phases=PHASES,
            dimensions=D,
            stage_frame="world_aligned_translation_from_xml_origin_m_and_yaw_rad",
            wrench="Fx Fy Fz Tx Ty Tz at ft site in N and Nm, simulated axes",
            controller="previous 8 ms mean wrench minus tare and integrated commands",
            **summary,
        ),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, default="retry")
    parser.add_argument("--port", type=int, choices=(0, 1, 2), default=1)
    parser.add_argument("--protrusion", type=float, default=12.0)
    parser.add_argument("--offset", type=float)
    parser.add_argument("--height", type=float)
    parser.add_argument("--clearance", type=float, default=0.10)
    parser.add_argument("--search", choices=("axial", "moment"), default="axial")
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    target = args.output or HERE / "outputs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    episode = run(
        args.case, args.protrusion, args.port, args.clearance, args.offset, args.height, args.search, args.yaw
    )
    save(target, episode)
    print(target)
    print(json.dumps(episode[-1], indent=2))


if __name__ == "__main__":
    main()
