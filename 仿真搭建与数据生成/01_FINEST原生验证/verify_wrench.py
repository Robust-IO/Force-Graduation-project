"""Deterministic USB-A contact probes, starting from FINEST's dynamic yaw diagnostic."""

import csv
import json
import sys
from pathlib import Path
from unittest.mock import patch

import imageio.v2 as iio
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "FINEST"))
from script.diagnose.diagnose_connector_dynamic_yaw_sweep import (
    DEFAULT_ASSET_ID,
    _make_environment,
)

OUT = HERE / "outputs" / "wrench"
LABELS = ("Fx", "Fy", "Fz", "Tx", "Ty", "Tz")
# Selected diagnostic cases, not a randomized success-rate evaluation.
# Initial X offset (mm), X action bias, XY gain/mm, final desired depth (mm), initial yaw (deg)
CASES = {
    "static": (0, 0, 0.14, 0, 0),
    "free": (0, 0, 0.14, 0, 0),
    "direct": (0, 0, 0.14, 20, 0),
    "adjust": (0.65, 0.02, 0.10, 18.6, 0),
    "blocked": (1.5, 0.05, 0.12, 20, 0),
    "angle": (0, 0, 0.14, 20, 5),
    "retry": (1.5, 0.05, 0.12, 20, 0),
}


def reference(case, k):
    offset, _bias, _gain, final, _yaw = CASES[case]
    if case == "static":
        return 0.0, 20.0, "hold"
    if case == "free":
        return 0.0, np.interp(k, [0, 80, 140, 230], [20, 6, 6, 20]), "free"
    retry = case == "retry"
    if retry:
        z = np.interp(
            k,
            [0, 80, 135, 160, 215, 250, 406, 490],
            [20, 3, -2, -2, 5, 5, -final, -final],
        )
    else:
        z = np.interp(k, [0, 80, 135, 160, 335, 490], [20, 3, -2, -2, -final, -final])
    x = np.interp(
        k, [0, 55, 195 if retry else 160, 245 if retry else 210], [0, offset, offset, 0]
    )
    if case == "blocked":
        x = np.interp(k, [0, 55], [0, offset])
        z = max(z, -2.0)
    if k < 80:
        phase = "approach"
    elif k < 161 or case == "blocked":
        phase = "probe"
    elif retry and k < 196:
        phase = "withdraw"
    elif (retry and k < 250) or (case == "adjust" and k < 211):
        phase = "align"
    else:
        phase = "insert"
    return x, z, phase


def fields(prefix, values, names=LABELS):
    return {
        prefix + key: float(value) for key, value in zip(names, values, strict=True)
    }


def save_csv(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run(case):
    OUT.mkdir(parents=True, exist_ok=True)
    _, bias, gain, _, yaw = CASES[case]
    gym = _make_environment(DEFAULT_ASSET_ID, yaw, 0)
    env = gym.unwrapped
    renderer = video = None
    rows, physics = [], []
    stable = 0
    try:
        gym.reset(seed=0)
        m, d = env.model, env.data
        start = d.time
        entry = d.site_xpos[env.socket_entry_site_id].copy()
        tip = d.site_xpos[env.peg_tip_site_id]
        sid = m.site("attachment_site").id
        pair = {env._peg_body_id, env._socket_body_id}
        names = [
            m.geom(j).name.replace(DEFAULT_ASSET_ID + "_", "") or str(j)
            for j in range(m.ngeom)
        ]
        previous = np.zeros(6)
        tare = env.rollout_snapshot().wrist_wrench_tare.astype(float)
        alpha = env._wrist_wrench_config["ema_alpha"]
        if case == "retry":
            renderer = mujoco.Renderer(m, height=480, width=640)
            camera = mujoco.MjvCamera()
            camera.lookat[:] = entry + [0, 0, 0.01]
            camera.distance, camera.azimuth, camera.elevation = 0.151, 110.0, -17.0
            video = iio.get_writer(
                OUT / "retry.mp4", fps=25, codec="libx264", quality=8
            )
        real_step = mujoco.mj_step

        def sample_step(model, data):
            # Record after each unchanged MuJoCo integration call, never edit qpos or contacts.
            real_step(model, data)
            raw = np.concatenate(
                [
                    d.sensor("panda/wrist_force").data,
                    d.sensor("panda/wrist_torque").data,
                ]
            )
            pairs = []
            for c in d.contact:
                if {m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]} == pair:
                    pairs.append(names[c.geom1] + ":" + names[c.geom2])
            physics.append(
                dict(
                    step=k,
                    time_s=d.time - start,
                    pairs=";".join(sorted(set(pairs))),
                    contacts=len(pairs),
                    **fields("raw_", raw),
                )
            )

        with patch.object(mujoco, "mj_step", sample_step):
            for k in range({"static": 150, "free": 250, "blocked": 190}.get(case, 500)):
                x, z, phase = reference(case, k)
                error = (entry - tip) * 1000 + [x, 0, z]
                action = np.zeros(6)
                action[:3] = np.clip(
                    error * np.array([gain, gain, 0.08]) + [bias, 0.012, 0], -0.23, 0.23
                )
                _, reward, term, trunc, info = gym.step(action)
                snap = env.rollout_snapshot()
                raw = env._raw_wrist_wrench()
                previous = alpha * (raw - tare) + (1 - alpha) * previous
                actual = snap.wrist_wrench_processed
                assert np.allclose(actual, previous, atol=2e-6)
                assert np.allclose(
                    snap.wrist_wrench_raw, [physics[-1]["raw_" + f] for f in LABELS]
                )
                assert np.isfinite(np.r_[raw, actual, snap.eef_pos]).all()
                rot = d.site_xmat[sid].reshape(3, 3)
                sub = physics[-env._n_substeps :]
                contacts = max(t["contacts"] for t in sub)
                stable = (
                    stable + 1
                    if info["strict_success"] and not info["invalid_physics"]
                    else 0
                )
                row = dict(
                    step=k,
                    time_s=d.time - start,
                    phase=phase,
                    ref_x_mm=x,
                    ref_z_mm=z,
                    dx_mm=(tip[0] - entry[0]) * 1000,
                    dy_mm=(tip[1] - entry[1]) * 1000,
                    depth_mm=(entry[2] - tip[2]) * 1000,
                    contacts=contacts,
                    penetration_mm=info["peg_socket_max_penetration"] * 1000,
                    pinch_gap_mm=info["pinch_to_grasp_dist"] * 1000,
                    yaw_deg=info["signed_yaw_error_deg"],
                    force_N=info["wrist_force_norm"],
                    torque_Nm=info["wrist_torque_norm"],
                    reward=reward,
                    success=int(info["is_success"]),
                    strict=int(info["strict_success"]),
                    invalid=int(info["invalid_physics"]),
                    **fields("raw_", raw),
                    **fields("tare_", tare),
                    **fields("ema_", actual),
                    **fields("world_", np.r_[rot @ actual[:3], rot @ actual[3:]]),
                    **fields("act_", action, "xyzXYZ"),
                    **fields("applied_", snap.applied_action, "xyzXYZ"),
                )
                for name, values in (
                    ("tcp", np.r_[snap.eef_pos, snap.eef_quat_wxyz]),
                    ("peg", snap.held_pose_wxyz),
                    ("socket", snap.fixed_pose_wxyz),
                ):
                    row.update(
                        fields(
                            name + "_", values, ["x", "y", "z", "qw", "qx", "qy", "qz"]
                        )
                    )
                rows.append(row)
                if video and k % 2 == 0:
                    renderer.update_scene(d, camera=camera)
                    video.append_data(renderer.render())
                    if k in (0, 146, 230, 330, 420):
                        iio.imwrite(OUT / f"retry_{k}.png", renderer.render())
                if term or trunc or stable >= 30:
                    break
        assert len(physics) == len(rows) * env._n_substeps
        save_csv(OUT / f"{case}.csv", rows)
        save_csv(OUT / f"{case}_physics.csv", physics)
        contact = [r for r in rows if r["contacts"]]
        summary = {
            "case": case,
            "steps": len(rows),
            "physics_samples": len(physics),
            "dt": env.control_dt,
            "physics_dt": env.physics_dt,
            "contacts": len(contact),
            "strict_streak": stable,
            "first_contact": contact[0]["step"] if contact else None,
            "first_success": next((r["step"] for r in rows if r["success"]), None),
            "invalid": info["invalid_physics_reason"],
            "tare": tare.tolist(),
            "alpha": alpha,
            "held_mass_kg": m.body_mass[env._peg_body_id],
            "final_depth_mm": rows[-1]["depth_mm"],
        }
        for key in (
            "force_N",
            "torque_Nm",
            "depth_mm",
            "penetration_mm",
            "pinch_gap_mm",
        ):
            summary["peak_" + key] = max(row[key] for row in rows)
        (OUT / f"{case}.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary), flush=True)
    finally:
        if video:
            video.close()
        if renderer:
            renderer.close()
        gym.close()


if __name__ == "__main__":
    for name in sys.argv[1:] or CASES:
        run(name)
