"""USB-A kinematic collision scans. Run from FINEST with the Phase 0 environment."""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import imageio.v3 as iio
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2] / "FINEST"
sys.path.insert(0, str(ROOT))
from envs.tasks import BackendId, create_cpu_environment, resolve_task
from script.diagnose.diagnose_connector_geometry import _pair_contact_metrics

ASSET = "usb_a_clearance_0p5mm_rect_fixture_rlscale1p5_v3"
OUT = Path(__file__).resolve().parent / "outputs" / "geometry"


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    env = create_cpu_environment(
        resolve_task("connector_insert", ASSET, BackendId.CPU_SB3),
        policy_mode=True,
        render_mode=None,
        image_obs=False,
        randomize=False,
        seed=0,
        asset_id=ASSET,
    )
    try:
        env.reset(seed=0)
        state = env.unwrapped
        model, data = state.model, state.data
        socket = data.xpos[state._socket_body_id].copy()
        rotation = Rotation.from_matrix(data.xmat[state._socket_body_id].reshape(3, 3))
        entry = float(
            state._socket_top_local_z - model.site_pos[state.peg_tip_site_id, 2]
        )
        original = data.qpos.copy()
        q = state._peg_qpos_adr
        v = state._peg_qvel_adr

        def pose(x_mm: float, y_mm: float, yaw: float, depth_mm: float) -> None:
            data.qpos[:] = original
            data.qpos[q : q + 3] = socket + rotation.apply(
                [x_mm / 1000, y_mm / 1000, entry - depth_mm / 1000]
            )
            data.qpos[q + 3 : q + 7] = (
                rotation * Rotation.from_euler("z", yaw, degrees=True)
            ).as_quat(scalar_first=True)
            data.qvel[v : v + 6] = 0
            mujoco.mj_forward(model, data)

        def metrics() -> dict:
            count, penetration = _pair_contact_metrics(state)
            pairs = set()
            for contact in data.contact[: data.ncon]:
                g1, g2 = int(contact.geom1), int(contact.geom2)
                if {int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])} == {
                    state._peg_body_id,
                    state._socket_body_id,
                }:
                    pairs.add((model.geom(g1).name, model.geom(g2).name))
            return {
                "contact_count": count,
                "penetration_mm": penetration * 1000,
                "pair_names": json.dumps(sorted(pairs)),
            }

        rows = []
        for yaw in (0.0, 2.0, 5.0, 10.0):
            for axis in ("x", "y"):
                for offset in (
                    -1.0,
                    -0.5,
                    -0.3,
                    -0.25,
                    -0.1,
                    0.0,
                    0.1,
                    0.25,
                    0.3,
                    0.5,
                    1.0,
                ):
                    for depth in np.linspace(0.0, entry * 1000, 19):
                        pose(
                            offset if axis == "x" else 0.0,
                            offset if axis == "y" else 0.0,
                            yaw,
                            float(depth),
                        )
                        rows.append(
                            dict(
                                axis=axis,
                                offset_mm=offset,
                                yaw_deg=yaw,
                                depth_mm=float(depth),
                                **metrics(),
                            )
                        )
        assert len(rows) == 4 * 2 * 11 * 19
        assert all(np.isfinite(row["penetration_mm"]) for row in rows)
        with (OUT / "xy_depth_yaw.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

        geoms = []
        for g in range(model.ngeom):
            if model.geom_bodyid[g] not in (state._peg_body_id, state._socket_body_id):
                continue
            geoms.append(
                {
                    "name": model.geom(g).name,
                    "body": model.body(int(model.geom_bodyid[g])).name,
                    "type": int(model.geom_type[g]),
                    "group": int(model.geom_group[g]),
                    "contype": int(model.geom_contype[g]),
                    "conaffinity": int(model.geom_conaffinity[g]),
                    "friction": model.geom_friction[g].tolist(),
                    "solref": model.geom_solref[g].tolist(),
                    "solimp": model.geom_solimp[g].tolist(),
                }
            )
        summary = {
            "asset_id": ASSET,
            "entry_root_z_mm": entry * 1000,
            "samples": len(rows),
            "geometry": geoms,
            "cases": [],
        }
        for axis in ("x", "y"):
            for offset in (0.0, 0.1, 0.25, 0.3, 0.5, 1.0):
                for yaw in (0.0, 2.0, 5.0, 10.0):
                    chosen = [
                        r
                        for r in rows
                        if r["axis"] == axis
                        and r["offset_mm"] == offset
                        and r["yaw_deg"] == yaw
                    ]
                    colliding = [r for r in chosen if r["penetration_mm"] > 0.001]
                    summary["cases"].append(
                        {
                            "axis": axis,
                            "offset_mm": offset,
                            "yaw_deg": yaw,
                            "first_penetrating_depth_mm": colliding[0]["depth_mm"]
                            if colliding
                            else None,
                            "max_penetration_mm": max(
                                r["penetration_mm"] for r in chosen
                            ),
                        }
                    )
        (OUT / "xy_summary.json").write_text(json.dumps(summary, indent=2) + "\n")

        # Render the actual compiled collision geoms, with visibility-only recoloring.
        rgba = model.geom_rgba.copy()
        materials = model.geom_matid.copy()
        try:
            model.geom_rgba[:, 3] = 0
            for g in range(model.ngeom):
                if model.geom_group[g] == 3 and model.geom_bodyid[g] in (
                    state._peg_body_id,
                    state._socket_body_id,
                ):
                    model.geom_rgba[g] = (
                        [1.0, 0.45, 0.05, 1.0]
                        if model.geom_bodyid[g] == state._peg_body_id
                        else [0.1, 0.55, 0.8, 0.65]
                    )
                    model.geom_matid[g] = -1
            option = mujoco.MjvOption()
            option.geomgroup[:] = 0
            option.geomgroup[3] = 1
            option.sitegroup[:] = 0
            camera = mujoco.MjvCamera()
            camera.lookat[:] = socket + rotation.apply([0.0, 0.0, 0.025])
            camera.distance = 0.16
            camera.azimuth = 135
            with mujoco.Renderer(model, height=480, width=640) as renderer:
                for name, x, y, yaw, depth in (
                    ("aligned", 0.0, 0.0, 0.0, 8.0),
                    ("offset_y", 0.0, 0.5, 0.0, 8.0),
                    ("yaw5", 0.0, 0.0, 5.0, 8.0),
                    ("above", 0.0, 0.0, 0.0, -3.0),
                ):
                    pose(x, y, yaw, depth)
                    for view, elevation in (("oblique", -25), ("top", -89)):
                        camera.elevation = elevation
                        renderer.update_scene(data, camera=camera, scene_option=option)
                        iio.imwrite(
                            OUT / f"collision_{name}_{view}.png", renderer.render()
                        )
                pose(0.0, 0.0, 0.0, -3.0)
                model.geom_rgba[model.geom_bodyid == state._peg_body_id, 3] = 0
                camera.lookat[:] = socket + rotation.apply([0.0, 0.0, 0.012])
                camera.distance = 0.09
                camera.elevation = -89
                renderer.update_scene(data, camera=camera, scene_option=option)
                iio.imwrite(OUT / "collision_socket_only_top.png", renderer.render())
        finally:
            model.geom_rgba[:] = rgba
            model.geom_matid[:] = materials
        print(json.dumps({"samples": len(rows), "output": str(OUT)}, indent=2))
    finally:
        env.close()


def dynamic() -> None:
    """Run the official diagnostic sequentially, bypassing its broken console call."""
    from script.diagnose.diagnose_connector_dynamic_yaw_sweep import (
        _plot,
        _write_summary,
        run_yaw_case,
    )

    destination = OUT / "official_dynamic_recovered"
    destination.mkdir(parents=True, exist_ok=True)
    rows = []
    for yaw in (0.0, 2.0, 5.0, 10.0):
        row = run_yaw_case(ASSET, yaw, 0, 100, 320, 80, 0.012, -0.004, 0.20)
        rows.append(row)
        print(json.dumps(row), flush=True)
    with (destination / "dynamic_yaw_sweep.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (destination / "dynamic_yaw_sweep.json").write_text(
        json.dumps(rows, indent=2) + "\n"
    )
    _plot(rows, destination / "dynamic_yaw_sweep.png")
    _write_summary(rows, destination / "summary.md")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--dynamic", action="store_true")
    args = parser.parse_args()
    dynamic() if args.dynamic else main()
