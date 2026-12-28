"""Official CPU USB-A scene, four views and ten-seed pregrasp diagnostics."""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REPO = ROOT / "FINEST"
OUT = Path(__file__).resolve().parent / "outputs" / "scene"
PROFILE = "config/connector_insert/sb3/usb_a_phase_episode_noise_5deg_5m/train.yaml"


def make_environment():
    from envs.rl.common.profile import compose_profile
    from envs.rl.sb3.config import structure_single_arm_config
    from envs.rl.sb3.environment import make_single_arm_environment

    _, raw = compose_profile(PROFILE, expected_mode="train")
    cfg = structure_single_arm_config("train", raw)
    if cfg.task_mode != "insert_only":
        raise ValueError("This check requires the official insert_only profile")
    env = make_single_arm_environment(
        seed=0,
        camera_keys=("front", "wrist"),
        render_mode=None,
        environment_config=cfg.environment,
        policy_config=cfg.policy,
    )
    return env, cfg


def relative_grasp(env):
    rotation = env.data.site_xmat[env.pinch_site_id].reshape(3, 3)
    return rotation.T @ (
        env.data.site_xpos[env.peg_grasp_site_id]
        - env.data.site_xpos[env.pinch_site_id]
    )


def camera_views(env):
    import mujoco
    import numpy as np

    tip = env.data.site_xpos[env.peg_tip_site_id]
    socket = env.data.site_xpos[env.socket_site_id]
    center = (tip + socket) / 2
    views = {"third_person": "front", "wrist": "handcam_rgb"}
    for name, azimuth, elevation in (
        ("connector_side", 90.0, -15.0),
        ("top", 90.0, -90.0),
    ):
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = center
        cam.distance = max(0.20, float(np.linalg.norm(tip - socket)) * 3)
        cam.azimuth, cam.elevation = azimuth, elevation
        views[name] = cam
    return views


def save_views(env):
    import imageio.v3 as iio
    import mujoco
    import numpy as np

    views = camera_views(env)
    renderer = mujoco.Renderer(env.model, height=480, width=640)
    frames = []
    try:
        for name, camera in views.items():
            renderer.update_scene(env.data, camera=camera)
            if name == "top":
                iio.imwrite(OUT / "top_with_robot.png", renderer.render())
                # Diagnostic view only: hide robot geoms while leaving physics untouched.
                for geom in renderer.scene.geoms[: renderer.scene.ngeom]:
                    if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and geom.objid >= 0:
                        body = int(env.model.geom_bodyid[geom.objid])
                        while body:
                            if env.model.body(body).name == "link0":
                                geom.rgba[3] = 0.0
                                break
                            body = int(env.model.body_parentid[body])
            frame = renderer.render().copy()
            if frame.shape != (480, 640, 3) or float(frame.std()) < 1:
                raise RuntimeError(f"Invalid rendered view {name}")
            iio.imwrite(OUT / f"{name}.png", frame)
            frames.append(frame)
        iio.imwrite(
            OUT / "four_views.png",
            np.concatenate(
                [
                    np.concatenate(frames[:2], axis=1),
                    np.concatenate(frames[2:], axis=1),
                ],
                axis=0,
            ),
        )
    finally:
        renderer.close()


def diagnostics(env, seconds):
    import numpy as np

    rows = []
    for seed in range(10):
        env.reset(seed=seed)
        initial = relative_grasp(env)
        initial_pinch = env.data.site_xpos[env.pinch_site_id].copy()
        start_time = float(env.data.time)
        max_drift = 0.0
        max_pinch = 0.0
        reasons = []
        action = np.zeros(env.action_space.shape, dtype=np.float32)
        steps = int(np.ceil(seconds / env.control_dt))
        last_info = {}
        for step in range(steps):
            _obs, reward, terminated, truncated, info = env.step(action)
            last_info = info
            max_drift = max(
                max_drift, float(np.linalg.norm(relative_grasp(env) - initial))
            )
            max_pinch = max(
                max_pinch,
                float(
                    np.linalg.norm(
                        env.data.site_xpos[env.pinch_site_id] - initial_pinch
                    )
                ),
            )
            if not np.all(np.isfinite(env.data.qpos)) or not np.isfinite(reward):
                reasons.append("nonfinite state or reward")
            if info.get("invalid_physics"):
                reasons.append(str(info.get("invalid_physics_reason")))
            if terminated or truncated:
                reasons.append(f"early episode end at step {step + 1}")
                break
        row = {
            "seed": seed,
            "steps": step + 1,
            "sim_seconds": float(env.data.time) - start_time,
            "initial_grasp_gap_m": float(np.linalg.norm(initial)),
            "max_relative_grasp_drift_m": max_drift,
            "max_pinch_motion_m": max_pinch,
            "final_grasp_gap_m": float(np.linalg.norm(relative_grasp(env))),
            "contact_count": int(env.data.ncon),
            "invalid_reasons": reasons,
            "stable_2mm": bool(max_drift < 0.002 and not reasons),
            "info": {
                k: last_info.get(k)
                for k in (
                    "pinch_to_grasp_dist",
                    "finger_peg_max_penetration",
                    "peg_socket_max_penetration",
                    "hand_socket_max_penetration",
                    "peg_tilt_deg",
                    "succeed",
                    "strict_success",
                )
            },
        }
        rows.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)
    return rows


def viewer(env, seconds):
    import mujoco.viewer
    import numpy as np

    env.reset(seed=0)
    action = np.zeros(env.action_space.shape, dtype=np.float32)
    start = time.monotonic()
    existing = set(threading.enumerate())
    with mujoco.viewer.launch_passive(env.model, env.data) as window:
        workers = set(threading.enumerate()) - existing
        window.cam.lookat[:] = env.data.site_xpos[env.socket_site_id]
        window.cam.distance, window.cam.azimuth, window.cam.elevation = (
            0.9,
            135.0,
            -25.0,
        )
        frozen = False
        while window.is_running() and (
            seconds == 0 or time.monotonic() - start < seconds
        ):
            before = time.monotonic()
            if not frozen:
                _, _, terminated, truncated, _ = env.step(action)
                frozen = terminated or truncated
            window.sync()
            time.sleep(max(0.0, env.control_dt - (time.monotonic() - before)))
    # Wait for passive viewer teardown before Python runs glfw.terminate at exit.
    for worker in workers:
        worker.join(timeout=3)
        if worker.is_alive():
            raise RuntimeError("viewer thread did not exit")
    return time.monotonic() - start


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--viewer-only",
        action="store_true",
        help="Display without overwriting validation results",
    )
    parser.add_argument(
        "--viewer", action="store_true", help="Open interactive MuJoCo viewer"
    )
    parser.add_argument(
        "--viewer-seconds",
        type=float,
        default=5.0,
        help="0 keeps viewer open until closed",
    )
    parser.add_argument("--hold-seconds", type=float, default=2.0)
    args = parser.parse_args()
    if args.viewer_seconds < 0 or args.hold_seconds <= 0:
        parser.error("Durations must be positive (viewer allows 0)")
    if Path.cwd().resolve() != REPO.resolve():
        parser.error(f"Run from {REPO}")
    os.environ.setdefault(
        "MUJOCO_GL", "glfw" if args.viewer or args.viewer_only else "egl"
    )
    sys.path.insert(0, str(REPO))
    OUT.mkdir(parents=True, exist_ok=True)
    env, cfg = make_environment()
    try:
        if args.viewer_only:
            print("Viewer seconds:", viewer(env, args.viewer_seconds))
            return
        env.reset(seed=0)
        save_views(env)
        rows = diagnostics(env, args.hold_seconds)
        summary = {
            "profile": PROFILE,
            "asset_id": env.asset_id,
            "robot_id": env.robot_id,
            "task_mode": str(cfg.task_mode),
            "physics_dt": env.physics_dt,
            "control_dt": env.control_dt,
            "views": list(camera_views(env)),
            "top_note": "top.png hides Panda robot geoms for diagnosis; top_with_robot.png is unmodified",
            "seeds": rows,
        }
        if args.viewer:
            summary["viewer_wall_seconds"] = viewer(env, args.viewer_seconds)
        (OUT / "scene_report.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n"
        )
        print(f"Saved scene evidence to {OUT}")
    finally:
        env.close()


if __name__ == "__main__":
    main()
