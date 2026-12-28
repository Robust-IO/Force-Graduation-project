"""Read back only artifacts produced by expert_smoke.sh."""

import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))

import numpy as np


def checkpoint(root, steps):
    from stable_baselines3.common.save_util import load_from_zip_file

    run = root / "run"
    for name in ("model.zip", "vecnormalize.pkl", "params.yaml", "run_manifest.json"):
        assert (run / name).is_file(), name
    data, params, _ = load_from_zip_file(run / "model.zip", device="cpu")
    assert data["num_timesteps"] == steps, data["num_timesteps"]
    assert params
    result = {"num_timesteps": data["num_timesteps"], "parameter_groups": list(params)}
    (root / f"checkpoint_{steps}.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)


def evaluation(root):
    import av

    rows = list(csv.DictReader((root / "eval/eval_metrics.csv").open()))
    assert len(rows) == 16
    assert {row["policy"] for row in rows} == {"trained"}
    assert {row["asset_id"] for row in rows} == {
        "usb_a_clearance_0p5mm_rect_fixture_rlscale1p5_v3"
    }
    videos = {}
    for name in ("trained_front", "trained_wrist"):
        with av.open(str(root / "eval" / f"{name}.mp4")) as video:
            videos[name] = sum(1 for _ in video.decode(video=0))
            assert videos[name] == len(rows)
    result = {
        "steps": len(rows),
        "videos": videos,
        "success_steps": sum(row["is_success"] == "True" for row in rows),
        "invalid_physics_steps": sum(row["invalid_physics"] == "True" for row in rows),
    }
    (root / "evaluation_readback.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)


def prepare(root):
    import yaml

    config = yaml.safe_load(Path("config/benchmark/collect.yaml").read_text())
    config["collection"].update(
        target_success_episodes=1,
        max_attempts=2,
        max_steps_per_attempt=16,
        num_workers=1,
        egl_device_ids=[0],
        resume=False,
        reset_protocol_override=None,
    )
    (root / "collect.yaml").write_text(yaml.safe_dump(config, sort_keys=False))


def dataset(root):
    import av
    import zarr

    summaries = list((root / "data").rglob("collection_summary.json"))
    assert len(summaries) == 1, summaries
    summary = json.loads(summaries[0].read_text())
    assert 1 <= summary["total_attempts"] <= 2
    episodes = sorted(summaries[0].parent.glob("failure/attempt_*/meta.json"))
    episodes += sorted(summaries[0].parent.glob("success/episode_*/meta.json"))
    assert len(episodes) == summary["total_attempts"]
    result = {"collection": summary, "episodes": []}
    for meta_file in episodes:
        directory = meta_file.parent
        meta = json.loads(meta_file.read_text())
        store = zarr.open(str(directory / "replay.zarr"), mode="r")
        arrays = store["data"]
        n = meta["steps"]
        assert 0 < n <= 16
        shapes = {key: list(arrays[key].shape) for key in arrays.array_keys()}
        assert all(shape[0] == n for shape in shapes.values())
        for field, dim in (
            ("wrist_wrench_raw", 6),
            ("wrist_wrench_processed", 6),
            ("joint_pos", 7),
            ("eef_pos", 3),
            ("eef_quat_wxyz", 4),
            ("demonstration_action", 7),
        ):
            assert shapes[field] == [n, dim], (field, shapes[field])
            assert np.isfinite(arrays[field][:]).all()
        np.testing.assert_allclose(
            arrays["timestamp"][:].reshape(-1), np.arange(n) * meta["control_dt"]
        )
        video_frames = {}
        for camera in meta["camera_names"]:
            with av.open(str(directory / "videos" / f"{camera}.mp4")) as video:
                frames = list(video.decode(video=0))
                assert len(frames) == n
                assert frames[0].to_ndarray(format="rgb24").shape[-1] == 3
                video_frames[camera] = len(frames)
        assert len((directory / "step_info.jsonl").read_text().splitlines()) == n
        result["episodes"].append(
            {
                "path": str(directory),
                "stable_success": meta["stable_success"],
                "termination_reason": meta["termination_reason"],
                "steps": n,
                "control_dt": meta["control_dt"],
                "shapes": shapes,
                "video_frames": video_frames,
            }
        )
    (root / "readback.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "action", choices=["checkpoint", "evaluation", "prepare", "dataset"]
    )
    parser.add_argument("root", type=Path)
    parser.add_argument("steps", type=int, nargs="?")
    args = parser.parse_args()
    if args.action == "checkpoint":
        checkpoint(args.root, args.steps)
    elif args.action == "evaluation":
        evaluation(args.root)
    elif args.action == "prepare":
        prepare(args.root)
    else:
        dataset(args.root)
