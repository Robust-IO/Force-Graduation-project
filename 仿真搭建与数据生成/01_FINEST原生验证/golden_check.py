"""Independent diagnosis using unchanged official golden inputs and tolerances."""

import importlib.util
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
module_path = Path("test/envs/test_rl_trajectory_golden.py")
spec = importlib.util.spec_from_file_location("official_golden", module_path)
official = importlib.util.module_from_spec(spec)
spec.loader.exec_module(official)
golden = json.loads(official.GOLDEN_PATH.read_text())


def differences(actual, expected, path):
    if isinstance(expected, dict):
        if set(actual) != set(expected):
            return [{"path": path, "keys_mismatch": True}]
        return [
            error
            for key in expected
            for error in differences(actual[key], expected[key], f"{path}.{key}")
        ]
    try:
        official._assert_nested_equal(actual, expected, path=path)
        return []
    except AssertionError:
        result = {"path": path}
        if isinstance(expected, (list, float)):
            left, right = np.asarray(actual), np.asarray(expected)
            delta = np.abs(left - right)
            mask = ~np.isclose(left, right, rtol=1e-6, atol=1e-6, equal_nan=True)
            result.update(
                max_abs=float(np.max(delta)),
                failed_indices=np.argwhere(mask).tolist(),
                actual=left[mask].tolist() if left.ndim else float(left),
                expected=right[mask].tolist() if right.ndim else float(right),
            )
        else:
            result.update(actual=actual, expected=expected)
        return [result]


print(
    json.dumps(
        {"numpy": np.__version__, "coretype": os.environ.get("OPENBLAS_CORETYPE")}
    )
)
saved = {}
for task_id, relative_path in official.PROFILE_PATHS.items():
    _, source = official.compose_profile(official.ROOT / "config" / relative_path)
    config = official.resolved_config(
        official.structure_single_arm_config("train", source)
    )
    env = official.make_single_arm_environment(
        seed=int(golden["seed"]),
        camera_keys=("front",),
        render_mode=None,
        environment_config=config["environment"],
        policy_config=config["policy"],
    )
    try:
        obs, info = env.reset(seed=int(golden["seed"]))
        reset = official._plain(obs)
        expected = golden["tasks"][task_id]
        errors = differences(reset, expected["reset_observation"], "reset_observation")
        errors += differences(
            official._plain(info), expected["reset_info"], "reset_info"
        )
        for index, (action, expected_step) in enumerate(
            zip(
                np.asarray(golden["actions"], dtype=np.float32),
                expected["steps"],
                strict=True,
            )
        ):
            obs, reward, terminated, truncated, info = env.step(action)
            actual = {
                "observation": official._plain(obs),
                "reward": float(reward),
                "terminated": bool(terminated),
                "truncated": bool(truncated),
                "info": official._plain(info),
            }
            errors += differences(actual, expected_step, f"steps[{index}]")
        saved[task_id] = {
            "pass": not errors,
            "failures": errors,
            "actions": len(golden["actions"]),
        }
        print(json.dumps({task_id: saved[task_id]}), flush=True)
    finally:
        env.close()
print("SUMMARY", json.dumps({k: v["pass"] for k, v in saved.items()}))
