#!/usr/bin/env bash
# Run in the FINEST checkout with the project's finest Pixi environment.
set -euo pipefail
log="${FINEST_OUTPUT_ROOT:?}/logs"
mkdir -p "$log"
python - <<'PY' | tee "$log/versions.txt"
import os, sys
from importlib.metadata import version
print(sys.version)
for pkg in ("mujoco", "torch", "numpy", "stable-baselines3", "sb3-contrib", "gymnasium", "zarr", "av"):
    print(pkg, version(pkg))
print("MUJOCO_GL", os.environ["MUJOCO_GL"])
PY
git rev-parse HEAD >> "$log/versions.txt"
python -m pip check | tee "$log/pip-check.log"
git diff --check
python -m ruff check --no-cache benchmark envs policy script test finest_runtime.py | tee "$log/ruff.log"
for profile in regular_insert/sb3/default connector_insert/sb3/usb_a_phase_episode_noise_5deg_5m; do
    python -m script.rl.train --config "config/$profile/train.yaml" training.device=cpu --resolve > "$log/${profile##*/}.log" 2>&1
done
for asset in square usb_a; do
    python -m script.smoke.smoke_finest_asset_env --asset-id "${asset}_clearance_0p5mm_rect_fixture_rlscale1p5_v3" --steps 5 --camera front --out "$log/$asset.png" > "$log/$asset.log" 2>&1
done
python -m pytest -q -rs -p no:cacheprovider test/envs test/benchmark test/script test/policy/test_policy_action_execution.py --junitxml="$log/cpu.xml" > "$log/pytest.log" 2>&1
tail -1 "$log/pytest.log"
