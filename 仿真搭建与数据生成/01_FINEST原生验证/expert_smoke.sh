#!/usr/bin/env bash
# Run under the approved Pixi environment, from the FINEST repository root.
set -euo pipefail
[[ -f config/benchmark/collect.yaml ]] || { echo "Run from FINEST root" >&2; exit 2; }
VERIFY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
EXPERT_ROOT="${VERIFY_ROOT}/outputs/expert"
[[ ! -e "${EXPERT_ROOT}/run" ]] || { echo "Existing smoke run found; preserve it before a new smoke run" >&2; exit 2; }
mkdir -p "${EXPERT_ROOT}"
export FINEST_DATA_ROOT="${EXPERT_ROOT}/data"
export FINEST_OUTPUT_ROOT="${EXPERT_ROOT}/runtime"
export WANDB_MODE=disabled WANDB_DISABLED=true OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MUJOCO_GL="${MUJOCO_GL:-egl}" PYTHONUNBUFFERED=1
PROFILE=config/connector_insert/sb3/usb_a_phase_episode_noise_5deg_5m
COMMON=(
  "run.dir='${EXPERT_ROOT}/run'"
  training.total_timesteps=16 training.max_total_timesteps=32
  training.num_envs=1 training.vec_env=dummy training.device=cpu
  algorithm.n_steps=16 algorithm.batch_size=16 algorithm.n_epochs=1
  'policy.actor_layers=[32]' 'policy.critic_layers=[32]'
  policy.recurrent.hidden_size=32 policy.recurrent.num_layers=1
  checkpoint.every_timesteps=16 eval_video.enabled=false wandb.mode=disabled
)
python -m script.rl.train --config "${PROFILE}/train.yaml" "${COMMON[@]}" --resolve > "${EXPERT_ROOT}/resolved_train.txt"
python -m script.rl.train --config "${PROFILE}/train.yaml" "${COMMON[@]}" 2>&1 | tee "${EXPERT_ROOT}/train16.log"
python "${VERIFY_ROOT}/expert_readback.py" checkpoint "${EXPERT_ROOT}" 16
python -m script.rl.train --config "${PROFILE}/train.yaml" "${COMMON[@]}" run.resume=true 2>&1 | tee "${EXPERT_ROOT}/resume32.log"
python "${VERIFY_ROOT}/expert_readback.py" checkpoint "${EXPERT_ROOT}" 32
python -m script.rl.eval --config "${PROFILE}/eval.yaml" \
  "eval.run_dir='${EXPERT_ROOT}/run'" "eval.output_dir='${EXPERT_ROOT}/eval'" \
  eval.episodes=1 eval.max_steps=16 eval.device=cpu eval.compare_random=false \
  eval.overlay_enabled=false 2>&1 | tee "${EXPERT_ROOT}/eval.log"
python "${VERIFY_ROOT}/expert_readback.py" evaluation "${EXPERT_ROOT}"
python "${VERIFY_ROOT}/expert_readback.py" prepare "${EXPERT_ROOT}"
ARGS=(--config "${EXPERT_ROOT}/collect.yaml" --task connector_insert
  --profile sb3/usb_a_phase_episode_noise_5deg_5m --checkpoint "${EXPERT_ROOT}/run/model.zip")
python -m script.collect_data "${ARGS[@]}" --validate-config > "${EXPERT_ROOT}/collect_config.log"
set +e
python -m script.collect_data "${ARGS[@]}" 2>&1 | tee "${EXPERT_ROOT}/collect.log"
COLLECT_STATUS=${PIPESTATUS[0]}
set -e
if [[ "${COLLECT_STATUS}" != 0 ]]; then
  grep -q 'Reached max_attempts=2 before the success target' "${EXPERT_ROOT}/collect.log" || exit "${COLLECT_STATUS}"
fi
python "${VERIFY_ROOT}/expert_readback.py" dataset "${EXPERT_ROOT}"
