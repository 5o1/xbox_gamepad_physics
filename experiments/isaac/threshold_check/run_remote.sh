#!/usr/bin/env bash
set -eu
: "${XGP_THRESHOLD_PYTHON:?Set to existing B0 interpreter}"
: "${XGP_THRESHOLD_ROOT:?Set to isolated task directory}"
dt=${1:?physics dt}
iterations=${2:-4}
cd "$XGP_THRESHOLD_ROOT"
export LD_LIBRARY_PATH="$(dirname "$(dirname "$XGP_THRESHOLD_PYTHON")")/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONUNBUFFERED=1
export XDG_CACHE_HOME="$XGP_THRESHOLD_ROOT/cache"
export XDG_CONFIG_HOME="$XGP_THRESHOLD_ROOT/config"
export XDG_DATA_HOME="$XGP_THRESHOLD_ROOT/data"
export CUDA_CACHE_PATH="$XGP_THRESHOLD_ROOT/cuda_cache"
export ISAACSIM_ACCEPT_EULA=Y
if [[ "$dt" == control ]]; then
  command_args=(usd_control.py --output "$XGP_THRESHOLD_ROOT/output/usd_control")
else
  command_args=(probe.py --dt "$dt" --position-iterations "$iterations"
    --output "$XGP_THRESHOLD_ROOT/output/dt_${dt}_pos${iterations}"
    --protocol "$XGP_THRESHOLD_ROOT/protocol.json" --metrics-dir "$XGP_THRESHOLD_ROOT")
fi
exec timeout -k 5 180 "$XGP_THRESHOLD_PYTHON" -B "${command_args[@]}" --headless --device cuda:0 --kit_args \
  "--portable-root $XGP_THRESHOLD_ROOT/portable --/app/userConfigPath=$XGP_THRESHOLD_ROOT/user.config.json --/app/tokens/omni_cache=$XGP_THRESHOLD_ROOT/cache --/app/tokens/omni_logs=$XGP_THRESHOLD_ROOT/logs --/app/tokens/omni_global_config=$XGP_THRESHOLD_ROOT/config --/app/tokens/omni_global_logs=$XGP_THRESHOLD_ROOT/logs --/log/file=$XGP_THRESHOLD_ROOT/kit_$dt.log --/persistent/physics/useLocalMeshCache=false --/renderer/multiGpu/enabled=false --/app/extensions/registryEnabled=false --/app/extensions/registryExtensionDownloadEnabled=false"
