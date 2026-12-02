#!/usr/bin/env bash
# Isolated launcher for one Isaac process on a shared machine.
#
# Environment (all required except where noted):
#   XGP_R7_ROOT     private run directory
#   XGP_R7_PYTHON   existing Isaac Lab 2.3.2 / Sim 5.1 interpreter (not modified)
#   XGP_R7_CODE     code checkout to run (optional, default $XGP_R7_ROOT/code)
#   XGP_R7_KIT_LOG  Kit log file for this process (optional, default $XGP_R7_ROOT/logs/kit.log)
#   XGP_R7_TIMEOUT_S wall-clock limit in seconds (optional, default 300)
#   XGP_R7_DEVICE   simulation device passed to AppLauncher (optional, default cuda:0)
#
# Usage: run_remote.sh MODULE_OR_SCRIPT [args...]
#   A target ending in .py runs as a script path, otherwise as `python -m TARGET`.
#   --headless --device cuda:0 and the Kit isolation arguments are appended.
set -eu
: "${XGP_R7_ROOT:?private run directory}"
: "${XGP_R7_PYTHON:?existing Isaac interpreter}"
root=$XGP_R7_ROOT
code=${XGP_R7_CODE:-$root/code}
kit_log=${XGP_R7_KIT_LOG:-$root/logs/kit.log}
timeout_s=${XGP_R7_TIMEOUT_S:-300}
mkdir -p "$root/logs" "$(dirname "$kit_log")" "$root/cache" "$root/config" "$root/data" "$root/cuda_cache" "$root/portable"
cd "$code"
export LD_LIBRARY_PATH="$(dirname "$(dirname "$XGP_R7_PYTHON")")/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$code/src:$code"
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 ISAACSIM_ACCEPT_EULA=Y
export XDG_CACHE_HOME="$root/cache" XDG_CONFIG_HOME="$root/config"
export XDG_DATA_HOME="$root/data" CUDA_CACHE_PATH="$root/cuda_cache"
target=$1
shift
if [[ "$target" == *.py ]]; then entry=("$target"); else entry=(-m "$target"); fi
exec nice -n 19 timeout -k 5 "$timeout_s" "$XGP_R7_PYTHON" -B "${entry[@]}" "$@" \
 --headless --device "${XGP_R7_DEVICE:-cuda:0}" --kit_args \
 "--portable-root $root/portable --/app/userConfigPath=$root/user.config.json --/app/tokens/omni_cache=$root/cache --/app/tokens/omni_logs=$root/logs --/app/tokens/omni_global_config=$root/config --/app/tokens/omni_global_logs=$root/logs --/log/file=$kit_log --/persistent/physics/useLocalMeshCache=false --/renderer/multiGpu/enabled=false --/app/extensions/registryEnabled=false --/app/extensions/registryExtensionDownloadEnabled=false"
