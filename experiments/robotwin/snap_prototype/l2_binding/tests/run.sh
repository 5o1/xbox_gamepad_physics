#!/usr/bin/env bash
set -euo pipefail
: "${NEW_ENV:?fresh runtime venv with the installed L2 wheel}"
: "${TEST_MIRROR:?ordinary-file fixture mirror root}"
: "${NODE_URDF:?read-only S2 URDF input}"
: "${OUT:?evidence output directory}"
: "${CORE:?rechecked available CPU core}"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$TEST_MIRROR"
mkdir -p "$OUT"
TESTS=$(cd -- "$(dirname -- "$0")" && pwd)
"$NEW_ENV/bin/python" -m pip freeze > "$OUT/installed.freeze.txt"
{
  hostname
  date -u
  uname -a
  taskset -c "$CORE" "$NEW_ENV/bin/python" -c 'import importlib.metadata as m,os,platform; print(platform.python_version()); print(m.version("sapien")); print("affinity", sorted(os.sched_getaffinity(0)))'
} > "$OUT/runtime.txt"
taskset -c "$CORE" "$NEW_ENV/bin/python" "$TESTS/test_bindings.py" > "$OUT/bindings.log" 2>&1
taskset -c "$CORE" "$NEW_ENV/bin/python" "$TESTS/rc1_smoke.py" \
  --urdf "$NODE_URDF" --output "$OUT/rc1" > "$OUT/rc1.log" 2>&1
