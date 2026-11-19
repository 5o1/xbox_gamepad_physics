#!/usr/bin/env bash
set -euo pipefail
: "${PUBLIC_BUILD_ROOT:?fresh dedicated task root}"
: "${BUILD_VENV:?new build-tools venv}"
: "${CUDA_PATH:?SAPIEN CUDA 12.4 toolkit}"
export PYTHON="$BUILD_VENV/bin/python"
export PATH="$BUILD_VENV/bin:$CUDA_PATH/bin:$PATH"
export CC=gcc-12 CXX=g++-11 BUILD_JOBS="${BUILD_JOBS:-12}"
export CUDA_VISIBLE_DEVICES= DISPLAY=
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PIP_CACHE_DIR="$PUBLIC_BUILD_ROOT/cache/pip" XDG_CACHE_HOME="$PUBLIC_BUILD_ROOT/cache"
mkdir -p "$PUBLIC_BUILD_ROOT/evidence"
{
  hostname
  date -u
  "$PYTHON" --version
  "$PYTHON" -m pip list --format=freeze
  gcc-12 --version
  g++-11 --version
  "$CUDA_PATH/bin/nvcc" --version
  ldd --version
} > "$PUBLIC_BUILD_ROOT/evidence/toolchain.txt"
bash "$PUBLIC_BUILD_ROOT/scripts/build_sapien.sh"
sha256sum "$PUBLIC_BUILD_ROOT"/wheelhouse/*.whl > "$PUBLIC_BUILD_ROOT/evidence/wheel.sha256"
