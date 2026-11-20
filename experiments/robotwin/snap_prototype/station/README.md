# Station snap experiment

Research only. Production use is not approved.

`benchmark.py` is a minimal copy of `experiments/robotwin/station_rtf/benchmark.py`.
The original benchmark is unchanged. The additions are creation-time flag control,
actual native scene-flag readback, the ST-1 exact in-memory cone allowlist addition,
immutable resource-root binding, source/readback receipts, and per-step robot,
pad, target, contact-owner and contact-impulse recording outside the original
full-step timer. Whole-articulation overrides use the AQ probe's existing option.
The native getter reuses the Phase 2 diagnostic library: `rc_scene_flags(link,-1)`
reads flags without calling a setter. L2 also uses its system getter.

ST-1 behavior mode replaces only `aq_engine_probe.time.monotonic_ns` through a
module-local time proxy with backend-step index times 1 ms. Global clocks and
the timing mode's wall-clock inputs are unchanged. Arm/hand splits use the
station spec's arm joint names; each side is one 28-DOF articulation.

Set the following external handles; no environments or resources are installed
or modified by this runner:

```bash
export PYTHONPATH="$NODE_ROOT/code:$NODE_ROOT/code/src:$STATION_ROOT/src"
export GAMEPAD_VLA_WORKSPACE="$RESOURCE_WORKSPACE"
export XBOX_GAMEPAD_PHYSICS_RESOURCES="$RESOURCES"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd "$STATION_ROOT"
taskset -c "$CORE" "$A3_ENV/bin/python" \
  "$NODE_ROOT/code/experiments/robotwin/snap_prototype/station/benchmark.py" \
  --aq-probe "$AQ_PROBE" --output "$NODE_ROOT/raw/fresh-base-static" \
  --condition static --config base --repetitions 3 --steps 3000 \
  --library "$NATIVE_READBACK_LIBRARY" --station-commit "$STATION_COMMIT"
```

Use the L2 interpreter for `wheel_ctrl`, `flag`, and `flag_32`; a3 for `base` and
`it32`. Configuration selects iterations and flag. Add `--behavior` and
`--repetitions 1` for the separately registered deterministic runs.

Execution stopped at critical baseline reproduction gate 1: static passed;
active exceeded the published median's +15% limit. No contact, candidate,
round-robin matrix, or deterministic behavior comparison was executed. These
unexecuted paths and their target-identity checks remain unvalidated; this is
not a completed matrix launcher/scorer. Timing and state arrays from the two
baseline cells, the bug log, complete readbacks, and the stop report are under
`build/experiments/snap_phase3/station/`. A reviewer ruling is required before
resuming measurements after this critical stop.
