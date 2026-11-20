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

`matrix.py` implements ST-2: one pinned core, one process at a time, three
round-robin timing rounds per condition, per-run load/idle samples, and the
registered full-step thread CPU stability gate. Supply external handles with
its command-line options (`--help`). CPU time excludes preemption, but retains
cache, memory, and SMT contention. `summarize.py` recomputes all distributions
from NPZ arrays, calculates same-round ratios, derives the requested budget
estimates, and scores completed deterministic comparisons:

```bash
PYTHONPATH="$NODE_ROOT/code" "$A3_ENV/bin/python" -m \
  experiments.robotwin.snap_prototype.station.summarize "$NODE_ROOT"
```

The original wall-time gate 1 remains failed. ST-2 authorized resumption;
static passed its replacement CPU stability gate (all 15 timing runs), but
active failed: base CPU medians 823.6565 / 627.328 / 649.525 us, with the first
26.81% above the median. Execution stopped after the third active base run.
Other active configurations have two repetitions each. Contact and all
deterministic behavior comparisons remain unexecuted; their paths and target
identity checks are not validated. No unchanged behavior or production
readiness conclusion is available.

Results, raw arrays, host samples, exact commands, hash inventories, both
verbatim reviewer rulings, and the bug log are under
`build/experiments/snap_phase3/station/`. The original gate failure and its
outputs remain preserved. A reviewer ruling is required before more
measurements after this critical stop.

ST-3 adds `diagnose_active.py`, which reads the three existing active base
traces and computes per-side arm/hand travel, distinct target vectors and
transitions, contacts, and native/full CPU correlations. It reads actual SMT
topology and takes a current idle-share sample; historical per-run sibling
samples do not exist and are not reconstructed. It never starts a simulation.

The diagnostic evidence is mixed: target sequences differ and run-level target
transition counts track CPU cost, but contacts are always zero, joint travel
has the opposite run ordering, and within-run correlations are weak. The
proposed workload cause remains unestablished. Conditional ST-3 simulated-clock
runs were not started; further execution needs a reviewer ruling. Prior
wall-clock active timings are report-only context and excluded from current
ratios and quiet-node estimates. `summarize.py` remains the archived ST-2 scorer;
its wall-clock active ratio output is superseded under ST-3. The current
ST-3 summary/report under build explicitly remove those comparisons.
