# Station snap cost and robot behavior

Research only; production use is not approved. This experiment reuses the AQ
station probe and the original station RTF benchmark without editing either.
All external environments, resources and station inputs are read-only handles.

- `benchmark.py` is a minimal benchmark copy (126 inserted / 5 deleted lines).
  Additions are scene flag control/readback, ST-1 in-memory allowlist exception,
  immutable resource binding, thread CPU timers, scheduling-clock selection,
  per-step state/contact recording and source receipts. Original native/full
  timer boundaries, station gains, warmup and frozen contact preparation remain.
- `matrix.py --revision st4` runs active simulated-clock timing, then contact
  timing, then deterministic behavior. Timing uses three interleaved rounds in
  base/wheel_ctrl/flag/flag_32/it32 order. One process runs at a time on one fixed
  core. Host samples include load, pinned-core idle share and its SMT sibling.
  ST-4 stability checks are non-critical; readback/input/target identity remains
  critical. The earlier `--revision st2` route remains available for provenance.
- `summarize.py ROOT --revision st4` recomputes distributions, same-round ratios,
  quiet-node estimates and registered behavior scores from raw arrays. It selects
  completed ST-2 static plus ST-4 active/contact/behavior. Old wall-clock active
  results are context only and excluded from final ratios/estimates.
- `diagnose_active.py` analyzes the earlier three active bases without simulation.
  Its sibling sample is current; it does not reconstruct historical sibling load.

`--sim-clock` selects simulated scheduling for active timing; `--behavior`
selects it for behavior. Exactly two AQ bench scheduling reads (origin/tick)
are redirected to `aq_engine_probe._station_schedule_time_ns`, returning
backend-step index times 1 ms. Packet receipt timestamps retain real monotonic
time for the unchanged live-input age guard. Global clocks, command values,
consumer logic and thresholds remain unchanged. Each simulated run records the
exact substitutions and original/executed bench hashes. The prepared module-wide
proxy had never been executed; it was corrected before ST-4 because simulated
receipt stamps would be stale. The API-boundary probe verifies that distinction.

Native a3 flag readback reuses `rc_scene_flags(link,-1)` from the existing Phase 2
library, which only reads flags. L2 also records its system getter. The allowlist
adds exactly `3.0.3+concon.physx5.6.1.a3.l2dev1` in memory for every configuration,
keeping a2/a3 and all other checks. Explicit 32/1 applies to the whole pad only;
the loader policy and robot articulations retain their original 10/1 settings.

To reproduce one contact cell, supply the external handles and a fresh output:

```bash
export PYTHONPATH="$NODE_ROOT/code:$NODE_ROOT/code/src:$STATION_ROOT/src"
export GAMEPAD_VLA_WORKSPACE="$RESOURCE_WORKSPACE"
export XBOX_GAMEPAD_PHYSICS_RESOURCES="$RESOURCES"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd "$STATION_ROOT"
taskset -c "$CORE" "$L2_ENV/bin/python" \
  "$NODE_ROOT/code/experiments/robotwin/snap_prototype/station/benchmark.py" \
  --aq-probe "$AQ_PROBE" --condition contact --config flag_32 \
  --output "$NODE_ROOT/fresh-contact-flag32" --steps 3000 --repetitions 1 \
  --library "$NATIVE_READBACK_LIBRARY" --station-commit "$STATION_COMMIT"
```

The final run completed all 30 new timing and 15 behavior cells, with all 30
registered target-identity checks passing. All six behavior comparisons meet
the unchanged rule; wheel_ctrl/base trajectories are bit-identical. The active
and contact CPU stability checks failed and were retained as non-critical.
Original gate-1 and ST-2 failures also remain failed in the historical evidence.
The timing-variation mechanism is **not established**.

For flag_32 contact, the observed full-step wall median is 1006.556 us. The
requested quiet-node median estimate is 794.054 us, with a 749.677–944.921 us
round spread crossing the 800 us budget. Reliable budget compliance is not
demonstrated. Independent p95 scaling can project below the projected median;
those requested formula values are reported without treating them as a coherent
predicted latency distribution. Active quiet estimates also scale a simulated
input ratio by the published wall-clock-driven 520 us reference.

Full tables, raw arrays and hashes, all gate outcomes, source evidence, commands,
the bug log and four verbatim reviewer rulings are in the ignored
`build/experiments/snap_phase3/station/` report. No production defaults, shared
environment, resources, original benchmark, hardware, public release, push or
tags were changed.
