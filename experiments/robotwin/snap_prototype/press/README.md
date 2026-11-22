# Registered realistic-press executor

The frozen specification is
`experiments/common/snap_prototype/realistic_press_v1.json` at `20a8b45`.
This report-only task does not change the v3 verdict or decision 1.

Reviewer Ruling RP-1 permits normalization of the robot name and trailing EOF
whitespace for the upstream/vendor identity comparison. `verify_urdf.py`
records raw and normalized hashes, complete joint/inertial/mesh-reference
comparisons, and an exact raw diff. Neither input is changed.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src python3 \
  -m experiments.robotwin.snap_prototype.press.verify_urdf \
  --upstream "$UPSTREAM_URDF" --vendor "$G20_URDF" \
  --output build/experiments/snap_phase3/press/inputs
```

`inputs.py` checks the G20 copies, historical URDF and adapter, S7 manifest,
94 historical resource/test entries, and wheel version, then loads the full
G20 URDF with default loader options and records the distal shapes. It runs
no dynamics steps. Execute only on the designated node and core, with the
existing environment and CPU-only settings:

```bash
CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src \
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press.inputs \
  --g20 "$G20_ROOT" --v3-root "$V3_EVIDENCE" --output "$P0_OUTPUT"
```

Historical RP-1 stop: the first P0 native process exited 139/SIGSEGV after writing
successful input hashes and before writing shape readbacks. The exact failing
native call is unlocated. No dynamics or P1 computation occurred. The executed
source and log are preserved in generated evidence. The current source adds
flushed progress markers and faulthandler for a proposed unchanged-input rerun;
that instrumented rerun was subsequently authorized and executed under RP-2 (below).

The generated `build/experiments/snap_phase3/press/PRESS_REPORT.md` preserves
RP-1 verbatim and the initial newline stop. P1 remains a mandatory placement
review gate before dynamics.

RP-2 continuation: the single instrumented reproduction locates the native
crash at visual `RenderMaterial()` creation. `inputs --collision-only` wraps
the original loader's link parser to omit visuals temporarily, preserving all
collision defaults and recording the builder records. Both distal links load
as single convex hulls (44/51 vertices).

Current critical stop: `frames.py` finds one rubber match per finger, but the
prescribed thumb support point is 9.8243882 mm from its rubber surface (limit
0.5 mm); index is 0 mm. No replacement frame is chosen. No dynamics or button
placements ran. The frame prerequisite was checked before completing all P0
presser readbacks; this sequencing deviation is disclosed in the report.
`diagnostic.py` draws two-view CPU projections for the stopped geometry gate.

RP-3 excludes the thumb and changes planned counts to S 144 / P 216.
`placement.py` exports production geometry/readbacks without stepping;
`plan.py` writes provisional static placements and reach rows; `figures.py`
draws six CPU projection figures. `check_reach.py` compares against a vertex
convex-combination LP. The corrected checker and initial sweep disagree by up
to 84.690340844 um. The RP-3 P1 bug budget is exhausted (3/3). All placement,
reach and figure outputs remain provisional; no dynamics or complete P1/P0
validation is claimed. See the generated report for the exact stop and logs.
