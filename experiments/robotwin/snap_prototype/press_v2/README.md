# V2 pre-registration geometry evidence

Q0 reads every G20 collision shape from the existing SAPIEN l2dev1 environment,
using the unchanged RP-2 collision-only loader path. Q1 implements the reviewer’s
supplied whole-link, palmar-angle, and distal pad-center construction. Q2 renders
four matplotlib figures. Nothing here registers realistic_press_v2 or runs dynamics.

Inputs are read-only. Set `NODE_ROOT` to the authorized plain worktree mirror,
`G20_ROOT` to its G20 input directory, and `NODE_ENV` to the existing l2dev1
environment. `RENDER_ENV` must be an existing environment with NumPy and matplotlib;
it need not contain SAPIEN. No installation is required or permitted by this task.
`SOURCE_G20` and `SOURCE_PHOTO` identify the original read-only provenance paths
for the generated report; `input/photo-vs-render.png` is the unchanged mirrored photo.

Run one process at a time on the designated node:

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src
OUT=build/experiments/snap_phase3/press_v2
export MPLCONFIGDIR="$NODE_ROOT/$OUT/mplconfig"
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.readback \
  --g20 "$G20_ROOT" --output "$OUT"
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.definitions \
  --g20 "$G20_ROOT" --output "$OUT"
taskset -c 24 nice -n 19 "$RENDER_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.figures \
  --g20 "$G20_ROOT" --photo input/photo-vs-render.png --output "$OUT"
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.report --output "$OUT" \
  --source-g20 "$SOURCE_G20" --source-photo "$SOURCE_PHOTO"
sha256sum "$OUT/hulls_and_definitions.npz"
```

Review `V2PRE_REPORT.md`, `BUG_LOG.md`, and the raw JSON/NPZ evidence under `OUT`.
The sign-check palm support plane is a disclosed kinematic reference requiring
reviewer confirmation, not an anatomical surface label. The figures use the exact
read-back topology; Euclidean pad-distance iso-lines intersect spheres with the
original hull triangles. A synthetic contact example is provided for each legal
link, using its current pose and its finger’s distal pad center in the world frame.

No new physical parameters or acceptance thresholds are introduced. Non-distal
tip/midpoint/pad-center quantities remain null in JSON with an explanation.

Current task result: **stopped, Q1/Q2 unaccepted**. An additional all-link triangle
support-plane inspection reported a 38.7408 mm outward residual. The affected link
and cause were not isolated. The task's result-and-stop rule applies; the existing
figures and quantities are provisional evidence. The generated report preserves
the finding and proposes a minimal diagnostic for reviewer direction. Do not treat
regeneration commands as approval to continue past this unresolved result.
