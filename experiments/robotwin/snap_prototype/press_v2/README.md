# V2 pre-registration geometry evidence

Q0 reads every G20 collision shape from the existing SAPIEN l2dev1 environment,
using the unchanged RP-2 collision-only loader path. Q1 implements the reviewer’s
whole-link, palmar-angle, and distal pad-center construction. Q2 renders four
matplotlib figures. Nothing here registers realistic_press_v2 or runs dynamics.

[Ruling V2pre-1](RULING_V2pre-1.md) defines every collision surface as Qhull of the
read-back link-frame vertices. Current normals, phi, ray exits, surface distance
iso-lines, and support-plane checks use Qhull equations. Original read-back
triangles remain unchanged as archive/diagnostic data. Their per-link residuals,
offending triangle indices, areas, and edge lengths are reported separately.

Inputs and environments are read-only. Set `NODE_ROOT` to the authorized plain
worktree mirror, `G20_ROOT` to its G20 input directory, and `RENDER_ENV` to an
existing environment with NumPy/SciPy/matplotlib. The recorded node environment
already has all three; no installation or local fallback was needed. Q0 stays
preserved and must not be rerun for this revision.

`SOURCE_G20` and `SOURCE_PHOTO` identify the original provenance paths for the
report; `input/photo-vs-render.png` is the unchanged mirrored photo. Preserve the
previous combined NPZ/JSON, report, and four figures in `OUT/revision0/` before
regeneration. The previous data is used only to report changes.

Run sequentially on the designated node:

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src
OUT=build/experiments/snap_phase3/press_v2
export MPLCONFIGDIR="$NODE_ROOT/$OUT/mplconfig"
taskset -c 24 nice -n 19 "$RENDER_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.definitions \
  --g20 "$G20_ROOT" --output "$OUT" --previous "$OUT/revision0"
taskset -c 24 nice -n 19 "$RENDER_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.figures \
  --g20 "$G20_ROOT" --photo input/photo-vs-render.png --output "$OUT"
taskset -c 24 nice -n 19 "$RENDER_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.press_v2.report --output "$OUT" \
  --source-g20 "$SOURCE_G20" --source-photo "$SOURCE_PHOTO"
sha256sum "$OUT/hulls_and_definitions.npz"
```

Review `V2PRE_REPORT.md`, `REVISION1_BUG_LOG.md`, and the raw JSON/NPZ evidence.
The Qhull halfspace gate checks every vertex against every facet within 1e-9 m,
per link. The accepted palm reference-plane direction and all kinematic definitions
are retained. Surface iso-lines use equation/sphere intersections clipped to
Qhull simplices; raw triangles do not enter current rendering or geometry.
The report compares c_pad, ray exit s, and phi statistics against revision0.

The original readback command and historical stop remain in
`revision0/V2PRE_REPORT.md`. Owner/reviewer visual confirmation and protocol
registration remain separate from the numerical gates. No new physical parameters
or angular/distance acceptance thresholds are introduced. Non-distal tip,
midpoint, and pad-center quantities remain null with an explanation.
