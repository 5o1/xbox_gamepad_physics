# Registered protocol v3 executor

Imports the frozen `rc.full_v2.case_run`, profiles, contact-load conversion,
relay, and `metrics.evaluate(..., protocol_version=2)` unchanged. The moving
presser is a separate fixed-root articulation link defined by
`experiments/common/snap_prototype/protocol_v3.json`.

The generated `build/experiments/snap_phase3/v3/V3_REPORT.md` records the current
results, reviewer Ruling V3-1 verbatim, and the preserved initial V0 stop.
Readback tolerances follow that ruling: 1e-6 relative plus 1e-12 SI for physical
scalars, 1e-7 m for the D-pad sphere-center mapping, and exact discrete checks.
No acceptance metric or physical setting is relaxed by those readback rules.

Set input variables to the reviewer-designated node mirror, existing l2dev1
environment, Task R URDF, diagnostic adapter, and Task R evidence root. Their
exact values and verified hashes are in the generated input receipt.

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src
OUT=build/experiments/snap_phase3/v3
# Use a fresh output path for a reproduction.
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.v3.run --stage v0 \
  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" --reference "$R_ROOT" \
  --output "$OUT/reproduce_v0"
```

`run.py` exposes `v0`, `v1`, `v2-point`, `v2-kinematic`, and `v3`. Run stages
separately, inspecting each critical gate before continuation. V0 checks all
unique initialization configurations, including the three D-pad angles. V1
uses the new presser in the specified static holds. V2 compares complete
metric trees against Task R with rtol=1e-9 and atol=1e-12. V3 reports every
result without retuning. V4 invokes the unchanged `rc.pad_suite` directly;
`pad_compare.py` only compares its saved per-case outputs. `report.py` creates
side-by-side tables from saved evidence and does not start physics.

`FingertipModel` inherits Task R's baseline initialization and nominal button
gains. Extra samples are report-only and separate from the frozen trace.
A temporary class shim forwards the frozen loop's two actor-style iteration
getters to the actual probe link's articulation. Contact identity remains the
actual `PhysxArticulationLinkComponent`; no proxy actor is used. Original raw
traces, controller timing/gains, fingertip samples, full readbacks, and source
manifests retain separate NPZ/JSON sidecars.
