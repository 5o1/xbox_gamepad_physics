# Registered protocol v3 executor

Imports the frozen `rc.full_v2.case_run`, profiles, contact-load conversion,
relay, and `metrics.evaluate(..., protocol_version=2)` unchanged. The moving
presser is a separate fixed-root articulation link defined by
`experiments/common/snap_prototype/protocol_v3.json`.

**Current status: stopped at V0.** The 7 mm A presser's inertia readback differs
by one float32 ULP from the executor's expected float32 value. This is an
unresolved readback mismatch, not a demonstrated physical or engine failure.
The executor added an exact-equality inertia check beyond the task's listed
mandatory readback gates. No tolerance change or further run is authorized.
The D-pad geometry gate, V1, V2, V3, and V4 have not run. The remaining runner
paths are implemented but unvalidated.

Set input variables to the reviewer-designated node mirror, existing l2dev1
environment, Task R URDF, diagnostic adapter, and Task R evidence root. The
values and verified hashes are recorded in the generated report, not here.

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src
OUT=build/experiments/snap_phase3/v3
# Fresh output path; this reproduces the current V0 stop at the second radius.
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.v3.run --stage v0 \
  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" --reference "$R_ROOT" \
  --output "$OUT/reproduce_v0" --buttons A --dt .001
```

The V0 diagnostic checks initialization readbacks without advancing physics.
Physical scalar comparisons use float32 storage; the inertia comparison
currently uses exact equality. D-pad geometry keeps the required 1e-9 m gate.
`FingertipModel` inherits Task R's baseline initialization and nominal button
gains. Its extra samples are report-only and separate from the frozen trace.
A temporary class shim forwards the frozen loop's two actor-style iteration
getters to the actual probe link's articulation. Contact identity remains the
actual `PhysxArticulationLinkComponent`; no proxy actor is used.

`run.py` exposes `v0`, `v1`, `v2-point`, `v2-kinematic`, and `v3` stages.
Stages are deliberately separate; run only after the previous critical gates
pass. V2 compares complete metric trees against Task R, including every
K1/K5/K6 value, with rtol=1e-9 and atol=1e-12. V3 records failures without
retuning. V4 uses the existing `rc.pad_suite` directly; no replacement suite
has been implemented.
