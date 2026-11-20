# Task R: RC4 mechanism gate

Research only. Import the existing Phase 2 fixture, native readback, frozen
protocol, and D-pad arc helper. Do not edit their sources or either environment.
Use the designated SSH profile with `--nohint` and an ordinary rsync mirror.
Run one process at a time, on a core in 0–63, at nice 19. No hardware I/O.

Set `NODE_ROOT` to the Task R mirror, `NODE_ENV` to the existing l2dev1 environment,
`NODE_URDF` to the unchanged Phase 2 URDF, and `NATIVE_LIBRARY` to the existing
Phase 2 diagnostic adapter. Verify these input hashes against the report.
The URDF is used for its built inertials; no asset identity claim is made by the
generic one-DOF contact fixture. `rc_mass` reads the runtime one-DOF mass matrix;
its scalar inverse supplies the free response, including the actual D-pad inertia.

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src
OUT=build/experiments/snap_phase3/rc4
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc4b.r1 \
  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" \
  --output "$OUT/r1" --path kinematic
```

Each cell holds a fixed sphere target for 0.5 seconds, starting at the requested
depth. Steady force is the mean generalized contact impulse/dt over (0.4, 0.5]
seconds. The registered denominator is nominal k times **commanded** displacement
from the H-branch reference. Report actual joint displacement separately.
The initialized mass-matrix read takes one unloaded step before this hold.

Inspect `kinematic_summary.json` before proceeding. Task R stopped at this gate:
the complete 48-cell kinematic path was **mixed**, with 33 confirmed cells. No
dynamic sphere, articulation fingertip, external-force control, matrix candidate,
station timing, or engine design was run after that failure. The `qf` path is
provided for a reviewer-authorized continuation; its presence is not evidence of
execution. Do not automatically advance to it or to the ladder.

The first run inherited the fixture's inaccurate `q0=0` metadata field. Actual
initial q was `target_q`, as shown in the executed code and traces. The runner
now records that value explicitly; this metadata-only correction has not been
rerun. Preserve the original raw sidecars and `r1_executed.py` in the evidence.

Generate the report after copying back the completed evidence:

```bash
python experiments/robotwin/snap_prototype/rc4b/report.py \
  --data build/experiments/snap_phase3/rc4 \
  --phase2 "$PHASE2_REPORT_ROOT"
```

The report uses the saved offline verification, never starts a simulation, and
does not replace frozen matrix scoring. A matrix reproduction handle is supplied
in the report solely for reviewer use; it was not run in Task R.
