# Phase 2: SAPIEN RC1/RC2 ladder

Checkout-only, CPU-only experiments. This does not change production assets,
defaults, physical parameters, engine sources, or the frozen protocol.

Use an ordinary-file mirror, the existing read-only environment and exact PhysX
5.6.1 SDK at commit `5ca9f472105a90d70d957c243cb0ef36fe251a9f`.
Set `NODE_ROOT`, `NODE_ENV`, `NODE_URDF`, and `PHYSX_SDK` externally. Recheck core
24 before running, use the designated profile with `--nohint`, and copy the
output back to this worktree. The report is generated locally.

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.
OUT=build/experiments/snap_phase2/sapien
taskset -c 24 "$NODE_ENV/bin/python" experiments/robotwin/snap_prototype/rc/build.py \
  --sdk "$PHYSX_SDK" --output "$OUT/native.so"
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.run \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT" --stage capabilities
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.run \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT" --stage s1
```

Inspect S1 before continuing: RC1 and RC2 must both reproduce. Then run the
requested ladder and the three D-pad diagnostics. The flag attempt is expected
to be ineffective: PhysX initializes the solver flag at scene creation; the
release setter changes only the public flag readback. Do not infer an enabled
solver from that readback or patch a solver context through private pointers.

```bash
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.run \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT" --stage ladder \
  --candidates baseline cfm0 pgs tgs_1_1 tgs_64_16 tgs_255_64 \
  acceleration_matched implicit_target_control cfm001 cfm005 ext_iter_attempt
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.dpad \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT"
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.run \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT" --stage ladder \
  --candidates point_api wrench_api --index-name paths
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.run \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT" --stage ladder \
  --candidates pgs_point tgs_1_1_point --index-name confirm
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.rc.substeps \
  --urdf "$NODE_URDF" --data "$OUT"
```

`native.cpp` reuses the original adapter without copying it, adding public scene
flag access and a one-DOF mass-matrix diagnostic. The latter retains one small
cache until process exit (the wheel hides the nonvirtual release symbol).
`dpad.py` allocates it once. Readbacks of solver arrays are only frame-end
samples. `substeps.py` supplies a separately validated source transcription for
prismatic TGS cases; its predictions are not native substep measurements.

`run.py` holds RC1 and RC2 branches fixed to isolate the engine mechanism; only
C1/C4 run the unchanged relay and shared metrics. Point and wrench `P_meas`
values are projections of submitted forces/torques, not native force-buffer
readbacks. qf uses `get_qf`. No complete protocol matrix is executed here.

After retrieval:

```bash
python3 experiments/robotwin/snap_prototype/rc/report.py \
  --data build/experiments/snap_phase2/sapien
```

The report includes the failed rungs and the unresolved D-pad map residual.
The successful L1 candidates require reviewer selection and a separate full
matrix before any production solver-policy change.
