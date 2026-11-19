# SAPIEN snap prototype: B1 stopped

The frozen expressibility gate failed for **both main and cfm0** at 1 ms and
4 ms, for A, Guide, LB, and Dpad_up. All 32 branch holds missed the 1% travel
criterion. This is the owner's critical stop condition. The full shared-interface
runner, point-force suite, probes, benchmark, and B2 are not implemented or run.

At 1 ms, A/main H settled near 0.0647264T instead of 0.1928571T (12.81310% T
maximum final-window error), and L near 0.6532006T instead of 0.7666667T
(11.34664% T). A/cfm0 H did not settle; its mean was 0.1172637T and maximum
error 19.28571% T. At 4 ms, A, Guide, and LB returned to H at the top stop
during the intended L hold in both groups. No parameters were tuned after seeing
these failures.

Runtime: SAPIEN 3.0.3+concon.physx5.6.1.a3, Python 3.10.12, NumPy 2.2.6,
CPU PhysX/TGS, no renderer, one fixed logical core (24), cpu_workers=0.
Native CFM readback: 0.02500000037252903 (main), 0.0 (cfm0).
Native force drive and both branch parameter updates were read back; maximum
native drive/cap impulse ratio was 4.05820e-6. Generalized qf persisted after
stepping, with two-step no-drive responses matching P*dt/inertia within
3.69409e-7 relative error. D-pad axis inertia including COM offset is
4.582124824719986e-8 kg*m^2.

`model.py` builds the reduction with full URDF link inertials. `snap_drive.py`
updates the relay, native force drive, and generalized load once per physics
step. `gate_b1.py` runs the gate without the not-yet-merged shared Python module;
its temporary relay/button definitions must give way to shared `protocol` in
any authorized full runner. `adapter/` contains unchanged prior diagnostic
sources plus their original SHA256 provenance.

The force-scheduling explanation remains a hypothesis for this model. No
scheduling intervention, finer timestep, altered gains, or alternative damping
was tried. A separate reviewer ruling is needed to investigate past the stop.

## Reproduce the completed gate

Set `$NODE_ROOT` to the dedicated run mirror, `$NODE_ENV` to the read-only
SAPIEN environment, `$NODE_URDF` to its built full-controls URDF, and
`$PHYSX_SDK` to the prior PhysX header checkout at commit
`5ca9f472105a90d70d957c243cb0ef36fe251a9f`. Plain-file rsync the code and
frozen protocol into the mirror before running. Do not modify the SDK or env.

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.
mkdir -p build/experiments/snap_prototype/sapien
taskset -c 24 "$NODE_ENV/bin/python" experiments/robotwin/snap_prototype/adapter/build_adapter.py \
  --sdk "$PHYSX_SDK" --output build/experiments/snap_prototype/sapien/solver_readback.so
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.gate_b1 \
  --urdf "$NODE_URDF" --library build/experiments/snap_prototype/sapien/solver_readback.so \
  --output build/experiments/snap_prototype/sapien/b1
```

The gate exits 2. Copied-back artifacts in the worktree (not committed):

- `build/experiments/snap_prototype/sapien/B1_REPORT.md`: all failures, choices,
  evidence limits, proposed unexecuted experiment, and command handles.
- `build/experiments/snap_prototype/sapien/B1_TABLE.csv`: every gate cell and its
  exact raw trace path.
- `build/experiments/snap_prototype/sapien/b1/summary.json`: all sidecars and
  the eight load-lifetime controls.
- `build/experiments/snap_prototype/sapien/b1/trace_checks.json`: analysis of the
  same raw data, including preparation reachability, qf, CFM, and nonsettling.
- `build/experiments/snap_prototype/sapien/b1/dt{1,4}/{main,cfm0}/<button>/{H,L}.npz`
  and matching `.json`: 32 raw traces and metadata.

Own implementation bug fixes during B1: zero. The adapter compiled with SDK
warnings, and the complete initial gate invocation ran without an exception.
