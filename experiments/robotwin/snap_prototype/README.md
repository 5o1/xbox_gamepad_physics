# SAPIEN snap prototype

Ruling B-1 reclassifies two-branch expressibility as **PASS**. The original B1
static-equilibrium gate still fails under whole-frame external point loading,
but it no longer stops the study. B2 completed the frozen profiles without
changing shared code or thresholds.

| Group | Full point-force traces passing all applicable criteria | Probe traces passing |
| --- | ---: | ---: |
| main (registered) | 45 / 184 | 12 / 32 |
| cfm0 (registered) | 44 / 184 | 12 / 32 |
| implicit_load (diagnostic) | 184 / 184 | Not applicable |
| implicit_load_cfm0 (diagnostic) | 184 / 184 | Not applicable |

Both implicit-load groups were **added after registration, 2026-11-19, after the
B1 finding**. They apply no external qf; instead, their branch drive target is
q_z_star + P/k_z. P_meas is the equivalent generalized load obtained from
read-back stiffness and target. This is not a user load path. The installed
Python API does not expose eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS;
ext_iter and ext_iter_cfm0 were skipped without extending the CFM adapter.

Registered paths remain **NO-GO**: point loads fail K1/K2/K3/K4/K6; probes fail
K1/K5/K6. D-pad probe overtravel reaches 5.70813% T. Peak point-load K6 residuals
are 317.66893% FpT (main) and 77.49770% FpT (cfm0). The reviewer map reproduces
the listed prismatic tails, while a second mechanism remains for D-pad at 1 ms:
H/L map differences are 0.0548915T / 0.181755T in both groups with no measured
tail limit impulse. No gains, loads, damping, or criteria were tuned to fix it.

Runtime: SAPIEN 3.0.3+concon.physx5.6.1.a3, Python 3.10.12, NumPy 2.2.6,
CPU PhysX/TGS only, no renderer, fixed core 24, cpu_workers=0, zero armature,
zero gravity, as-built drive damping. CFM readback is 0.02500000037252903 or 0.
D-pad effective inertia including COM offset is 4.582124824719986e-8 kg*m^2,
confirmed by shared protocol.button. The adapter sources remain unchanged.

Per-step snap update median: 7.209–7.592 us; fixed-drive baseline: 4.114–4.248 us;
additional parameter-write time: 2.998–3.445 us. Each benchmark used 12,000
measured steps and 1,000 warmup steps; physics stepping and logging were untimed.

## Entrypoints

- `model.py`: one-DOF articulation with full as-built URDF inertials and generic
  cap collision; native limits, force drive, and optional native sphere contact.
- `snap_drive.py`: shared Relay and branch updates, registered generalized qf or
  diagnostic implicit load, and native solver readbacks.
- `run_sapien.py`: full frozen point-force cases, then probes, then benchmarks.
  Every raw trace is evaluated with the unchanged shared metrics.
- `inspect_api.py`: installed Python config, system, stubs and docstring evidence.
- `reproduce_map.py`: reviewer no-limit scheduling map versus all B1 branch runs,
  with substep excursions and measured limit activity to delimit applicability.
- `make_report.py`: all failures, tables, report-only dynamics, and 16 shared
  plots comparing C1/C4 against both accepted Track A references.
- `gate_b1.py`: historical gate reproducer. Its original static gate exits 2;
  use the reviewer's reclassification when interpreting it.
- `adapter/`: unchanged prior diagnostic sources with SHA256 provenance.

## Node execution

Set NODE_ROOT to the dedicated ordinary-file mirror, NODE_ENV to the read-only
SAPIEN environment, NODE_URDF to its built full-controls URDF, and PHYSX_SDK to
the prior exact PhysX header checkout at
`5ca9f472105a90d70d957c243cb0ef36fe251a9f`. Mirror the backend and shared code
with plain-file rsync using the profile's key-only SSH options. Never modify the
SDK or environment. No SAPIEN/PhysX compilation or package installation is needed.

```bash
cd "$NODE_ROOT"
export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.
mkdir -p build/experiments/snap_prototype/sapien
taskset -c 24 "$NODE_ENV/bin/python" experiments/robotwin/snap_prototype/adapter/build_adapter.py \
  --sdk "$PHYSX_SDK" --output build/experiments/snap_prototype/sapien/solver_readback.so
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.inspect_api \
  --output build/experiments/snap_prototype/sapien/api_evidence.json
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.reproduce_map \
  --b1 build/experiments/snap_prototype/sapien/b1 --urdf "$NODE_URDF" \
  --output build/experiments/snap_prototype/sapien/B1_MAP.csv
taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.run_sapien \
  --urdf "$NODE_URDF" --library build/experiments/snap_prototype/sapien/solver_readback.so \
  --output build/experiments/snap_prototype/sapien/b2
```

After copying raw data back, use an existing local Python with NumPy and
Matplotlib; neither package is installed into the shared node environment.
REFERENCE_ROOT is Track A's read-only reference output, LOCAL_URDF is the local
built URDF. The original ruling is archived verbatim in the data directory as
`ruling_B1_VERBATIM.md` and included verbatim by the report generator.

```bash
MPLCONFIGDIR=/tmp/snap_b_mpl PYTHONPATH=. "$PY" -m experiments.robotwin.snap_prototype.make_report \
  --data build/experiments/snap_prototype/sapien --urdf "$LOCAL_URDF" \
  --references "$REFERENCE_ROOT" --report build/experiments/snap_prototype/trackB_REPORT.md
```

## Uncommitted evidence

- `build/experiments/snap_prototype/trackB_REPORT.md`: full report and ruling.
- `build/experiments/snap_prototype/sapien/tables/`: all 496 failed criterion
  components, every per-case result, summary/probe/reference/overhead tables.
- `build/experiments/snap_prototype/sapien/plots/`: 16 C1/C4 figures with both
  references (Track A accepted 1.25 us; plot traces may be decimated).
- `build/experiments/snap_prototype/sapien/b2/runs/`: 800 full-resolution npz
  traces plus JSON metadata/metrics, organized by group, dt, button, case.
- `build/experiments/snap_prototype/sapien/b2/benchmark/`: 64 raw timing arrays.
- `build/experiments/snap_prototype/sapien/reference_evidence/`: accepted reference
  metrics and convergence summary snapshots; source references remain read-only.
- `build/experiments/snap_prototype/sapien/B1_MAP.csv`, `b1/`, and `B1_REPORT.md`:
  original B1 evidence, preserved without retrospective rescoring.

Offline re-evaluation of all 800 traces reproduced all pass flags/counts exactly;
floating metric quantities differed by at most 2.84218e-14 across the existing
NumPy versions. Simulation code and shared frozen files match runtime SHA256s.
B2 implementation fixes: two report-generation fixes, documented in the report;
no simulation-code fix or rerun was required after the full invocation.
