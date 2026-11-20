# Task R: RC4 mechanism and alternatives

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

The initial commanded-depth gate remains **mixed**, with 33/48 confirmed cells.
[Ruling R-1](RULING_R1.md) authorizes a separately labeled post-hoc drive gate
using actual displacement, while preserving that original result. The revised
kinematic gate is confirmed (48/48); the dynamic sphere and articulation fingertip
paths are absent (48/48 each). The external qf control is also absent. Default-CFM
versus CFM-zero holds are report-only controls, not a replacement acceptance gate.

New R1 paths use `--path dynamic`, `--path fingertip`, and `--path qf` in a fresh
output directory. The dynamic sphere is pinned to world in translation through
an independent D6 joint. The fingertip is a separate fixed-root prismatic
articulation; neither presser is attached to the gamepad. The CFM control uses
`--path kinematic --buttons A Guide LB --grid 2 3 --depths 0.3`, once with default
CFM and once with `--cfm-zero`. Keep the original raw kinematic evidence intact.

The first run inherited the fixture's inaccurate `q0=0` metadata field. Actual
initial q was `target_q`, as shown in the executed code and traces. The runner
now records that value explicitly; this metadata-only correction has not been
rerun. Preserve the original raw sidecars and `r1_executed.py` in the evidence.

Run the unchanged frozen v2 matrix through the existing runner with an experiment
model factory. Execute L1a before L1c and L1a+L1c; inspect every complete result:

```bash
taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc4b.matrix \
  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" \
  --output "$OUT/revision1/matrix" --candidate l1a
```

Candidates are `baseline`, `l1a`, `l1c`, and `l1a_l1c`. All point-force cases pass;
L1a and the combination pass 30/32 probes, retaining the 4 ms D-pad K5 failures.
No L1 configuration is a full GO, so S7 is not entered. Contact classification
uses the previous step's presser contact list; point-force gains remain nominal.
Readbacks, gain writes, and step timing are retained separately from the frozen
scoring trace. `cost.py` reuses the existing AQ station benchmark with the S7
snapshot binding and exact in-memory L2 native-cone exception; use separate
formal output directories from the setup smoke check. Full-pad timing has no
prototype snap integration; the matrix retains the snap correctness evidence.

Generate the revised report after collecting summaries and completing the
offline raw-trace verification on the node. Large matrix/cost inputs and raw
traces stay on the node; copy indexes, CSVs, verification, and hashes locally:

```bash
python experiments/robotwin/snap_prototype/rc4b/report_revision.py \
  --data build/experiments/snap_phase3/rc4
```

The report uses saved verification and never starts a simulation or replaces
frozen scoring. `report.py` is the historical pre-ruling report generator and
should only be used to reproduce that earlier report. L1b is a proposal only;
L2/L4 documents and the upstream issue remain unimplemented and unsent.
