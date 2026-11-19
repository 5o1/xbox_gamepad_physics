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

## Ruling S-1: full v2 and frozen pad comparison

`full_v2.py` executes every frozen point-force and probe profile for baseline,
TGS 1/1 and PGS. It explicitly requests protocol version 2 and uses the shared
D-pad arc helper in the fixture's press-axis frame. Only the articulation
iterations change for TGS 1/1; probe iterations retain their original policy.
Raw files preserve complete case identifiers, including decimal points.

After mirroring the unchanged `src/`, `tests/`, shared module and backend code:

```bash
export PYTHONPATH=src:.
OUT=build/experiments/snap_phase2/sapien
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.full_v2 \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/s3_s4/snap"
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.full_v2 \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/s3_s4/length1" \
  --length-only
```

The length-only control runs in a separate fresh process and constructs
PhysxEngine(1, 0.2) first; 0.2 is the existing tolerance-speed default.

`pad_suite.py` invokes the original timestep suite with public scene config and
post-load articulation setters, recording native readbacks and physics-step
wall/CPU time. The original suite's `accepted` flag still checks for baseline
iterations. Per-case physics results remain unchanged and are compared directly.

```bash
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.pad_suite \
  --resources "$PAD_RESOURCES" --output "$OUT/s3_s4/pad/$CANDIDATE/dt$DT_MS" \
  --candidate "$CANDIDATE" --dt "$DT"
```

The public-resource path attempts preparation even when all built output files
exist. A source mirror without its matching package resource lock cannot use
that path. Stop on that prerequisite failure and report it; do not install a
package, rebuild a shared resource tree, or silently patch the resolver.
The executor has an existing immutable-snapshot binding, which requires reviewer
direction when the requested timestep suite forces public resource preparation.

`report_full.py --data build/experiments/snap_phase2/sapien/s3_s4` creates
`S2_REPORT.md`, all per-case comparison tables and criterion failure quantities.
Place the reviewer ruling verbatim in `s3_s4/ruling_S1_VERBATIM.md` first.

## Ruling S-2: RC4 probe-contact controls

S4 is canceled. Use only the existing a3 environment; do not inspect or run the
new L2 environment until the reviewer declares it ready.

`rc4_plan.json` defines the hypotheses and refutation controls. `rc4.py` runs
the six offset/rest-offset combinations, the position-iteration boost, PCM off,
and enhanced determinism, each over all 32 frozen v2 probe cases. It also runs
the branch-H-only, widened-limit slow controls and exact-load replays. Probe
iterations, physical damping, mass and armature remain unchanged. The extra
0.25 ms and 4 ms/10/1 cases are diagnostic controls, not accepted policies.

```bash
export PYTHONPATH=src:.
OUT=build/experiments/snap_phase2/sapien
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.rc4 \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/rc4/data" \
  --stage probes
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.rc4 \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/rc4/data" \
  --stage controls
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.rc4_work \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/rc4/work_audit"
```

The actuator-work audit logs actual native probe motion in three repeated
prismatic controls. It does not alter the frozen work metric. The D-pad replay
impulse budget does not close under the retained scalar diagnostic; its replay
and candidate kick-work quantities must not certify energy conservation.
Contact-mode and prismatic replay budgets are independently checked.

The report distinguishes the D-pad released-stop violation from contact
penetration at the nominal bottom. Native callback separations use
`contact_count` as their validity mask; zero sentinels without contacts are not
measurements. The analytic end-pose sphere-box gap has a different sample time.

After retrieval, place S-2 verbatim in `rc4/ruling_S2_VERBATIM.md` and retain
`rc4/verification.json`. Run:

```bash
python3 experiments/robotwin/snap_prototype/rc/report_rc4.py \
  --data build/experiments/snap_phase2/sapien/rc4
```

This writes `S3_REPORT.md`, `rc4/per_run.csv` and `rc4/probe_failures.csv`.
It proposes an additional native substep-work audit for owner review; it applies
no metric change or production solver-policy change.

## Ruling S-3: L2 factorial and pad check

The reviewer declared the separate L2 wheel ready. `full_l2.py` reuses the v2
drive/profile/scoring loop and supplies only the three requested factors through
its model factory. CFM is set with the new link binding; the adapter only reads
diagnostics. Native flag, CFM and iteration readbacks are stored in each sidecar.
`a3_boost_control` must run in the original environment; the four L2 groups must
run in the separate read-only L2 environment.

```bash
export PYTHONPATH=src:.
OUT=build/experiments/snap_phase2/sapien
nice -n 19 taskset -c "$CORE" "$NODE_L2_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.full_l2 \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/s6_s7/snap" \
  --groups l2_flag l2_flag_cfm0 l2_flag_boost l2_flag_cfm0_boost
nice -n 19 taskset -c "$CORE" "$NODE_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.full_l2 \
  --urdf "$NODE_URDF" --library "$OUT/native.so" --output "$OUT/s6_s7/snap" \
  --groups a3_boost_control
```

For S7, `pad_suite.py --snapshot-binding` uses the executor's existing
immutable-snapshot `resource_root` binding. Use that same option and resource
root for baseline and selected L2 runs. It avoids preparation without creating a
resource lock or modifying resources. The boosted counts apply to the entire
gamepad articulation. Digital-only CFM targets, if selected, come from the frozen
motion contract; analog triggers and stick tilt links stay outside that set.
Use a new output directory for a fresh run; the suite refuses to overwrite one.

```bash
nice -n 19 taskset -c "$CORE" "$NODE_L2_ENV/bin/python" \
  -m experiments.robotwin.snap_prototype.rc.pad_suite \
  --resources "$PAD_RESOURCES" --output "$OUT/s6_s7/pad/$SELECTED/dt$DT_MS" \
  --candidate "$SELECTED" --dt "$DT" --snapshot-binding --library "$OUT/native.so" \
  --allow-l2-native-cone
```

The initial S7 attempt stopped because the source native-cone allowlist names
a2/a3 exactly. The reviewer then authorized `--allow-l2-native-cone`: it appends
only `3.0.3+concon.physx5.6.1.a3.l2dev1` to the in-memory
`xbox_gamepad_physics.robotwin.physical.NATIVE_D6_COMPATIBLE_VERSIONS` tuple
inside the experiment wrapper's context. It preserves a2/a3, actual package
metadata, the guard function and all other checks; `src/` remains untouched.
Every run records module, symbol, before/after values, justification and
restoration in `native_cone_allowlist_exception.json` and `override_receipt.json`.
The justification and B2 patch/report hashes are retained with S7 evidence.
Baseline uses the original environment and `--candidate baseline` with the same
snapshot binding, **without** `--allow-l2-native-cone`; no allowlist patch is
applied to baseline. The flag rejects any wheel other than the exact authorized
L2 version. Stop when the requested comparison cannot execute.

`report_l2.py --data build/experiments/snap_phase2/sapien/s6_s7` writes
`S4_REPORT.md`, the selection and all comparison tables. Place the reviewer
ruling verbatim in `s6_s7/ruling_S3_VERBATIM.md` first. The passing combination
with the fewest factors is selected; the a3 control remains report-only.
Also retain `s6_s7/S7_EXCEPTION_RULING_VERBATIM.md` for the approved exception.
The updated report preserves the initial loader rejection as historical evidence,
compares every pad case and records shared-node timing. Original suite-level
`accepted` flags remain unchanged: they check baseline iteration counts and
historical result counts in addition to per-case criteria. Use the original
per-case results for the requested non-regression comparison, retaining known
failures and improvements explicitly.
