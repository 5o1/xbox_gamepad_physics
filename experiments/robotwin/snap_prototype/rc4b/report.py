"""Render the stopped Task R evidence without starting physics or changing scores."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--phase2', type=Path, required=True)
    a = parser.parse_args()
    rows = read(a.data/'r1/kinematic_index.json')
    summary = read(a.data/'r1/kinematic_summary.json')
    verification = read(a.data/'offline_verification.json')
    confirmed = sum(r['confirmed'] for r in rows)
    failures = [r for r in rows if not r['confirmed']]
    corrected_error = max(abs(r['corrected_ratio_auxiliary_only']-r['x_pred'])
                          for r in verification['aggregates'])
    base = a.data.resolve()
    report = [
        '# Task R: RC4 alternatives — stopped at R1', '',
        '## Failures and stop decision', '',
        f'**Critical gate failed. The kinematic path is mixed: {confirmed}/{len(rows)} cells satisfy the registered confirmation tolerance; {len(failures)}/{len(rows)} do not.** '
        'No cell satisfies the registered absent condition. All 15 mismatches are at 4 ms: A and Guide at both 64/16 and 128/16, and LB at 64/16, at all three depths. '
        'Every 1 ms cell and all D-pad cells are confirmed individually. The path-wide verdict remains mixed because confirmation requires every cell to pass.', '',
        'The full kinematic batch completed before its aggregate judgment was inspected. On discovering this failure, simulation work stopped. '
        'The dynamic sphere (ii), prismatic-articulation fingertip (iii), external-force control, L1 matrix candidates, S7, station timings, L2 design, and L4 design/issue draft were not executed. '
        'Their results are unknown. No alternative is viable on current Task R evidence, and no realtime-versus-RC4 trade-off is established.', '',
        'This is a measured failure of the registered fixed-command-depth gate, not a claim that the implicit-drive formula is disproved. '
        'The joint settles short of the commanded depth. An auxiliary calculation using actual joint displacement agrees with x_pred closely, but does not alter the registered denominator or verdict. '
        'No additional physics experiment was used to explain the failure.', '',
        '## Reviewer-verified context', '',
        'Phase 2 (`docs/reports/2026-11-19-snap-prototype/README.md`, Phase 2 section; read-only S3/S4 evidence) found RC4: '
        'at project iterations (1 ms 10/1, 4 ms 64/16), the kinematic-probe frozen v2 matrix fails K1/K6 and passes 12/32 on a3. '
        'The L2 external-forces flag does not change that probe outcome. Raising only the gamepad articulation position iterations to 32/1 and 128/16 passes 32/32; '
        'the station scene spreads that higher count to the robots and costs too much.', '',
        'Owner instruction, relayed November 20, 2026 (verbatim):', '',
        '> "RC4 alternatives. Find a fix for probe-contact under-convergence that does not raise the whole pad\'s solver iterations. ... Go through L1-L4 in order, as before. Report a ladder table and the station-scene cost for each viable option. ... If the result really is a trade-off between realtime and RC4 correctness, present both sides with numbers."', '',
        'The supplied PhysX 5.6.1 source research derives the TGS implicit-drive factor `x = 1/(1+a*r)`, `a = h*(h*k+c)`, '
        '`h = dt / position_iterations`, using the joint free response r; contact is not included in that response. '
        'The formula is at `physx/source/lowleveldynamics/shared/DyCpuGpuArticulation.h:74-90`; the prismatic free-response calculation and call are at '
        '`DyFeatherstoneArticulation.cpp:2648-2658` and the subsequent drive setup. The proposed mechanism is that a contact-held drive delivers approximately x*k*e instead of k*e, '
        'so the probe does less work than the spring stores. The iteration boost shrinks h.', '',
        'The reviewer recomputed the S3 linear-control prediction K6 = 7% * (1-x). Values below are predicted/observed percent Fp*T, ordered A/Guide/LB:', '',
        '| dt / position iterations | A | Guide | LB |',
        '|---|---:|---:|---:|',
        '| 1 ms / 10 | 0.439 / 0.426 | 0.804 / 0.754 | 0.136 / 0.134 |',
        '| 1 ms / 32 | 0.087 / 0.086 | 0.141 / 0.139 | 0.0253 / 0.0252 |',
        '| 4 ms / 64 | 0.221 / 0.215 | 0.391 / 0.366 | 0.066 / 0.066 |',
        '| 0.25 ms / 10 | 0.065 / 0.065 | 0.103 / 0.102 | 0.019 / 0.0189 |', '',
        'The open control matters: Phase 2 point-force cases with the L2 flag hold the commanded equilibrium almost exactly '
        '(A at 1 ms: 0.000006% T error). A drive balanced by external joint force therefore does not show the same (1-x) deficit in that historical result. '
        'A kinematic contact is solved inside the articulation after the drive (`DyFeatherstoneArticulation.cpp:4570-4733`); '
        'a dynamic-body or other-articulation contact is solved in the main partitioned solve before the drive (`DyTGSDynamics.cpp:2566-2588`). '
        'Whether RC4 exists on the fingertip path remains unmeasured in Task R.', '',
        f'Read-only source evidence consulted: `{a.phase2.resolve()}/S3_REPORT.md`, `{a.phase2.resolve()}/S4_REPORT.md`, '
        'and both supplied Phase 3 research reports (`a_physx_mechanisms/REPORT.md`, `b_prior_art/REPORT.md`). '
        'The exact-tag local source was also inspected. Primary documentation: '
        '[PhysX articulation drives](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/Articulations.html#articulation-drive-stability) and '
        '[PhysX TGS and solver iterations](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/RigidBodyDynamics.html).', '',
        '## R1 setup and registered judgment', '',
        'SAPIEN `3.0.3+concon.physx5.6.1.a3.l2dev1`, PhysX 5.6.1, CPU only, cpu_workers=0, no renderer, gravity zero. '
        'All runs used affinity [24], nice 19, one simulation process at a time on the shared node. CUDA_VISIBLE_DEVICES and DISPLAY were empty; '
        'OMP/MKL/OpenBLAS threads were 1; bytecode writes were disabled. No installation, engine build, environment edit, hardware I/O, or production change occurred.', '',
        'The fixture is the unchanged Phase 2 V2Model: one fixed root and one active button DOF, retaining built URDF child mass, COM, and principal inertia. '
        'This is a subsystem reduction, not a newly loaded full gamepad articulation or station. '
        'Generic cap collision geometry and the 4 mm kinematic sphere are the existing S3 fixture. '
        'Branch H only; relay off; limits widened to [-10T,10T]; nominal force drive; zero armature and friction; built damping; default CFM scale 0.025. '
        'The flag is set before scene construction and read back true in every cell. No mass, damping, or armature masking.', '',
        'Each cell starts at q = H_reference + e, velocity zero. A single unloaded zero-gain initialization step precedes the mass-matrix query; '
        'q and velocity are then reset before the 0.5 s hold. The kinematic sphere is initialized at the requested center and given that same target each frame. '
        'For the D-pad, center positions use the unchanged shared arc helper with the existing fixture axis +X and cap normal -Z. '
        'There is no approach ramp; this isolates static hold. The three requested e values are 0.1T, 0.3T, 0.6T beyond the H reference, including negative absolute q where appropriate. '
        'No other presser was constructed, so cross-presser placement equivalence remains untested.', '',
        'Steady F is the mean generalized contact impulse/dt over (0.4,0.5] s (100 samples at 1 ms, 25 at 4 ms). '
        'For the D-pad it is torque about the actual revolute axis from each contact point and impulse. '
        'All tails retain at least one contact point; maximum limit impulse is zero. Per-frame force, q, velocity, native drive impulse, '
        'contact counts/separations, and physics wall/CPU timing are retained. The reported generalized force units are N for prismatic buttons and N*m for the D-pad.', '',
        'Free response r is obtained through the existing read-only native adapter: createCache, commonInit, computeMassMatrix on the as-built one-DOF fixture; '
        'invert its 1x1 joint-space matrix. This uses runtime inertia, not protocol inertia as a substitute. '
        'The D-pad matrix includes the engine\'s actual revolute response. Its tiny pose-dependent float variation is retained per cell. '
        'The adapter retains one small cache per call until process exit, as documented in the Phase 2 implementation; 48 bounded queries were made. '
        'Native internal-constraint response and inverse M agree to within 1.01e-6 relative across the batch.', '',
        '| Button | Runtime M (kg or kg*m²) | r (inverse units) | H k (N/m or N*m/rad) | c (N*s/m or N*m*s/rad) |',
        '|---|---:|---:|---:|---:|',
    ]
    for name in ('A', 'Guide', 'LB', 'Dpad_up'):
        r = next(r for r in rows if r['button'] == name)
        report.append(f"| {name} | {r['free_mass_matrix'][0][0]:.10g} | {r['free_inverse_mass_matrix'][0][0]:.10g} | {r['nominal_k']:.10g} | {r['damping']:.10g} |")
    report += ['',
        'Matrix source: frozen built URDF SHA256 `b52c15ea8190854e97fec1ee17b61b4b69d1bf01739df3aaf016369ddac87ec1`. '
        'Nominal k and c come from the unchanged registered protocol and H branch, not identified hardware measurements. '
        'These are prototype parameters with the original applicability/uncertainty; no new physical parameter was adopted.', '',
        'Registered tests, unchanged: confirmed if **every** cell has `abs(F/(k*e)-x_pred) <= 0.25*(1-x_pred)+0.002`; '
        'absent if `abs(F/(k*e)-1) <= 0.002` everywhere; otherwise mixed. '
        'e in the registered result is the requested displacement. The independent offline check reproduced all 48 stored ratios, predictions, q errors, and judgments with zero discrepancies.', '',
        '### R1 complete kinematic table', '',
        'Presser (i) in every row. Effective island maximum equals the listed gamepad count: there is one dynamic articulation and a kinematic actor, which contributes no iteration count. '
        'This maximum follows from scene membership and source semantics, not a newly added runtime island binding.', '',
        '| Button | dt ms | pos/vel | e/T | F steady | F/(k*e) | x_pred | tolerance | q error %T | judgment |',
        '|---|---:|---|---:|---:|---:|---:|---:|---:|---|',
    ]
    flattened = []
    for r in rows:
        count = '/'.join(map(str, r['actual_iterations']))
        report.append(f"| {r['button']} | {r['dt']*1000:g} | {count} | {r['depth_over_T']:g} | {r['F_steady']:.8g} | {r['ratio']:.9f} | {r['x_pred']:.9f} | {r['confirmation_tolerance']:.9f} | {r['q_error_percent_T']:.7g} | {r['judgment']} |")
        flattened.append({key: r[key] for key in ('button', 'dt', 'depth_over_T', 'path', 'F_steady', 'F_steady_std', 'ratio', 'x_pred', 'confirmation_tolerance', 'confirmation_margin', 'q_error_percent_T', 'max_abs_q_error_percent_T', 'judgment', 'raw_trace', 'wall_us_per_step', 'cpu_us_per_step')})
    with (a.data/'kinematic_cells.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(flattened[0]))
        writer.writeheader()
        writer.writerows(flattened)
    report += ['',
        '| Presser/control | Completed cells | R1 path verdict | Island effective maximum |',
        '|---|---:|---|---|',
        '| (i) Kinematic sphere | 48/48 | **mixed**, 33 confirmed / 0 absent | 10/1,32/1,64/16,128/16 as tabulated |',
        '| (ii) Dynamic sphere, 0.2 kg | 0/48 | Unknown; stopped at (i) | Not measured; no hold mechanism selected or built |',
        '| (iii) Prismatic fingertip, 0.02 kg | 0/48 | Unknown; stopped at (i) | Not measured; no drive gains selected or built |',
        '| External qf = k*e, no presser | 0/48 | Equilibrium errors not measured in Task R | Not measured |', '',
        'The external-force control runner exists, but was not invoked after the critical failure. '
        'The historical Phase 2 A 1 ms error of 0.000006% T is retained as context only; it is not substituted for the requested Task R control.', '',
        '### What the saved traces establish, and what remains a hypothesis', '',
        f'Measured: all 15 registered failures settle below target; the largest tail depth error is {max(r["max_abs_q_error_percent_T"] for r in rows):.9g}% T '
        '(Guide, 4 ms 64/16, e=0.6T). At e=0.3T, A at 4 ms 64/16 has ratio 0.954304063 versus x_pred 0.968376700 and q error -0.435957866% T. '
        'Guide in the same setting has ratio 0.912693184 versus 0.944100988 and q error -0.998009258% T. '
        'LB has ratio 0.985996085 versus 0.990514562 and q error -0.136838760% T.', '',
        f'Auxiliary calculation, **not a rescoring**: replacing e only in an explanatory denominator with mean(q)-H_reference gives '
        f'`max abs(F/[k*(mean(q)-reference)] - x_pred) = {corrected_error:.9g}` across all 48 cells. '
        'For A/Guide/LB at 4 ms 64/16, e=0.3T, those auxiliary ratios are 0.968376441 / 0.944100554 / 0.990514109. '
        'This demonstrates an algebraic association between depth loss and the failed command-depth prediction. It does not prove what caused the depth loss and cannot convert mixed to confirmed.', '',
        'Untested cause hypothesis: default articulation contact CFM contributes to the depth loss, together with the static-contact bias/velocity-iteration solve. '
        'Source evidence makes this plausible: contact prep uses `1/(unitResponse+cfm)` '
        '([DyTGSContactPrep.cpp:854-864](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L854-L864)); '
        'CFM scales the link response while the implicit drive factor uses the free response. '
        'The source reading alone does not identify the measured cause.', '',
        'Proposed minimal discriminating experiment, **not executed**: rerun A/Guide/LB at e=0.3T, 4 ms 64/16 and 128/16, '
        'with the original default-CFM hold as control and only button-link CFM set to zero as intervention. '
        'Keep the frozen requested-depth denominator, tolerance, gains, mass, armature, initial placement, 0.5 s hold, and tail window unchanged. '
        'Measure q error, force ratio, contact separation, and the auxiliary actual-depth ratio. '
        'Support the hypothesis if CFM=0 removes most depth loss and brings the registered ratio within tolerance; '
        'refute CFM as the primary explanation if depth loss and registered mismatch persist at comparable magnitude. '
        'If that control passes, return to the reviewer before advancing; do not silently replace the registered denominator. '
        'This would be a hold-diagnostic control, not a claim that CFM fixes the frozen RC4 matrix (Phase 2 already found it did not).', '',
        '## Ladder status', '',
        'No rung was entered because R1 is a prerequisite. N/R means not run, not zero passes or an observed failure. '
        'No GO decision or station integration is supported.', '',
        '| Rung | Requested change or decision | point-force /184 | probe /32 | Worst K1/K5/K6 | pad-only cost | station cost |',
        '|---|---|---|---|---|---|---|',
        '| L1a | Contact-conditional k,c gain compensation using previous-step contacts | N/R | N/R | N/R | N/R | N/R |',
        '| L1b | Probe protocol proposal only if fingertip path absent | N/R | N/R | N/R; fingertip verdict unknown | N/R | N/R |',
        '| L1c alone | Gamepad 10/0 and 64/0 | N/R | N/R | N/R | N/R | N/R |',
        '| L1c + L1a | Zero velocity iterations plus compensation | N/R | N/R | N/R | N/R | N/R |',
        '| L1d | Other exposed settings considered below | N/R | N/R | N/R | N/R | N/R |',
        '| L2 | Thin solver batch-size binding design only; no build | N/R | N/R | Not reached | N/R | N/R |',
        '| L3 | Extension-point alternatives | N/R | N/R | Not reached; no prototype authorized | N/R | N/R |',
        '| L4 | Opt-in per-DOF drive-response scale/contact-aware response design and issue draft only | N/R | N/R | Not reached | N/R | N/R |', '',
        'S7 was not run because no L1 candidate passed. If it is later reached, preserve the exact S7 immutable-snapshot resource binding and the reviewer-authorized '
        'in-memory addition of only `3.0.3+concon.physx5.6.1.a3.l2dev1` to '
        '`xbox_gamepad_physics.robotwin.physical.NATIVE_D6_COMPATIBLE_VERSIONS`; retain a2/a3 entries and all other checks. '
        'This exception was **not applied** in Task R, which never loads that suite. The S4 report reproduces the original authorization.', '',
        '### L1d and other candidates skipped', '',
        'All candidates below are blocked by the R1 gate. Additional reasons from the two research reports are recorded without treating them as new experiments:', '',
        '| Candidate | Reason no Task R prototype was run |',
        '|---|---|',
        '| Contact/rest offsets, PCM, enhanced determinism | Phase 2 tested them without fixing the probe matrix; they do not change the drive x formula. |',
        '| CFM zero, tolerance length | Phase 2 CFM zero did not solve the full RC4 matrix; a new narrowly scoped static-hold control now needs reviewer direction. No such control was run. |',
        '| PGS | Phase 2 existing L1 evidence did not provide a full GO; R1 is specifically testing the TGS mechanism. |',
        '| Acceleration drive with matched physical gains | Source gives the equivalent implicit x; not a supported new remedy from these data. |',
        '| External-force flag off | Flag-on is required for this task; the flag already fixes the point-force path and does not remove RC4 in Phase 2. |',
        '| Friction-every-iteration | Research reports it is not wired into the TGS CPU context; fixture friction is zero. |',
        '| Restitution, friction coefficients, torsional friction | No physical basis for changing zero-friction, zero-restitution fixture parameters to remove this error. |',
        '| Contact impulse cap, depenetration cap, joint/link max velocity, sleep threshold | Contact/velocity caps or sleeping do not directly change x; no R1 evidence supports choosing a new value. |',
        '| Compliant contact | Would add an unidentified spring in series; needs fingertip compliance evidence. Material damping requires additional binding. |',
        '| CCD/speculative CCD | Source research says no relevant implementation on this TGS articulation path; not an exposed remedy. |',
        '| Dominance groups | Not exposed here; changes feedback and does not isolate contacting islands. |',
        '| Smaller dt or higher whole-pad iteration counts | Outside the requested remedy; boosted settings used only as registered R1 controls. |',
        '| Mass, damping, armature changes | Explicitly prohibited masking. |',
        '| Kinematic finger proxies with sampled force feedback | Station-integration architecture change; owner explicitly said list only, do not prototype. |',
        '| Contact-last, limit/friction backports, local repeated drive sweeps | Require engine changes/builds outside this execution scope; naive repeated TGS drive sweeps also multiply accumulated drive impulse. |', '',
        '## Runtime evidence and its limits', '',
        'The table below is **only the one-DOF static-hold fixture**, not a pad-only full-gamepad scene or station scene. '
        'Each value is a step-weighted mean over the three depth cells, measured inside Scene.step, pinned to core 24 at nice 19 on the shared node. '
        'Short 500/125-step holds are not a performance benchmark; CPU time helps identify scheduling delay. '
        'No viable alternative was found before stopping, so there is no missing measured station cost for a viable candidate. '
        'Station and full-pad costs remain unmeasured in Task R.', '',
        '| Button | dt ms | pos/vel | total hold steps | physics wall us/step | CPU us/step |',
        '|---|---:|---|---:|---:|---:|',
    ]
    for name in ('A', 'Guide', 'LB', 'Dpad_up'):
        for dt, pos, vel in ((.001, 10, 1), (.001, 32, 1), (.004, 64, 16), (.004, 128, 16)):
            group = [r for r in rows if r['button'] == name and r['dt'] == dt and r['actual_iterations'] == [pos, vel]]
            steps = sum(r['steps'] for r in group)
            wall = sum(r['wall_us_per_step']*r['steps'] for r in group)/steps
            cpu = sum(r['cpu_us_per_step']*r['steps'] for r in group)/steps
            report.append(f'| {name} | {dt*1000:g} | {pos}/{vel} | {steps} | {wall:.6g} | {cpu:.6g} |')
    report += ['',
        'Historical S7 full-pad shared-node reference only (different core and workload; not a Task R or station timing): '
        'baseline a3 used 105.4631 / 362.9174 wall us/step at 1 / 4 ms; l2_flag_boost used 210.221 / 686.0225. '
        'The boosted full frozen matrix passed 184/184 point-force and 32/32 probe cases; S7 retained 116/116 previously passing cases with persistent Pair failures. '
        'These historical numbers cannot price any unrun L1 alternative or establish the station realtime trade-off.', '',
        '## Unauthorized choices and inherited defaults', '',
        'No production default was changed. Choices not specified numerically by the reviewer are listed here so they remain reviewable:', '',
        '| Choice/default | Alternatives | Why / evidence boundary |',
        '|---|---|---|',
        '| Execute all kinematic cells first, then inspect the aggregate gate | Interleave pressers or run all R1 controls before judgment | A kinematic failure explicitly requires stopping; this avoids further physics after detecting it. Result: qf and both dynamic paths remain missing. |',
        '| Initialize at each requested depth; no approach ramp | Move in from a common free pose | Static holds isolate force at a fixed command and avoid relay/stop transients. Moving-presser equivalence is untested. |',
        '| Tail (0.4,0.5] s; arithmetic mean and standard deviation | Longer settle, shorter tail, median | Uses the last 0.1 s of the required 0.5 s hold. Raw traces allow another analysis, but no window was tuned to pass. |',
        '| One unloaded initialization step, then reset q and qvel | Query before first step | Existing native mass accessor needs initialized articulation data. The step is outside the measured hold. |',
        '| Runtime scalar inverse mass on S3 one-DOF reduction | Full-gamepad inverse matrix or nominal protocol inertia | Reuses the exact existing contact fixture, built inertials, and actual D-pad response. Full-pad coupling is not newly measured; native response cross-check agrees. |',
        '| Core 24, nice 19, cpu_workers=0, one process | Another core in 0–63 | Core 24 is in the allowed range. No core-idle selection was performed, so timings are shared-node observations only. |',
        '| Reuse existing Phase 2 native.so and a hash-matched built URDF | Rebuild adapter or use newer resources | Avoids builds and preserves Phase 2 inertial identity. No input files were modified. |',
        '| Read-only input discovery briefly listed filenames in the ST mirror | Restrict discovery strictly to Phase 2 and Task R paths | This exceeded the requested separation. No ST file content was used and no ST process or file was executed, changed, copied, or removed; discovery there was stopped. |',
        '| Existing fixture contact/rest offsets 10 um / 0, CFM 0.025, zero restitution/friction | Tune or eliminate contact compliance | Keep the S3 baseline; changing CFM before testing the registered prediction would obscure this result. |',
        '| Existing generic cap geometry, force cap 1e6, max velocity 1e6, fixed root, no gravity/link damping | Change collision shape, force/velocity limits, root dynamics | Inherited experimental fixture, not hardware calibration; no saturation/limit contact was observed. Per-cell metadata retains all readbacks. |',
        '| Frozen nominal H gains, no drive mode/physical parameter changes | Matched acceleration mode or tuned gains | Required mechanism control; branch H uses z=0 without relay. |',
        '| Existing scene defaults TGS/PCM on, enhanced determinism/CCD off, bounce threshold and other engine defaults unchanged | Explicitly override additional settings | Reuse V2Model constructor and installed wheel. No new solver behavior selected beyond required flag/counts. |',
        '| Measured-depth ratio as an auxiliary calculation | Replace registered denominator | Explanatory only; the registered verdict remains mixed. |',
        '| Zero diagnostic plots | Up to three plots allowed | The complete numerical table and raw data suffice for this gate; no renderer or plot process was needed. |',
        '| No dynamic-sphere pin/drive or fingertip stiffness selected | Stiff drive, world pin, or separate mechanism | Critical stop occurred first; choosing those values now would be unexecuted design work rather than measurement. |',
        '| Runner includes a qf mode but it was not invoked | Omit future command support | The requested control shares the same hold arithmetic; its implementation is unvalidated until the reviewer resumes R1. |', '',
        '## Bug budget and evidence corrections', '',
        'R1 budget: 3. Three analysis/metadata issues are recorded conservatively; none changes simulated forces, gains, counts, or registered judgments. No physics rerun followed the stop. The budget is exhausted for this step.', '',
        '| ID | Evidence | Fix | Result |',
        '|---|---|---|---|',
        '| B1 | Local analysis interpreter reported ModuleNotFoundError: numpy before reading NPZ data | Use the existing node environment for offline NPZ checks, standard-library local report generation | No installation; 48 completed traces checked, zero numerical discrepancies |',
        '| B2 | Inherited Model.metadata q0=0 disagrees with executed set_qpos(target) and the per-cell target_q field | Correct only runner metadata to q0=target; add explicit hold duration, limits, radius | Original raw sidecars preserved; actual initial state is target_q. Corrected metadata code not rerun; executed snapshot and SHA retained |',
        '| B3 | Local python -m report invocation imported experiments/__init__.py without src on PYTHONPATH and reported ModuleNotFoundError: xbox_gamepad_physics | Run the standard-library report as a file; update README handle | Report generation completes without project imports or installations |', '',
        'The registered mismatch is treated as a result, not reclassified as a bug. There is no permission to rerun, retune, or advance past this critical gate.', '',
        '## Verification handles and hashes', '',
        f'Local evidence root: `{base}`. Absolute node mirror, input locations, and execution command are in `execution.json`. '
        'The exact executed r1.py snapshot is `r1_executed.py`; the committed runner differs only in the metadata correction above. '
        f'Executed SHA256: `{summary["sources"]["experiments/robotwin/snap_prototype/rc4b/r1.py"]}`. '
        f'Native adapter SHA256: `{summary["adapter_sha256"]}`. '
        'All raw NPZ/JSON hashes are in `offline_verification.json` and `SHA256SUMS`; the latter also covers the report and CSV. '
        'Raw sidecars were copied byte-for-byte from the node. Original and executed source manifests remain in `r1/kinematic_summary.json`.', '',
        'One R1 cell reproduction handle (**not run after the critical stop**):', '',
        '```bash',
        'cd "$NODE_ROOT"',
        'export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1',
        'export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
        '  -m experiments.robotwin.snap_prototype.rc4b.r1 \\',
        '  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" \\',
        '  --output "$OUT/reproduce_r1_cell" --path kinematic \\',
        '  --buttons A --grid 2 --depths 0.3',
        '```', '',
        'One unchanged frozen v2 matrix cell reproduction handle (**not executed in Task R; baseline flag-on, not an L1 candidate**):', '',
        '```bash',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
        '  -m experiments.robotwin.snap_prototype.rc.full_l2 \\',
        '  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" \\',
        '  --output "$OUT/reproduce_matrix_cell" --groups l2_flag \\',
        '  --buttons A --dt 0.004 --cases C5r@r4',
        '```', '',
        'That existing runner calls the unchanged `metrics.evaluate(..., protocol_version=2)` and shared D-pad helper. '
        'R1 static holds are mechanism measurements outside the frozen matrix and are not mislabeled K1/K5/K6 scores. '
        'No frozen protocol, production source, existing experiment source, test, default, SAPIEN, PhysX, shared environment, or sibling project file was edited. '
        'No push, tag, upstream issue submission, or production adoption was performed.', '',
        'Reviewer question: May I run the additional default-CFM versus CFM=0 static-hold control described above, '
        'keeping the registered ratio and threshold unchanged, before resuming the rest of R1?', '',
    ]
    (a.data/'R_REPORT.md').write_text('\n'.join(report))
    hashes = []
    for f in sorted(a.data.rglob('*')):
        if f.is_file() and f.name != 'SHA256SUMS':
            hashes.append(f'{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.relative_to(a.data)}')
    (a.data/'SHA256SUMS').write_text('\n'.join(hashes)+'\n')
    print(a.data/'R_REPORT.md')


if __name__ == '__main__':
    main()
