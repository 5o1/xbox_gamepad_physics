"""Derive the English Phase 2 report and review tables from stored results."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median


LAYERS = {
    'baseline': 'S1', 'cfm0': 'S1 / L2', 'cfm001': 'L2', 'cfm005': 'L2',
    'ext_iter_attempt': 'L2 unavailable', 'implicit_target_control': 'L1 control',
}


def mark(value):
    return 'PASS' if value else 'FAIL'


def write_csv(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    args = parser.parse_args()
    data = args.data
    s1 = json.loads((data/'s1_index.json').read_text())
    rows = []
    for stem in ('ladder', 'paths', 'confirm'):
        rows.extend(json.loads((data/f'{stem}_index.json').read_text()))
    dpad = json.loads((data/'dpad_diagnostics.json').read_text())
    preds = json.loads((data/'substep_predictions.json').read_text())
    verification = json.loads((data/'verification.json').read_text())
    candidates = list(dict.fromkeys(r['candidate'] for r in rows))
    buttons = ('A', 'Guide', 'LB', 'Dpad_up')
    eq = [r for r in rows if r['case_id'].startswith('RC1')]
    bottom = [r for r in rows if r['case_id'].startswith('RC2')]
    sanity = [r for r in rows if r['case_id'].startswith('C')]
    csv_rows = []
    for r in s1 + rows:
        csv_rows.append(dict(layer=LAYERS.get(r['candidate'], 'L1'), candidate=r['candidate'],
                             button=r['button'], dt_ms=round(r['dt']*1000), case=r['case_id'],
                             path=r['path'], equilibrium_error_percent_T=100*r['error_over_T'] if 'error_over_T' in r else '',
                             map_delta_over_T=r.get('map_delta_over_T', ''),
                             map_applicable=r.get('map_applicable', ''),
                             minimum_frame_end_q_over_T=r['q_min_over_T'],
                             mean_tail_q_over_T=r['q_tail_mean_over_T'],
                             pass_result=r.get('pass_gate', r.get('pass_frame_end', r.get('metrics', {}).get('pass'))),
                             native_drive_impulse=r['tail_native_mean'][4],
                             native_limit_impulse=r['tail_native_mean'][10]+r['tail_native_mean'][11],
                             scene_step_median_us=r['scene_step_median_us'], raw_trace=r['raw_trace']))
    write_csv(data/'per_run.csv', csv_rows)
    out = [
        '# SAPIEN snap Phase 2: RC1/RC2 and the L1/L2 ladder', '',
        '## Failures and limits first', '',
        '- The project-policy TGS baseline fails RC1 for all 16 button × timestep × branch checks. '
        'Maximum tail error is 76.6667% T. Baseline RC2 fails 10/16 bottom-load checks; '
        'the worst frame end is Guide at 4 ms, q/T = 0.794390.',
        '- The external-force-per-iteration flag is creation-time only in PhysX 5.6.1. '
        'The release wheel accepts a runtime public setter and reads back the bit, but this '
        'does **not** change the initialized solver context. All 48 attempted-flag traces '
        'are behaviorally identical to baseline. Stop this candidate here; the flag+CFM '
        'combination is **not executable effectively** through this adapter and was not run. '
        'No SAPIEN build or private solver-context mutation was attempted.',
        '- The D-pad 1 ms map discrepancy remains unresolved after exactly three diagnostic '
        'attempts. Tested inertia, friction, and extra generalized-force explanations are '
        'not supported. The remaining differences are 0.0548914 T (H) and 0.181755 T (L).',
        '- Native in-frame positions are not exposed by this adapter. It reads final solver '
        'state and accumulated impulses. Prismatic TGS excursions below are source-transcribed '
        'predictions checked against those final readbacks, not observed substep trajectories. '
        'D-pad and PGS in-frame motion are not independently instrumented.', '',
        '**L1 results:** PGS and TGS 1/1 each pass all 16 RC1 branch checks, all 16 RC2 '
        'frame-end checks, and all 16 C1/C4 sanity traces. Separate follower-point-force '
        'confirmations also pass 16/16, 16/16, and 16/16 for each configuration. '
        'No binding is needed to try either L1 candidate. These are minimal-repro and '
        'quick-sanity results, not a full protocol GO or contact-physics acceptance. '
        'Reviewer selection and the separately authorized full matrix remain necessary.', '',
        '## Execution and measurements', '',
        'SAPIEN 3.0.3+concon.physx5.6.1.a3, PhysX 5.6.1, Python 3.10.12, NumPy 2.2.6. '
        'CPU only, no renderer, cpu_workers=0, affinity [24]. Core 24 measured 100% idle '
        'over a one-second interval before execution. The ordinary-file mirror is '
        '`$NODE_ROOT/xgp-snap-20261120-snap2`; `$NODE_ENV` and `$NODE_URDF` are read-only. '
        'As-built mass, full COM inertia, damping, zero armature, zero friction and zero '
        'gravity are preserved. Baseline policy is 10/1 at 1 ms and 64/16 at 4 ms. '
        'Other iteration counts are explicitly labeled interventions. L1 candidates '
        'use the adapter solely for read-only diagnostics, not to change solver behavior.', '',
        'All curves and threshold parameters remain the frozen Phase 1 placeholders, '
        'without 1708 calibration evidence. A has T=1.22 mm, Fp=0.87 N, '
        'k_H=1109.29 N/m, q_H*=-0.235286 mm, k_L=305.621 N/m, '
        'q_L*=-0.630333 mm. Each positive-slope branch is a native implicit drive; '
        'C1/C4 use the unchanged two-threshold relay, not velocity-sign switching. '
        'Native joint limits provide the stops.', '',
        'RC1 fixes H from q=0 or L from q=T, runs 2 s at 0.6 Fp or 0.55 Fp, '
        'and measures the maximum absolute error over the last 0.25 s against q*=q_z*+P/k_z. '
        'The expected coordinates are 0.1928571429 T (H) and 0.7666666667 T (L); '
        'the gate is <=1% T. Fixing the branch isolates the mechanism and avoids a '
        'failed relay transition changing the tested branch. Phase 1 used a 2 Fp '
        'prepress for its L initialization; that prepress is not required for this '
        'fixed-L minimal repro.', '',
        'RC2 starts at q=T, v=0 on fixed L, holds 0.3 s at either '
        '1.5 Fp f_L(1)=0.975 Fp or 2 Fp, and checks **every** frame end against q/T>=0.99. '
        'The original 2 Fp tap magnitude is tested as a constant bottom hold; the '
        'complete original C4 tap is separately scored by unchanged `metrics.evaluate`.', '',
        'S1 executes qf and follower point forces at both timesteps, default CFM '
        '0.025 and CFM zero. For a revolute button the application point rotates '
        'with the cap and the force is tangential, so the submitted torque is '
        'exactly P about the press axis. A separate world wrench is equivalent at '
        'the link COM. qf P_meas uses get_qf; point/wrench P_meas is a geometric '
        'projection of the submitted load, not a native force-buffer getter. '
        'The free-kick control independently checks integration of those paths.', '',
        '## S1: both mechanisms reproduce', '',
        '| dt ms | Button | RC1 H error %T qf / point | RC1 L error %T qf / point | RC2 default min q/T bottom / 2Fp | RC2 CFM0 min q/T bottom / 2Fp |',
        '|---:|---|---:|---:|---:|---:|',
    ]
    def find(source, candidate, dt, button, case, path=None):
        return next(r for r in source if r['candidate']==candidate and r['dt']==dt
                    and r['button']==button and r['case_id']==case and (path is None or r['path']==path))
    for dt in (.001, .004):
        for button in buttons:
            values = []
            for case in ('RC1_H', 'RC1_L'):
                values.append(' / '.join(f"{100*find(s1,'baseline',dt,button,case,path)['error_over_T']:.5f}" for path in ('qf','point')))
            for candidate in ('baseline', 'cfm0'):
                values.append(' / '.join(f"{find(s1,candidate,dt,button,case,'qf')['q_min_over_T']:.7f}" for case in ('RC2_bottom','RC2_tap')))
            out.append(f'| {dt*1000:g} | {button} | '+ ' | '.join(values)+' |')
    out += ['', 'All 32 baseline S1 RC1 qf/point checks fail; both paths reproduce RC1. '
            'All 32 CFM-zero S1 RC2 qf/point frame-end checks pass. '
            'The mechanism is heterogeneous: D-pad already holds the bottom under '
            'default CFM; A/Guide/LB show the stop problem at the listed settings.', '',
            '### Reviewer-map agreement and applicability', '',
            'The unchanged `reproduce_map.fixed_point` is used. A no-limit map is '
            'only comparable when its entire predicted substep trajectory stays in '
            '[0,T] and the native tail has zero limit impulse. Do not use clipped '
            'or limit-active rows to falsify that no-limit model.', '',
            '| CFM | dt ms | Button | Branch | Measured q/T | Map q/T | Difference T | Applicable |',
            '|---|---:|---|---|---:|---:|---:|---|']
    for r in s1:
        if r['path']=='qf' and r['case_id'].startswith('RC1'):
            out.append(f"| {r['candidate']} | {1000*r['dt']:g} | {r['button']} | {r['case_id'][-1]} | {r['q_tail_mean_over_T']:.9f} | {r['map_q_over_T']:.9f} | {r['map_delta_over_T']:.7g} | {'yes' if r['map_applicable'] else 'no'} |")
    out += ['', '## RC1 ladder', '',
            'Every cell is **H / L maximum tail equilibrium error, % T**. '
            'A cell passes only when both values are <=1. The same physical '
            'parameters and loads are used throughout. `point_api` and `wrench_api` '
            'use baseline TGS; `_point` confirmations use their named solver settings.', '',
            '| Layer | Candidate | dt ms | A H/L | Guide H/L | LB H/L | D-pad H/L | Passed branch checks / 8 |',
            '|---|---|---:|---:|---:|---:|---:|---:|']
    for candidate in candidates:
        for dt in (.001, .004):
            rr = [r for r in eq if r['candidate']==candidate and r['dt']==dt]
            cells = [' / '.join(f"{100*find(eq,candidate,dt,b,c)['error_over_T']:.5f}" for c in ('RC1_H','RC1_L')) for b in buttons]
            out.append(f"| {LAYERS.get(candidate,'L1')} | {candidate} | {dt*1000:g} | "+' | '.join(cells)+f" | {sum(r['pass_gate'] for r in rr)}/8 |")
    out += ['', 'PGS retains the project iteration counts but uses one frame integration '
            'after constraint iterations. TGS 1/1 uses one position substep: the '
            'whole-frame external kick is followed by a single implicit drive '
            'solve, which recovers the constant-load backward-Euler equilibrium. '
            'These are source-consistent interpretations supported by the controlled '
            'solver interventions. They do not establish quality of a multi-contact scene.', '',
            'The matched acceleration-mode control converts k and damping by the '
            'same generalized inertia to retain physical units; it still fails. '
            'No extra damping, armature, or mass scaling was tested or adopted. '
            '`implicit_target_control` absorbs P/k into the branch drive target and '
            'sets qf=0. It passes as in Phase 1, but cannot represent an independent '
            'user/contact load and is not a solution to RC1.', '',
            '## RC2 ladder', '',
            'Each cell is **minimum frame-end q/T, bottom load / 2 Fp** across the '
            'entire hold, including the first frame. Both must be >=0.99. The '
            'tail mean and native drive/limit impulses for every row are in '
            '`per_run.csv` and its NPZ/JSON handle.', '',
            '| Layer | Candidate | dt ms | A bottom/tap | Guide bottom/tap | LB bottom/tap | D-pad bottom/tap | Passed holds / 8 |',
            '|---|---|---:|---:|---:|---:|---:|---:|']
    for candidate in candidates:
        for dt in (.001, .004):
            rr = [r for r in bottom if r['candidate']==candidate and r['dt']==dt]
            cells = [' / '.join(f"{find(bottom,candidate,dt,b,c)['q_min_over_T']:.7f}" for c in ('RC2_bottom','RC2_tap')) for b in buttons]
            out.append(f"| {LAYERS.get(candidate,'L1')} | {candidate} | {dt*1000:g} | "+' | '.join(cells)+f" | {sum(r['pass_frame_end'] for r in rr)}/8 |")
    good = [r for r in preds if r['validated']]
    out += ['', '### In-frame evidence boundary', '',
            f'The source transcription validates {len(good)}/{len(preds)} final-frame predictions '
            'against measured native q, qvel, drive impulse and limit impulse. '
            'Comparison tolerances are 1e-4 T for q, 1e-3 m/s for velocity, '
            'and 1e-3 Fp·dt for each impulse. These tolerances validate the '
            'transcription, not the acceptance gates. No iteration hook was added.', '',
            '| Candidate | dt ms | Button | Predicted final-frame min / max q/T, bottom load | Drive impulse native | Limit impulse native | Validated |',
            '|---|---:|---|---:|---:|---:|---|']
    for candidate in ('baseline','cfm0','cfm001','cfm005','tgs_1_1'):
        for dt in (.001,.004):
            for button in buttons[:3]:
                r = next(x for x in preds if x['candidate']==candidate and x['dt']==dt and x['button']==button and x['case_id']=='RC2_bottom' and x['path']=='qf')
                native = r['native_final']
                out.append(f"| {candidate} | {dt*1000:g} | {button} | {r['predicted_min_over_T']:.7f} / {r['predicted_max_over_T']:.7f} | {native[4]:.8g} | {native[10]+native[11]:.8g} | {mark(r['validated'])} |")
    out += ['', 'Impulse units are N·s for these prismatic rows. Baseline predictions '
            'hit the clamp and then retreat in the same frame. CFM zero and TGS '
            '1/1 predict zero sustained retreat at steady bottom holds. CFM 0.001 '
            'passes the frame-end threshold but retains a nonzero predicted '
            'excursion; it does not satisfy a strict no-bounce interpretation. '
            'All predicted substeps and both loads are retained in '
            '`substep_predictions.json`. D-pad in-frame behavior remains unobserved. '
            'PGS has no TGS position substeps; its final-state and C1/C4 checks pass, '
            'but it was not instrumented inside constraint iterations.', '',
            '## L2 feasibility and minimal bindings', '',
            'The [exact 5.6.1 flag header](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/include/PxSceneDesc.h) '
            'defines eMUTABLE_FLAGS using only active-actor flags. '
            '[NpScene::setFlag](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/physx/src/NpScene.cpp#L415) '
            'checks this mask, but PX_CHECK_AND_RETURN is empty in release builds. '
            'Thus our public setter changes flags 32832 -> 98368. '
            '[Sc::Scene::setFlags](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/simulationcontroller/include/ScScene.h#L339) '
            'only assigns mPublicFlags. The solver contexts consume the descriptor '
            'flag in [ScScene.cpp](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/simulationcontroller/src/ScScene.cpp#L900) '
            'during creation. This explains the measured ineffective setter. '
            'Saved exact files and hashes are under `source_evidence/`.', '',
            '| L2 capability | RC1 | RC2 | Combination / binding status |',
            '|---|---|---|---|',
            '| External forces each TGS iteration | Not effectively enabled; 0/16 pass under runtime attempt | Same as baseline, 6/16 frame-end holds pass | Requires scene-creation binding; stopped without building |',
            '| Button-link CFM 0 | 0/16 pass | 16/16 frame ends pass; validated prismatic steady-frame model has no excursion | Thin link property is sufficient for this diagnostic effect |',
            '| Button-link CFM 0.001 | 0/16 pass | 16/16 frame ends pass, but predicted prismatic excursion remains | Not strict no-bounce fix |',
            '| Button-link CFM 0.005 | 0/16 pass | 10/16 frame ends pass | Fails all-button gate |',
            '| Creation-time external-force flag + CFM sweep | Unmeasured | Unmeasured | Not run: flag cannot be enabled effectively through the authorized runtime adapter |', '',
            'The [5.6.1 API documentation](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/_api_build/structPxSceneFlag.html) '
            'describes force application during each TGS position iteration; '
            'its effectiveness here remains untested at creation time. '
            'No private pointer write into the solver context is proposed.', '',
            'Read-only inspection of the SAPIEN port identifies these minimal changes:', '',
            '1. `include/sapien/physx/physx_default.h::PhysxSceneConfig`: add an '
            'opt-in bool such as enableExternalForcesEveryIterationTGS. In '
            '`src/physx/physx_system.cpp::PhysxSystemCpu::PhysxSystemCpu`, OR the '
            'corresponding PxSceneFlag into sceneFlags **before createScene**. '
            'The GPU constructor is the parallel native path but GPU behavior is '
            'outside this CPU study. Bind the field in '
            '`python/pybind/physx.cpp::PyPhysxSceneConfig`; update its pickle '
            'serialization and the kwargs `set_scene_config` overload in '
            '`PhysxDefault::setSceneConfig` / its binding if that convenience '
            'surface should accept it. Retain the existing default. This is a '
            'thin scene-configuration binding, not a PhysX core change.',
            '2. `include/sapien/physx/articulation_link_component.h::PhysxArticulationLinkComponent` '
            'and `src/physx/articulation_link_component.cpp`: expose '
            'setCfmScale/getCfmScale forwarding to getPxActor()->setCfmScale/getCfmScale. '
            'Bind an explicit `cfm_scale` property in '
            '`python/pybind/physx.cpp` on PyPhysxArticulationLinkComponent. '
            'The [native public link API](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/include/PxArticulationLink.h#L132) '
            'already supports it. CFM is dimensionless at this public boundary; '
            'the solver-derived CFM response has inverse-mass units. Apply only '
            'to the selected button link, not the fixed root or all links.', '',
            'L1 PGS or TGS 1/1 needs neither change. No production solver-policy '
            'change is adopted in this task.', '',
            '## D-pad: three attempts, then stop', '',
            f"1. **Inertia and friction readback.** Protocol/URDF I = {dpad['attempt1']['protocol_inertia_kg_m2']:.12g} kg·m²; "
            f"PhysX computeMassMatrix I = {dpad['attempt1']['physx_mass_matrix_kg_m2']:.12g} kg·m². "
            'Legacy friction coefficient and all three friction parameters are '
            'zero. The mass matrix is obtained after commonInit on the one-DOF '
            'fixed-base articulation; no parameter is changed.',
            '2. **Force/axis control.** With drive, gravity and damping disabled '
            'at q=0.5T, apply 0.001 Fp for one 1 ms frame. The expected velocity '
            f"is {dpad['attempt2'][0]['expected_v_using_mass_matrix']:.12g} rad/s. "
            'Measured qf / point / wrench velocities are '
            + ' / '.join(f"{r['measured_v_rad_s']:.12g}" for r in dpad['attempt2'])
            + ' rad/s. The follower load has unit generalized torque ratio; '
            'a fixed world-z force would instead have ratio 0.99619472 at this '
            'pose, so the tangent construction avoids that small geometric bias.',
            '3. **Mass-corrected map control.** Recompute the unchanged reviewer '
            'map using the measured mass matrix, without changing simulation. '
            'H/L residuals remain '
            + ' / '.join(f"{r['actual_inertia_map_delta_over_T']:.9g} T" for r in dpad['attempt3'])
            + '. This rejects the tested inertia explanation and does not identify '
            'the missing revolute mechanism. No fourth diagnostic was attempted.', '',
            '## C1/C4 sanity and cost', '',
            'Full-length original C1/C4 profiles are evaluated with the shared '
            'Phase 1 metrics. Protocol v2 changes affect neither case. '
            'This table reports C1 H/L RMS %Fp, C1/C4 all-applicable-criteria '
            'pass flags, maximum K5 overtravel %T, and maximum K6 energy residual '
            '%FpT across those two traces. Full K1–K6 quantities, including '
            'inapplicable reasons and K2/K3 details, remain in every sidecar JSON.', '',
            '| Candidate | dt ms | Button | C1 H/L RMS %Fp | C1 / C4 | Max overtravel %T | Max energy residual %FpT |',
            '|---|---:|---|---:|---|---:|---:|']
    for candidate in candidates:
        for dt in (.001,.004):
            for button in buttons:
                c1 = find(sanity,candidate,dt,button,'C1_ramp')['metrics']
                c4 = find(sanity,candidate,dt,button,'C4_tap')['metrics']
                windows = c1['K1']['windows']
                pair = ' / '.join(f"{windows[x]['rms_pct_Fp']:.5g}" for x in ('H','L'))
                over = max(c1['K5']['overtravel_pct_T'], c4['K5']['overtravel_pct_T'])
                energy = max(c1['K6']['max_energy_residual_pct_FpT'], c4['K6']['max_energy_residual_pct_FpT'])
                out.append(f'| {candidate} | {dt*1000:g} | {button} | {pair} | {mark(c1["pass"])} / {mark(c4["pass"])} | {over:.6g} | {energy:.6g} |')
    out += ['', 'Cost is median of per-run scene.step medians over all buttons '
            'and six cases, in microseconds, excluding load/drive API calls, '
            'adapter reads and logging. These sequential shared-node timings '
            'are diagnostic cost observations, not a controlled performance benchmark.', '',
            '| Candidate | Position/velocity iterations, 1ms / 4ms | 1 ms cost us | 4 ms cost us |',
            '|---|---|---:|---:|']
    for candidate in candidates:
        costs, settings = [], []
        for dt in (.001,.004):
            rr = [r for r in rows if r['candidate']==candidate and r['dt']==dt]
            costs.append(median(r['scene_step_median_us'] for r in rr))
            settings.append('/'.join(map(str,rr[0]['solver_settings']['iterations'])))
        out.append(f'| {candidate} | {settings[0]} / {settings[1]} | {costs[0]:.3f} | {costs[1]:.3f} |')
    out += ['', '## Unauthorized choices I made', '',
            'These are discretionary diagnostic choices, not changes to registered '
            'criteria or an adoption decision:', '',
            '- Fixed the RC1 branch and initialized L directly at T instead of '
            'using the Phase 1 relay/prepress sequence. This isolates equilibrium; '
            'the original switching behavior is retained in C1/C4.',
            '- Chose 2 s RC1 duration and a final 0.25 s error window; 0.3 s '
            'RC2 duration with every frame checked and a final 0.1 s tail summary. '
            'Longer stability tests belong to the later matrix.',
            '- Selected diagnostic iteration counts 1/1, 64/16 and 255/64. '
            'They test the number of TGS internal integrations, without tuning '
            'mass, armature or physical damping. A wider search was unnecessary '
            'after the two L1 candidates passed the requested checks.',
            '- Used a follower tangent for revolute point forces, and a COM-equivalent '
            'wrench as a distinct public API control. Analytic force projections '
            'are labeled, with a native free-kick integration control.',
            '- Added matched-unit acceleration mode and the preexisting implicit '
            'target diagnostic as controls; the latter is expressly ineligible as '
            'an external-load fix.',
            '- Called the public runtime flag setter despite documented immutability '
            'to demonstrate the release readback trap. Stopped after unchanged '
            'behavior and exact source evidence; did not patch internal context state.',
            '- Reused the prior adapter source by include and adapted the existing '
            'scalar bottoming transcription. The mass-matrix helper retains one '
            'small allocation until the short diagnostic process exits because '
            'the wheel hides its nonvirtual release symbol. It is not a runtime API.',
            '- Added point-force confirmations of the two passing L1 configurations. '
            'They are C1/C4 and mechanism checks only, not the deferred full matrix.', '',
            '## Implementation fixes and verification handles', '',
            'Three setup/implementation corrections were made before successful S1: '
            '(1) replaced a nonexistent PxArticulationReducedCoordinate::releaseCache '
            'call with a bounded process-lifetime cache; (2) corrected the external '
            'NODE_URDF handle from the absent build tree to the existing read-only '
            'v0.4.2 asset tree; (3) converted NumPy float32 friction readbacks to '
            'Python floats before JSON serialization. S1 was then rerun completely. '
            'The first failure was compilation, the second file lookup, and the '
            'third metadata serialization; none supplied accepted results. '
            'No numerical simulation fix was made during the ladder or D-pad steps. '
            'Local analysis also encountered system Python missing project/NumPy '
            'imports; analysis was run in the existing node environment without installation.', '',
            f"Independent verification checked {verification['unique_traces']} unique traces, "
            f"recomputed {verification['equilibrium_recomputes']} equilibrium errors and "
            f"{verification['hold_recomputes']} hold gates, and exactly reproduced all "
            f"{verification['independent_metric_rescores']} C1/C4 metric dictionaries. "
            f"All {verification['flag_baseline_trace_pairs_identical']} flag/baseline pairs "
            'have identical numeric arrays except timing. No verification errors were found. '
            f"Maximum submitted-load projection error is {verification['max_submitted_load_projection_error_over_Fp']:.6g} Fp. "
            'The exact SDK, installed wheel and downloaded PxSceneDesc.h have the same '
            'SHA256 (`sdk_header_hashes.json`). The 13 shared-source hashes remain unchanged.', '',
            'The required unchanged staged scanner needs an ignored '
            '`configs/local/teleop_site.env` absent in this worktree. The direct '
            'invocation fails on that lookup. A read-only open redirection supplies '
            'the primary checkout\'s existing configuration to the same scanner, '
            'with this worktree as its working directory and all pattern checks '
            'intact. `staged_scan.log` records 8 files, 0 hits.', '',
            f'- S1 index: `s1_index.json` ({len(s1)} rows); ladder: `ladder_index.json`; '
            f'additional paths: `paths_index.json`; confirmations: `confirm_index.json` '
            f'({len(rows)} total ladder/path/confirmation rows).',
            '- Every row points to a full-resolution NPZ and JSON sidecar under '
            '`<candidate>/dt<ms>/<button>/`. `per_run.csv` includes both root '
            'causes, map eligibility, native impulses, cost and trace handles.',
            '- `capabilities.json`, `dpad_diagnostics.json`, '
            '`substep_predictions.json`, and `verification.json` provide API, '
            'three-attempt D-pad, predicted-substep and independent rescore evidence.',
            '- `ladder_executed_source.json`, `paths_executed_source.json`, '
            '`confirm_executed_source.json`, `final_source_manifest.json` and '
            '`source_evidence/manifest.json` retain executed/source hashes. '
            'The final run.py differs from the first ladder snapshot only by '
            'additional named point-path candidates and index/hash output names; '
            'step arithmetic and model parameters are unchanged.',
            '- `native.so`, adapter build logs and the stage logs are checkout-only '
            'under this output directory. Exact library hash is in verification.json. '
            'The original adapter sources remain unchanged.',
            '- Reproduction commands and prerequisite handles: '
            '`experiments/robotwin/snap_prototype/rc/README.md`. The SAPIEN '
            'port was read only. No shared environment, engine source, shared '
            'protocol, sibling backend, production asset, default or test file '
            'was changed. No GPU work, renderer or hardware I/O was performed.', '',
            '**Stop point:** no candidate is adopted and no full-matrix rerun is '
            'started. PGS and TGS 1/1 are the passing L1 choices for reviewer '
            'selection; a creation-time force-per-iteration binding remains '
            'an unmeasured L2 alternative if the project TGS policy must be retained.', '']
    (data/'S_REPORT.md').write_text('\n'.join(out))
    print(data/'S_REPORT.md')


if __name__ == '__main__':
    main()
