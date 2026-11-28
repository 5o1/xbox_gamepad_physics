"""Build the English Phase 2 report and complete numerical tables from raw results."""
from dataclasses import asdict
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from experiments.common.snap_prototype.protocol import BUTTONS, button, branch_linear
from .ladder import CASES, candidates


def f(x):
    return 'N/A' if x is None else f'{x:.6g}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco'))
    args = ap.parse_args()
    out = args.output
    cs = candidates()
    rows = [r for c in cs for r in json.loads((out/(c.name+'.json')).read_text())]
    (out/'combined_results.json').write_text(json.dumps(rows, indent=2))
    timing = json.loads((out/'benchmark.json').read_text())
    checks = json.loads((out/'verification.json').read_text())
    chosen = [r for r in rows if r['candidate'] == 'callback_solved_predictor']
    config = dict(status='Frozen review candidate; NOT selected by reviewer or full-suite accepted',
                  source_sha256=checks['scripts'],
                  candidate=asdict(next(c for c in cs if c.name == 'callback_solved_predictor')),
                  outer_periods_s=[.001, .004], physics_period='same as outer period',
                  solreflimit=[1e-6, 5], solimplimit=[.9999, .9999, .001, .5, 2],
                  range='[0,T]', margin='1e-8 m / (lever_m or 1); D-pad = 1e-6 rad',
                  refsafe='disable', diagexact='disable',
                  solver_settings=[dict(button=r['button'], dt=r['outer_dt'], **r['settings']) for r in chosen if r['case'] == 'C1_ramp'],
                  stop_callback='mjcb_control; private scratch mjData; explicit applied stop force; 24 bracket expansions max; 32 bisections',
                  relay='two immutable models H/L selected before step using per-data userdata relay; no runtime model writes',
                  limitations=['scalar fixture only', 'global callback installed only within scoped runs; not a concurrent callback registration design', 'no C2/C3 or probe ramp rerun', 'not hardware calibration or contact-readiness certification'])
    config_path = out/'REVIEW_CONFIG.json'
    if config_path.exists():
        frozen = json.loads(config_path.read_text())
        # Provenance belongs to the original freeze, not the regeneration tree.
        if any(frozen.get(k) != v for k, v in config.items() if k != 'source_sha256'):
            raise ValueError('Regenerated settings differ from the frozen REVIEW_CONFIG')
    else:
        config_path.write_text(json.dumps(config, indent=2))
    # Flat per-case quantities include every criterion and all original units.
    flat = []
    for r in rows:
        m = r['metrics']
        item = {k:r[k] for k in ('candidate','layer','button','outer_dt','physics_dt','case','trace','step_us_median','outer_cost_us','warning_count','max_stop_force','upper_overtravel_pct_T','lower_overtravel_pct_T','min_q_T','max_q_T')}
        item.update(overtravel_pct_T=m['K5']['overtravel_pct_T'], rebounds=m['K5']['max_rebounds'],
                    K1_H_pct_Fp=m['K1'].get('windows', {}).get('H', {}).get('rms_pct_Fp'),
                    K1_L_pct_Fp=m['K1'].get('windows', {}).get('L', {}).get('rms_pct_Fp'),
                    K2_cross=m['K2'].get('N_cross'), K2_rest=m['K2'].get('Rest'),
                    K3_release_over_Fr=m['K3'].get('release_P_over_Fr'),
                    K6_residual_pct_FpT=m['K6']['max_energy_residual_pct_FpT'])
        for k in range(1,7):
            item[f'K{k}_pass'] = m[f'K{k}']['pass']
            item[f'K{k}_reason'] = m[f'K{k}']['reason']
        flat.append(item)
    with (out/'per_case.csv').open('w', newline='') as stream:
        w = csv.DictWriter(stream, fieldnames=flat[0]); w.writeheader(); w.writerows(flat)
    failures = [r for r in flat if any(r[f'K{k}_pass'] is False for k in range(1,7)) or r['warning_count']]
    with (out/'failures.csv').open('w', newline='') as stream:
        w = csv.DictWriter(stream, fieldnames=flat[0]); w.writeheader(); w.writerows(failures)
    report = ['# MuJoCo snap Phase 2: RC3 and L1/L3 ladder', '',
        '## Failures and decision boundary', '',
        f'- {len(failures)} of {len(rows)} diagnostic runs have criterion failures or instability. All failures are in [failures.csv](failures.csv), with unrounded numbers and raw trace handles.',
        '- No tested L1 configuration meets K5 for all four buttons at both outer periods. Best tested L1 by worst-case overtravel: click response with 0.125 ms physics, 1/4 ms held outer commands: **16.3502% T**, above 1%. This is a bounded search, not proof that arbitrarily small steps cannot work.',
        '- Hardening positive or negative-form solref does not fix the first absent-row crossing. Margin alone moves the stop inward; offsetting range to restore the stop also restores its activation boundary.',
        '- Euler, RK4, implicit and implicitfast under this hard response are unstable for all 32 cases each. Their finite post-reset samples cannot establish a physical trajectory; warning/reset counts and raw numbers are retained. They are diagnostic failures, not candidate solutions.',
        '- L3 free-step mjcb_passive predictor meets K5, but fails K6 on all 16 probes (2.938–22.4842% FpT residual). It ignores contact when choosing its force. It is rejected as a complete solution.',
        '- **L3 scratch-data constrained-step predictor passes every applicable component in the 32 selected runs**, maximum overtravel '+f(max(r['metrics']['K5']['overtravel_pct_T'] for r in chosen))+'% T, maximum rebounds 0, no engine warnings. It is expensive and scalar-fixture-specific. This is a review candidate, not backend GO.',
        '- No full C2/C3/probe-ramp suite was rerun. K4 is N/A for every selected case; C2 hold behavior remains untested in MuJoCo Phase 2. Reviewer selection is required before a separate full rerun. No L4 implemented.', '',
        '## Scope and unchanged physics', '',
        'Four independent one-DOF fixtures reuse the Phase 1 inertia, damping, cap geometry, relay thresholds, spring branches and native contact response. A/Guide/LB slide along -Z; D-pad hinges along -X (positive up), about the dpad_vertical axis. No new geometry was adopted. Probe radii 4 and 7 mm use the frozen tap profile; the D-pad uses protocol v2 exact arcs. Outer commands are zero-order held at 1 or 4 ms, including mocap center positions. Relay updates occur at every physics step. All physics steps are saved; no decimation or position/velocity clamps are applied.', '',
        'Loading/unloading each have positive stiffness F_z(q)=k_z(q-q_z*). The relay switches 0→1 at q≥0.45T and 1→0 at q≤0.30T, never by velocity sign. Two models are compiled once with the H/L branches, identical layout and differing only in stiffness/reference. A host dispatch selects the model before each step from mjData.userdata. This replaces the inherited prototype model writes without changing the scalar branch law. It is an isolation technique, not a general shared-model production relay for many independent buttons.', '',
        '| Button | T (m or rad) | Generalized mass (kg or kg m²) | Built damping (N s/m or N m s/rad) | Fp (N or N m) | kH | qH* | kL | qL* |',
        '| --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for name in BUTTONS:
        b = button(name); kH,sH = branch_linear(b,0); kL,sL = branch_linear(b,1)
        report.append('| '+' | '.join([name]+[f(x) for x in (b.T,b.inertia,b.damping,b.Fp,kH,sH,kL,sL)])+' |')
    report += ['', 'These are registered numerical placeholders and as-built simulation properties, not identified 1708 mechanics. Inertia comes from the built URDF mass/COM tensor plus parallel-axis projection; damping retains its Phase 1 simulation-compatibility applicability. Unsupported hardware stiffness, damping, restitution and contact material identification remain unknown (null), rather than inferred from these experiments. A uses T=1.22 mm, Fp=0.87 N, kH=1109.2896 N/m, qH*=-0.235286 mm, kL=305.6206 N/m, qL*=-0.630333 mm.', '',
        '## M1: registered v2 only', '',
        '`metrics.evaluate(..., protocol_version=2)` defaults to v2; version 1 retains the exact v1 output dictionary and C2b timing. Invalid versions are rejected. Only C2b K3 changes to [hold_start, hold_start+2 s). The shared pure-NumPy `dpad_probe_pose` returns sphere center and rotation, R(s)(load_point + radius*normal) about the joint pivot, supporting backend-provided axis/frame vectors and scalar/vector s. It does not change the commanded s profile.', '',
        'Executed [m1/verification.json](m1/verification.json): three full-resolution regenerated traces match both the evaluator at commit 48b2779 and stored Phase 1 accepted metrics **exactly** (continuous A C1, reduced Guide C4, continuous D-pad C2b). All eight accepted-h C2b reference traces pass v2; synthetic up during hold fails. Accepted h=1.25 µs; decimated saved references were not scored. Pure geometry tangency error <7e-19 m. Native MuJoCo cap-transform checks also verify the shared helper at negative gap, neutral, press threshold and T for both radii; see verification.json. Frozen protocol JSON files are unchanged.', '',
        '## M2: RC3 critical reproduction gate', '',
        'Hypothesis H1: the crossing step has no limit row because activation tests the step-start coordinate. Test: record q_start, q_end, instantiated limit rows and impulse; compare default versus click response under identical loads. Support requires q_start<T<q_end with zero rows/impulse. Refutation would be an active row with nonzero impulse in every first crossing. **Executed and supported in all 32 point-force runs** (4 buttons × 2 dt × 2 loads × 2 responses). The table gives C1/C4 first crossings; both responses have the same first crossing to roundoff.', '',
        '| Button | dt ms | C1 start→end (T) | C4 start→end (T) | Limit rows / impulse in both steps |',
        '| --- | --- | --- | --- | --- |']
    for name in BUTTONS:
        for dt in (.001,.004):
            rr = [r for r in rows if r['candidate']=='click' and r['button']==name and r['outer_dt']==dt]
            events = [next(r for r in rr if r['case']==case)['first_crossing'] for case in CASES[:2]]
            report.append(f'| {name} | {dt*1000:g} | '+ ' | '.join(f(e['q_start_T'])+'→'+f(e['q_end_T']) for e in events)+' | 0 / 0 |')
    report += ['', 'Hypothesis H2: this failure is independent of snap/relay force generation. Control: remove spring and damping, start at 0.9T with approach speed 0.2T/ms, run identical native limits. **Executed and supported in all 16 impact runs**. At 1 ms the first step ends at 1.1T (10% over); at 4 ms it ends at 1.7T (70% over); all have zero limit rows and impulse. Generalized velocity is in m/s for slides and rad/s for the hinge. Full later-step overtravel and impulse history: [impact_summary.json](impact_summary.json) and impact/<response>/*.json + XML.', '',
        'The asset-independent fixture [minimal_impact.py](../../../../experiments/mujoco/snap_prototype/rc/minimal_impact.py) uses one 1 kg slide, range [0,1], q=.9, v=200 units/s; no relay, spring, damping or contact. At 1 ms its hard-response first step is .9→1.1 with zero limit impulse, followed by a limit row. Outputs: minimal_impact_1ms.json and minimal_impact_4ms.json. It imports only MuJoCo and the standard library; use Euler for upstream versions without discrete. Only the specified fork was executed here.', '',
        '## L1: source and configuration search', '',
        'Primary source inspected read-only at fork commit '+checks.get('fork_commit','unknown')+': `src/engine/engine_core_constraint.c:1375–1404` uses `dist=side*(range-value)` and `dist<margin` for scalar limit activation; no velocity prediction. Lines 2117–2118 use position-minus-margin for impedance, and 3480–3487 use that same residual in the reference. Hence upper activation/reference are U−margin, lower activation/reference L+margin. Range [-margin,T+margin] restores both boundaries to [0,T]; it does not provide advance activation. This is confirmed by unchanged crossing/overtravel numbers below. This fork-specific conclusion comes from source plus runs; binary build identity is not independently attested. Shared-library and source hashes are in verification.json.', '',
        'Primary documentation: [limits](https://mujoco.readthedocs.io/en/latest/computation/#limit), [solver parameters](https://mujoco.readthedocs.io/en/stable/modeling.html#solver-parameters), [callbacks](https://mujoco.readthedocs.io/en/stable/APIreference/APIglobals.html#mjcb-control), [plugin capabilities](https://mujoco.readthedocs.io/en/stable/programming/extension.html#plugin-capabilities). The fork source, rather than upstream time-constant assumptions, governs the discrete response. Native negative solref is direct normalized stiffness/damping (s⁻², s⁻¹), not button spring N/m or N m/rad; constraint impedance scales K/B. No mass, armature or additional joint damping tuning was used.', '',
        'Exact candidate definitions (all constructed before stepping):', '',
        '| Candidate | Layer | Exact changes from click |', '| --- | --- | --- |']
    for c in cs:
        if c.name=='default': desc='Inherited joint response: solref .02/1, native solimp; see settings in default.json.'
        elif c.name=='click': desc='solref [1e-6 s,5]; solimp [.9999,.9999,.001,.5,2]; margin 10 nm / lever; refsafe disabled.'
        else: desc=json.dumps({k:v for k,v in asdict(c).items() if k not in ('name','layer','response') and v is not None and v is not False and not (k=='integrator' and v=='discrete')},separators=(',',':'))
        report.append(f'| {c.name} | {c.layer} | {desc} |')
    report += ['', '`margin_T` is multiplied by each button T in native joint units; `offset_range=true` sets [-margin,T+margin]. Other candidates retain click’s tiny margin. Impedance width .001 is in the constraint coordinate units (m/rad); remaining solimp entries are dimensionless. Physics dt values are seconds; substeps preserve 1/4 ms outer commands. Alternative integrators retain this same hard response, so their failure does not claim those integrators fail under every softer configuration.', '',
        '## Ladder: every button, period and selected case', '',
        'Every value below is unhidden physics-resolution K5 **overtravel %T / rebounds**. The four entries are C1 ramp, C4 tap, r4 probe tap, r7 probe tap. K5 includes both upper penetration and negative release travel: per_case.csv also separates upper/lower maxima. A low upper-only value does not certify K5. Cost is pinned mean µs per outer period for point/probe, followed by ratio to click at the same button/period/path. Unstable-integrator costs are unpinned raw µs/step and are labeled invalid. Raw evidence is runs/<candidate>/dt<seconds>/<button>/<case>.npz (+ JSON, both branch XMLs, timings).', '',
        '| Layer / candidate | Button | Outer ms / physics ms | C1 | C4 | Probe r4 | Probe r7 | Cost point/probe µs; ratios |',
        '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for c in cs:
        for name in BUTTONS:
            for dt in (.001,.004):
                rr = [next(r for r in rows if r['candidate']==c.name and r['button']==name and r['outer_dt']==dt and r['case']==case) for case in CASES]
                vals = [f(r['metrics']['K5']['overtravel_pct_T'])+'/'+str(r['metrics']['K5']['max_rebounds']) for r in rr]
                tt = [r for r in timing if r['candidate']==c.name and r['button']==name and r['outer_dt']==dt]
                if tt:
                    cost=[]
                    for case in ('C4_tap','C5t@r7'):
                        t=next(r for r in tt if r['case']==case)
                        base=next(r for r in timing if r['candidate']=='click' and r['button']==name and r['outer_dt']==dt and r['case']==case)
                        cost.append((t['outer_us'],t['outer_us']/base['outer_us']))
                    costs=f(cost[0][0])+'/'+f(cost[1][0])+'; '+f(cost[0][1])+'×/'+f(cost[1][1])+'×'
                else:
                    costs='invalid; raw '+f(rr[1]['step_us_median'])+'/'+f(rr[3]['step_us_median'])
                report.append('| '+' | '.join([c.layer+' / '+c.name,name,f(dt*1000)+' / '+f(rr[0]['physics_dt']*1000)]+vals+[costs])+' |')
    report += ['', '## Side effects: all applicable K1–K4/K6 components', '',
        'C1 K1 H/L are RMS %Fp; K2 shows N_cross/Rest for C1 and C4; K3 is C1 release load/Fr. K4 is N/A for all selected cases (only C3 qualifies). K1/K2/K3 are N/A on tap probes. K6 entries are max energy residual %FpT for C1/C4/r4/r7; threshold 2%. Applicable failed components are listed per group. Outer-clock reevaluation is separately retained in each row’s outer_metrics: at refined physics steps, K2 step counts in this table refer to physics steps and are diagnostic, not a silently relaxed registered threshold.', '',
        '| Candidate | Button | Outer ms | K1 H/L | K2 C1; C4 | K3 release/Fr | K6 C1/C4/r4/r7 | Failed components |',
        '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for c in cs:
        for name in BUTTONS:
            for dt in (.001,.004):
                rr=[next(r for r in rows if r['candidate']==c.name and r['button']==name and r['outer_dt']==dt and r['case']==case) for case in CASES]
                m=rr[0]['metrics']; w=m['K1']['windows']
                k1='/'.join(f(w[k]['rms_pct_Fp']) for k in ('H','L'))
                k2='; '.join(f(r['metrics']['K2'].get('N_cross'))+'/'+f(r['metrics']['K2'].get('Rest')) for r in rr[:2])
                energy='/'.join(f(r['metrics']['K6']['max_energy_residual_pct_FpT']) for r in rr)
                failed=','.join(case+':'+k for case,r in zip(('C1','C4','r4','r7'),rr) for k in ('K1','K2','K3','K6') if r['metrics'][k]['pass'] is False) or 'none'
                if any(r['warning_count'] for r in rr): failed += '; unstable/reset'
                report.append('| '+' | '.join([c.name,name,f(dt*1000),k1,k2,f(m['K3'].get('release_P_over_Fr')),energy,failed])+' |')
    report += ['', '## Margin reference readback under sustained tap load', '',
        'Median q/T over t∈[.25,.30) s in C4 at P=2Fp. These executed plateau measurements distinguish activation distance from a restored physical stop. Small departures reflect compliant response and discrete settling; raw samples remain in the referenced runs.', '',
        '| Button | dt ms | click | margin .3T | margin .3T + offset range |',
        '| --- | --- | --- | --- | --- |']
    for name in BUTTONS:
        for dt in (.001, .004):
            values = []
            for candidate in ('click', 'margin_0.3', 'margin_offset_0.3'):
                row = next(r for r in rows if r['candidate']==candidate and r['button']==name and r['outer_dt']==dt and r['case']=='C4_tap')
                with np.load(out/row['trace']) as data:
                    mask = (data['t']>=.25) & (data['t']<.30)
                    values.append(float(np.median(data['q'][mask])/button(name).T))
            report.append('| '+' | '.join([name,f(dt*1000)]+[f(x) for x in values])+' |')
    report += ['', '## L3: force definition, evidence and limits', '',
        'The simple `mjcb_passive` diagnostic computes D=M+h c+h² k, v_free=(M v+h(P−k(q−q*)))/D, v_target=clip(v_free,−q/h,(T−q)/h), and adds F_stop=D(v_target−v_free)/h to qfrc_passive. It is an **explicit**, state/load-dependent correction; it does not contribute implicit stiffness/damping to the metric. Because it uses the load, it also exceeds the usual passive-callback convention; it is only a diagnostic. Its contact-blind force can push the cap off the lower stop while contact is already supporting it. Confirmed observations are K5 pass and probe K6 failure. The proposed causal explanation is tested by the contact-aware control callback below, which changes force prediction while preserving fixture/contact/settings.', '',
        'The better `mjcb_control` predictor copies the current state into one private scratch mjData (same model), marks recursion in scratch.userdata, and calls native mj_forward to predict q_end(F)=q+h v+h² qacc(F), including native contact/limit forces. If the zero-correction prediction is outside [0,T], it brackets and bisects the **force**, up to 24 expansions and exactly 32 bisections, to put the predicted endpoint on the nearest stop. It adds the resulting generalized force to qfrc_applied; there is no q/v projection, hidden mass/damping, model write, or inserted engine constraint. The stop force is explicit and held during the real step, with native smooth/constraint solves still implicit. P_meas excludes this separately logged stop force, as it excludes native limit forces; probe P_meas remains the actual contact load projected through mj_applyFT. No stop-force work is added to the frozen K6 budget. Its values and work are saved, so numerical energy effects cannot be hidden by bookkeeping.', '',
        'Maximum added force by button (N for slides, N m for D-pad), across point/probe cases:', '',
        '| Button | max |', '| --- | --- |']
    for name in BUTTONS:
        report.append('| '+name+' | '+f(max(r['max_stop_force'] for r in chosen if r['button']==name))+' |')
    report += ['', 'The callback acts only on mjData; model branch selection is outside the step and selects precompiled immutable models. Warm starts are copied for each prediction, and scratch-only dynamics never advance real time/state. This is a scalar constrained-map root solve through public APIs, not an official custom limit-row API or a production contact solver. It relies on this fixture’s monotone force→endpoint response and deterministic native forward solve. Global callback installation is scoped/restored but not a multithreaded registration design. A many-DOF extension is unverified and could require a coupled solve. Using the Phase 1 single-model relay directly would still mutate jnt_stiffness/qpos_spring each step; using a passive plugin for its full nonlinear force would instead lose the native implicit branch treatment.', '',
        'Source/API search: plugin capabilities cover actuator, sensor, passive and SDF; no documented custom joint-limit-row insertion callback was found in the inspected header/API. mj_makeConstraint regenerates rows from the same model/start-state test. Writing jnt_margin/range per step in a callback would mutate mjModel and is outside this L3 set. Editing internal efc rows/arena bookkeeping is not presented as a supported extension point. No L2 binding work is needed for these Python-exposed callbacks.', '',
        '## Frozen review candidate and L4 note', '',
        '[REVIEW_CONFIG.json](REVIEW_CONFIG.json) freezes the best tested complete candidate before any full-suite rerun: discrete integrator at 1 or 4 ms physics=outer, click response [1e-6,5], solimp [.9999,.9999,.001,.5,2], native margin 1e-8 m (D-pad 1e-6 rad), range [0,T], refsafe/diagexact disabled, inherited Newton/100/tolerance readbacks, zero armature and unchanged built damping; contact-aware control callback with 24/32 bracket/bisection bounds. Per-button readbacks and script hashes are retained. Reviewer approval/selection is still pending; no production defaults changed.', '',
        'The conditional requirement for L4 is not triggered on this selected-case evidence because an L3 option meets <=1% T without masking and passes the other applicable components. A cheaper native alternative remains an opt-in predictive limit row: include the row if q+h v crosses range−margin, retain the geometric residual/reference and solve it in the current native constrained metric. **That velocity-only sketch is insufficient for the first acceleration-driven snap step:** A C1 1 ms starts at .450398T with v=.000522857 m/s; q+h v≈.450826T remains below T while the measured implicit endpoint is 1.07550T. A robust design would also consider the current smooth predicted velocity/endpoint or a conservative bound, with unilateral force and release behavior verified. This is a design note only, not implemented or validated. If the expensive L3 candidate is rejected, use the impact fixture as the upstream issue repro before requesting core work.', '',
        'Upstream issue draft: “Scalar joint limits omit the first crossing step.” Attach minimal_impact.py, both outputs, version/library/source hashes; expected: opt-in predictive handling bounds one-step overtravel; observed: q=.9→1.1 at h=.001 with zero rows/impulse even with hard response. Explain that softness tuning cannot affect an absent row. The existing source behavior is intentional discrete collision detection rather than an assertion of upstream API noncompliance. No issue was posted.', '',
        '## Cost and verification handles', '',
        'Pinned core 2, existing environment only, NumPy/MuJoCo versions in manifest/verification. Each stable candidate/button/dt/path has 1,000 warmup steps plus 12,000 measured physics steps. Timed loop includes relay selection, load/pose writes and mj_step, excluding tracing and compression. benchmark.json and benchmark/**/*.npy retain mean, median, p90 and all samples. Outer cost multiplies mean step time by substep count; ratios compare click on the same path/button/outer period. Input profiles repeat at their original outer rate; the fixed sample count covers a different number of cycles for different substep ratios, so ratios are estimates rather than microarchitectural guarantees. No CPU or environment change is made outside process affinity. The initially requested historical CPU 24 was unavailable (allowed CPUs 0–15), so core 2 was used.', '',
        f'Offline re-evaluation checked all {len(rows)} saved traces, full lengths, held profiles, exact scores, zero armature and unchanged damping. Native arc checks count '+str(len(checks['native_arc_checks']))+'; maximum generalized contact-projection disagreement '+f(checks['max_contact_projection_error_over_Fp'])+' Fp. Hashes for every trace, current scripts, frozen protocols, library and source files are in verification.json. Raw physics-resolution traces include q_start/v_start, q_end/v_end, z, limit row count/impulse, added stop force, qacc and command/measured loads. .timing.npy retains exploratory unpinned trace-loop timings; use the separate pinned benchmark for comparisons.', '',
        '## Unauthorized choices I made', '',
        'These are disclosed numerical/implementation choices within the authorized search, not additional production approvals:', '',
        '- Sampled positive response ratios 1/5/50, direct normalized stiffness 1e6/1e8/1e10/1e12 with critical normalized damping, impedance .99/.9999, margins .01/.1/.3T, and physics steps .5/.25/.125 ms; no exhaustive global optimum claim.',
        '- Used both frozen probe radii, not a single radius, and retained all physics samples plus outer-clock scores. Neither criterion thresholds nor load schedules were changed.',
        '- Used two immutable branch models with per-data relay state, private scratch forward solves, 24 bracket expansions and 32 bisections; alternatives are a native per-data relay or a coupled predictive constraint. Those production designs remain unimplemented.',
        '- Impact approach speed 0.2T/ms, initial .9T, 20 steps; standalone generic issue fixture uses 1 kg and range [0,1] to remove asset dependencies. These are diagnostic initial conditions, not identified hardware values.',
        '- Kept Phase 1 primitive cap/contact parameters and exact generalized force application. No new physical parameter was adopted. All contact/limit tuning remains numerical and limited to these fixtures.',
        '- Did not benchmark unstable integrators as viable throughput candidates; retained their raw exploratory loop costs and reset evidence.',
        '- Git metadata required the permitted escalation despite listed write roots. Staged scanner used a read-only open redirect to the original ignored local config because the worktree lacks it; no config copy or secrets were committed.', '',
        'Implementation bug log: M1=0, M2=0, M3=1 verification-only assumption fixed. The first offline load audit assumed force buffers remain equal to commands even after a MuJoCo instability reset. Raw data showed up to 2Fp readback loss only in warning-marked alternative-integrator diagnostics. The audit now records that loss and restricts load-equality assertions to warning-free runs, while preserving all failed scores. No physics or threshold was adjusted to pass. The generated MuJoCo warning log was moved from checkout root into this output directory.', '',
        'Commands (from $REPO; $PY is the specified existing Python, $REFERENCE the read-only Phase 1 directory, $FORK the read-only fork source):', '', '```bash',
        '$PY -B -m experiments.common.snap_prototype.verify_v2 --reference "$REFERENCE"',
        '$PY -B -m experiments.mujoco.snap_prototype.rc.ladder',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 2 "$PY" -B -m experiments.mujoco.snap_prototype.rc.benchmark',
        '$PY -B -m experiments.mujoco.snap_prototype.rc.verify --fork-source "$FORK"',
        '$PY -B -m experiments.mujoco.snap_prototype.rc.report',
        '$PY -B -m experiments.mujoco.snap_prototype.rc.minimal_impact --hard',
        '$PY -B -m experiments.mujoco.snap_prototype.rc.minimal_impact --hard --dt .004',
        '```', '',
        'Delivery: local M1 commit 0d8a249; M2/M3 scripts committed separately with the requested message/trailer. Build evidence/report intentionally remain ignored. No pushes, hardware operations, sibling edits, environment installs, full reruns or core modifications.']
    text = '\n'.join(report)+'\n'
    (out/'M_REPORT.md').write_text(text)
    (out/'M1_M3_REPORT.md').write_text(text)
    print('Report:', out/'M_REPORT.md', 'rows:',len(rows))


if __name__ == '__main__':
    main()
