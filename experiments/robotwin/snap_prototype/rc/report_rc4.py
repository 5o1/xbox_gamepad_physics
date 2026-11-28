"""English RC4 report and tables; frozen scores are read without modification."""
import argparse
import csv
import json
from pathlib import Path


VARIANTS = ('baseline','offset1_rest0','offset100_rest0','offset1_rest05',
            'offset10_rest05','offset100_rest05','position_boost','pcm_off',
            'enhanced_determinism')
BUTTONS = ('A','Guide','LB','Dpad_up')


def read(path):
    return json.loads(path.read_text())


def number(value):
    return 'n/a' if value is None else f'{value:.7g}'


def csv_write(path, rows):
    with path.open('w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def max_rms(rows, branch):
    values = [r['metrics']['K1']['windows'][branch]['rms_pct_Fp'] for r in rows
              if 'windows' in r['metrics']['K1']]
    return max((x for x in values if x is not None),default=None)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data',type=Path,required=True,help='rc4 directory')
    a = p.parse_args()
    root = a.data
    dpad_T = read(Path('experiments/common/snap_prototype/protocol.json'))['buttons']['Dpad_up']['T']
    rows = [r for variant in VARIANTS for r in read(root/'data'/f'{variant}_index.json')]
    controls = read(root/'data'/'controls_index.json')
    probes = [r for r in rows if r['mode']=='probe']
    work = read(root/'work_audit'/'work_audit.json')
    verification = read(root/'verification.json')
    table, failures = [],[]
    for r in rows+controls:
        score = r['metrics']
        windows = score['K1'].get('windows',{})
        row = dict(mode=r['mode'],variant=r['variant'],dt_ms=r['dt']*1000,
                   button=r['button'],case=r['case_id'],iterations=str(r['actual_iterations']),
                   K1_H_percent_Fp=windows.get('H',{}).get('rms_pct_Fp'),
                   K1_L_percent_Fp=windows.get('L',{}).get('rms_pct_Fp'),
                   K6_percent_FpT=score['K6']['max_energy_residual_pct_FpT'],
                   K5_overtravel_percent_T=score['K5']['overtravel_pct_T'],
                   registered_probe_pass=score['pass'] if r['mode']=='probe' else None,
                   native_min_separation_m=r['native_separation_min_m'],
                   geometric_min_gap_end_m=r['geometric_gap_min_m'],
                   maximum_momentum_residual_over_Fp_dt=r['max_momentum_residual_over_Fp_dt'],
                   maximum_limit_impulse_over_Fp_dt=r['max_limit_impulse_over_Fp_dt'],
                   native_minimum_q_frame=json.dumps(r['minimum_q_frame'],separators=(',',':')),
                   bottom=json.dumps(r['bottom'],separators=(',',':')),
                   raw_trace='data/'+r['raw_trace'])
        table.append(row)
        if r['mode']=='probe':
            for i in range(1,7):
                key=f'K{i}'
                if score[key]['pass'] is False:
                    failures.append(dict(variant=r['variant'],dt_ms=1000*r['dt'],button=r['button'],
                                         case=r['case_id'],criterion=key,
                                         quantities=json.dumps(score[key],separators=(',',':')),
                                         raw_trace='data/'+r['raw_trace']))
    csv_write(root/'per_run.csv',table)
    csv_write(root/'probe_failures.csv',failures)
    boost = [r for r in probes if r['variant']=='position_boost']
    out = ['# SAPIEN Phase 2: RC4 probe-contact diagnosis (ruling S-2)', '',
           '## Failures and conclusion first', '',
           '- The project-policy baseline remains **12/32** on the frozen v2 probe '
           'matrix: two K1 failures, two K5 failures and 18 K6 failures. No '
           'criterion or pass/fail rule was changed.',
           '- **RC4 is not explained solely by frame-average contact work accounting.** '
           'A passive, linear, no-switch/no-stop control retains a positive energy '
           'defect even when audited against the actual kinematic actuator motion. '
           'This supports a numerical nonpassivity/convergence problem in the '
           'coupled contact/drive solver. Frame sampling can contribute; native '
           'per-substep contact work is not available here, so the exact split '
           'between work quadrature, contact bias and internal drive updates is '
           'not claimed to be identified.',
           '- The D-pad **1.48244% T K5 failure is at the released stop**, not '
           'the commanded bottom. C5t@r4 at 4 ms reaches q/T=-0.0148244 at '
           't=0.396 s while its greatest pressed q/T is 0.999856. Native lower '
           'limit impulse and end-pose contact gap independently distinguish '
           'the joint violation from contact penetration.',
           '- Offset/rest-offset sweeps, PCM off and enhanced determinism all '
           'remain **12/32**. They do not fix RC4 over the tested range.',
           f"- **An existing-configuration RC4 candidate passes 32/32:** increase "
           f"only button position iterations to 32/1 at 1 ms and 128/16 at 4 ms. "
           f"Worst K1 RMS is {max(max_rms(boost,'H'),max_rms(boost,'L')):.6g}% Fp, "
           f"K6 is {max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in boost):.6g}% FpT, "
           f"and K5 is {max(r['metrics']['K5']['overtravel_pct_T'] for r in boost):.6g}% T. "
           'This is a probe-matrix result, not a whole-backend GO or an adopted '
           'production solver policy. RC1 still needs its separately briefed L2 '
           'solution; pad-wide effects of this new position boost are untested.',
           '- D-pad **point-force replays** have an unresolved scalar impulse-budget '
           'mismatch, up to 0.295766 Fp·dt. Their requested results are retained '
           'but excluded from energy-causality conclusions. Contact runs and '
           'all prismatic replays close their impulse budgets.', '',
           'S4 is canceled by S-2 and was not resumed. The new L2 environment was '
           'not accessed, inspected, installed into, or executed.', '',
           '## Setup, hypotheses and refutation tests', '',
           'Existing SAPIEN 3.0.3+concon.physx5.6.1.a3 only; PhysX 5.6.1 CPU, '
           'cpu_workers=0, no renderer, gravity off, as-built inertia/damping, '
           'force drive, zero armature and friction, default cfmScale=0.025. '
           'The ordinary-file mirror is `$NODE_ROOT/xgp-snap-20261120-snap2`. '
           'All frozen profiles call unchanged `metrics.evaluate(..., '
           'protocol_version=2)` and use the shared D-pad arc helper. Native '
           'probe iteration settings stay at 10/1 or 64/16. No damping, mass '
           'or armature masking was used.', '',
           'Core 24 measured 48% idle over two seconds; the least busy observed '
           'core was 121 at 52.24% idle. Runs used one process at a time, '
           'affinity [121], nice 19. All resources and the existing environment '
           'were read-only. These are deterministic numerical controls, not a '
           'dedicated-node performance benchmark.', '',
           '| Hypothesis | Discriminating control | What could refute it | Observed interpretation |',
           '|---|---|---|---|',
           '| H4a: mean impulse/dt × frame delta-q misstates work | Branch-H-only slow ramp, no relay or limit contact; dt/N grid; replay identical measured loads; independent actual-probe work audit | Vanishing residual in all linear controls would reject a general bias there; no defect under actual actuator-work audit would support a pure button-work artifact | Residuals converge with dt/N, but an actuator-input defect remains. Reject a sole-work-accounting explanation; exact substep attribution remains open |',
           '| H4b: contact/rest offset or penetration recovery dominates | 1/10/100 um per-shape contact offset crossed with 0/0.5 um rest offset; material unchanged | Unchanged failures across 100x contact distance refute offset size as the dominant fix | All six settings pass 12/32 despite different penetration and speculative-contact counts |',
           '| H4c: position-substep/contact-drive convergence or ordering | Only button position iterations 10->32 and 64->128; separately PCM off or enhanced determinism on | Persistent failures under each candidate would refute those settings as fixes | Position boost passes 32/32; PCM/order switches do not fix it. N also changes the native TGS substep/bias policy, so convergence and bias effects are not separately identified |', '',
           '`rc4_plan.json` records the initial hypotheses and controls before '
           'execution. There are 288 frozen probe traces, 32 frozen-load replays '
           'and 48 linear controls with 48 matched replays: **416 formal traces**. '
           'The three additional read-only actuator-work audits were added after '
           'the first linear controls to distinguish work-input error from solver '
           'nonpassivity. Their physics inputs repeat existing A/r4 controls.', '',
           '## H4b/H4c: all requested frozen probes', '',
           'Each setting covers A/Guide/LB/D-pad, 1/4 ms, C5r/C5t and 4/7 mm. '
           'Contact and rest offsets below apply to **each shape**; the pair '
           'contact distance and pair rest distance are their sums. Restitution '
           'and friction remain zero. Rest 0.5 um was chosen below the smallest '
           '1 um contact offset; it creates a 1 um pair rest gap. The frozen '
           'commanded probe trajectory is unchanged.', '',
           '| Setting | Per-shape contact/rest um | Passed /32 | K1/K5/K6 failures | Max K1 RMS %Fp | Max K6 %FpT | Max K5 %T | Native min separation um | End-pose min gap um | Positive-force/positive-native-separation frames |',
           '|---|---|---:|---|---:|---:|---:|---:|---:|---:|']
    for variant in VARIANTS:
        rr=[r for r in probes if r['variant']==variant]
        first=rr[0]['contact']
        counts='/'.join(str(sum(r['metrics'][k]['pass'] is False for r in rr)) for k in ('K1','K5','K6'))
        out.append(f"| {variant} | {first['contact_offset_m']*1e6:g}/{first['rest_offset_m']*1e6:g} | "
                   f"{sum(r['metrics']['pass'] for r in rr)}/32 | {counts} | "
                   f"{max(max_rms(rr,'H'),max_rms(rr,'L')):.7g} | "
                   f"{max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in rr):.7g} | "
                   f"{max(r['metrics']['K5']['overtravel_pct_T'] for r in rr):.7g} | "
                   f"{min(r['native_separation_min_m'] for r in rr)*1e6:.7g} | "
                   f"{min(r['geometric_gap_min_m'] for r in rr)*1e6:.7g} | "
                   f"{sum(r['positive_force_with_positive_native_separation_count'] for r in rr)} |")
    out += ['', 'Positive native separation can legitimately occur during speculative '
            'contact; it is not by itself energy creation. Native contact separation '
            'is generated by collision detection, while the analytic sphere-box '
            'gap uses the end-of-frame poses. Their sampling times differ. Zero '
            'separation-array sentinels on frames with no contacts are masked by '
            'contact_count and are never treated as measured contact values. '
            '[PhysX 5.6.1 collision documentation](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/AdvancedCollisionDetection.html) '
            'explains the contact/rest distances. '
            '[Contact-point API](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/_api_build/structPxContactPairPoint.html) '
            'defines negative separation as penetration and reports impulse, '
            'which can be divided by the simulation timestep for average force.', '',
            '### Per-button / timestep comparison', '',
            'H/L values are the worst branch RMS over the two frozen ramp radii; '
            'tap K1 remains N/A. K6/K5 are maxima over all four probe cases. '
            'Every individual case and all failure quantities are in `per_run.csv` '
            'and `probe_failures.csv`.', '',
            '| Setting | dt ms | Button | Pass /4 | H/L RMS %Fp | K6 max %FpT | K5 max %T |',
            '|---|---:|---|---:|---:|---:|---:|']
    for variant in VARIANTS:
        for dt in (.001,.004):
            for button in BUTTONS:
                rr=[r for r in probes if r['variant']==variant and r['dt']==dt and r['button']==button]
                out.append(f"| {variant} | {1000*dt:g} | {button} | {sum(r['metrics']['pass'] for r in rr)}/4 | "
                           f"{number(max_rms(rr,'H'))}/{number(max_rms(rr,'L'))} | "
                           f"{max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in rr):.7g} | "
                           f"{max(r['metrics']['K5']['overtravel_pct_T'] for r in rr):.7g} |")
    out += ['', '## H4a: pure linear spring and matched load replay', '',
            'The control retains k_H, q_H_star, mass and damping. It starts at '
            'q=q_H_star, v=0 with limits widened to [-10T,10T]; the relay is off '
            'and z=0 throughout. A 6.5 s triangular probe profile reaches '
            'q_H_star+0.3T after 3 s, returns after 6 s and then rests. This '
            'avoids both snap transitions and physical stop contacts. Every '
            'control has exactly zero native limit impulse. Only the frozen '
            'K6 calculation is interpreted for these diagnostic controls: their '
            'missing L branch and deliberately nonphysical negative coordinate '
            'make the other registered-case scores inapplicable.', '',
            'The replay removes the probe, preserves q0/v0/branch/limits and '
            'applies the exact measured generalized force sequence through set_qf. '
            'The input sequence matches bit for bit. The resulting trajectory '
            'need not match contact: qf uses the known RC1 frame-start schedule. '
            'Thus replay residuals are observations, not a trajectory-equivalence '
            'test or an accepted external-load solution.', '',
            '| dt ms | Position/velocity | Button | Radius mm | Probe K6 %FpT | Replay K6 %FpT | Replay start-kick audit max %FpT (prismatic only) |',
            '|---:|---|---|---:|---:|---:|---:|']
    contact_controls=[r for r in controls if r['mode']=='linear_control']
    for r in contact_controls:
        replay=next(x for x in controls if x['mode']=='control_replay' and x['button']==r['button']
                    and x['dt']==r['dt'] and x['case_id']==r['case_id'] and x['actual_iterations']==r['actual_iterations'])
        kick=number(replay.get('kick_accounting_max_residual_percent_FpT')) if r['button']!='Dpad_up' else 'not interpreted'
        out.append(f"| {r['dt']*1000:g} | {'/'.join(map(str,r['actual_iterations']))} | {r['button']} | "
                   f"{r['radius_m']*1000:g} | {r['metrics']['K6']['max_energy_residual_pct_FpT']:.7g} | "
                   f"{replay['metrics']['K6']['max_energy_residual_pct_FpT']:.7g} | {kick} |")
    out += ['', 'At the project settings the largest slow-control residuals over '
            'all buttons/radii are 0.753533% FpT (1 ms,10/1) and 0.365528% '
            '(4 ms,64/16). Position boosts reduce these to 0.138708% and '
            '0.136991%; 0.25 ms/10/1 gives 0.102464%. The matched 4 ms/10/1 '
            'diagnostic reaches 2.903111%. This establishes timestep/iteration '
            'dependence even without switching or limit contact.', '',
            'The prismatic start-kick audit uses input energy '
            '`P*dt*v_before + (P*dt)^2/(2*M)`, rather than `P*delta_q`, '
            'and retains the same damping accounting. Its near-zero maximum '
            'positive residual shows why a point replay cannot alone diagnose '
            'contact work accounting. It is report-only and does not replace '
            'the frozen metric. D-pad replays fail the scalar impulse budget '
            'and their kick-audit values are explicitly not interpreted.', '',
            '### Independent native probe-motion work audit', '',
            'For three A/r4 linear controls, the native probe motion is purely '
            'axial translation. Position matches the commanded float32 target '
            'exactly, and its velocity matches delta-position/dt within '
            '1.46e-11 m/s. With constant kinematic velocity within a frame, '
            'the actuator input is `W_act = sum(J_contact * v_probe)` '
            '(equivalently `sum(P_average * delta_x_probe)`). This is an '
            'independent input-energy audit, not a substitute for work transferred '
            'to the button.', '',
            'Use `E = M*v^2/2 + k_H*(q-q_H_star)^2/2`. The nonnegative '
            'viscous-loss lower bound is `D*sum(delta_q^2/dt)` by Cauchy-Schwarz. '
            'Starting with no contact and zero spring energy, a passive contact '
            'and spring model cannot have `E + loss_lower_bound - W_act > 0`. '
            'A positive value here therefore cannot be explained solely by '
            'using button frame displacement in the original work estimate. '
            'It is evidence of numerical nonpassivity in the coupled solver '
            'under that passive-model interpretation; it does not isolate the '
            'particular contact or drive constraint term.', '',
            '| dt ms | Iterations | Frozen K6 %FpT | Actual probe-input audit %FpT | Minimum-viscous-loss audit %FpT | Native position error m | Max limit impulse |',
            '|---:|---|---:|---:|---:|---:|---:|']
    for r in work:
        out.append(f"| {r['dt']*1000:g} | {'/'.join(map(str,r['iterations']))} | {r['frozen_K6_percent_FpT']:.9g} | "
                   f"{r['actual_probe_work_residual_max_percent_FpT']:.9g} | "
                   f"{r['actual_probe_work_minimum_dissipation_residual_max_percent_FpT']:.9g} | "
                   f"{r['commanded_vs_native_probe_position_max_m']:.3g} | {r['limit_impulse_max']:.3g} |")
    out += ['', '### Metric proposal for the owner — not applied', '',
            'Do not relabel all RC4 failures as measurement artifacts or relax '
            'the 2% threshold from this evidence. A future audit could accumulate '
            'native substep contact impulse work at the button contact-point '
            'velocity, with matching substep damping work and explicitly '
            'recorded split-impulse/bias terms. Keep the kinematic actuator '
            'supply audit alongside it and retain independent geometric and '
            'joint-limit gates. The present adapter has final state/impulses '
            'only, so that native substep work has not been measured. Such a '
            'metric revision requires owner approval and reference/convergence '
            'validation before replacing any frozen score.', '',
            '## D-pad K5: released joint limit, distinct from bottom contact gap', '',
            'The raw K5 expression checks both `max(q)-T` and `-min(q)`. '
            'All four baseline 4 ms probe cases have max(q)<T; the tap failures '
            'come from q<0 during withdrawal. At the worst r4 frame, '
            'q=-0.0025873375 rad (25.8734 um at a 10 mm lever), native lower '
            'limit impulse is +1.31884535e-5 N*m*s, upper impulse is zero, '
            'and end-of-frame geometric contact gap is +0.313580 um. '
            'The collision callback separation is -0.107102 um, from its '
            'earlier contact-generation state. The remaining native contact '
            'load is 0.000945180 N*m. The joint is past its released limit '
            'even though the end geometry is separated. This is a real '
            'frame-end joint-coordinate violation, not confusion with sphere '
            'penetration or a commanded press beyond T.', '',
            '| Setting | dt ms | Case | K5 %T | Min q/T | Released-limit impulse N*m*s | Callback separation at min q um | End gap at min q um | Bottom max q/T | Bottom min callback separation um | Bottom max absolute limit impulse N*m*s |',
            '|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for variant in ('baseline','position_boost'):
        for dt in (.001,.004):
            rr=[r for r in probes if r['variant']==variant and r['button']=='Dpad_up' and r['dt']==dt]
            for r in rr:
                t=r['minimum_q_frame'];b=r['bottom']
                out.append(f"| {variant} | {dt*1000:g} | {r['case_id']} | {r['metrics']['K5']['overtravel_pct_T']:.7g} | "
                           f"{t['q']/dpad_T:.8g} | {t['native'][10]:.8g} | "
                           f"{number(t['contact_sep_min_m']*1e6 if t['contact_count'] else None)} | {t['geometric_gap_end_m']*1e6:.7g} | "
                           f"{number(b['max_q_over_T'])} | {number(None if b['min_native_separation_m'] is None else b['min_native_separation_m']*1e6)} | "
                           f"{number(b['max_abs_limit_impulse'])} |")
    out += ['', 'At the nominal r4 tap bottom, max q/T=0.999856 and callback '
            'penetration is about 0.3064 um; the largest bottom limit impulse '
            'magnitude is 1.04936e-6 N*m*s. This small contact penetration '
            'is separate from the 1.48% released-limit excursion. The position '
            'boost reduces the worst registered K5 value to 0.139670% T.', '',
            '## Native impulse budget, limitations and verification', '',
            'The diagnostic checks `M*(v_after-v_before) - J_drive - '
            'J_limit - J_contact_or_qf`. No gravity, other loads, link damping '
            'or friction are active. For the fixed-axis, one-DOF model the '
            'generalized inertia is constant. Native readbacks use the original '
            'exact-5.6.1 adapter; no engine library was rebuilt or modified.', '',
            f"Maximum contact-mode budget error is {verification['contact_modes_max_momentum_residual_over_Fp_dt']:.8g} Fp*dt; "
            f"all prismatic modes are <= {verification['prismatic_modes_max_momentum_residual_over_Fp_dt']:.8g} Fp*dt. "
            'This excludes a large contact-impulse reporting scale error in '
            'these tests. The D-pad point-replay discrepancy is a distinct '
            'unresolved limitation: no cause is asserted, and those replays '
            'are not used to certify energy conservation.', '',
            f"All {verification['formal_traces']} formal traces were independently rescored "
            f"with unchanged v2 metrics; {len(verification['errors'])} verification errors. "
            f"All {verification['baseline_q_v_z_identical']} baseline q/v/z traces exactly "
            'match the prior v2 run. Promoting the same native contact impulses '
            'to float64 before division changes force projection only by '
            f"<= {verification['baseline_force_projection_roundoff_max_over_Fp']:.8g} Fp; "
            'all baseline pass flags are unchanged. Every linear control has '
            'zero native limit impulse. Replay command sequences match their '
            'source contact histories bit for bit. All three native probe-motion '
            'audits also reproduce their corresponding formal control q/v, '
            'force and native-impulse arrays exactly; the actuator-work audit '
            'was independently recomputed with zero errors.', '',
            'PhysX CPU TGS solves contact constraints, then internal articulation '
            'constraints, then advances each position substep; velocity '
            'iterations follow the position advances. The source also ties '
            'substep length and bias policy to the position iteration count. '
            'See the [exact 5.6.1 loop](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L2565). '
            'The data establish improvement with this combined native setting, '
            'not a separate measurement of the contact-bias term. Source '
            'snapshots and hashes are retained under `rc4/source_evidence/`.', '',
            '## Unauthorized choices I made', '',
            '- Chose 0.5 um per-shape positive rest offset so it is strictly '
            'below the minimum contact offset. This is a diagnostic geometry '
            'setting, not a calibrated mechanical parameter.',
            '- Used q_H_star as the linear-control equilibrium, widened limits '
            'to +/-10T and pressed by 0.3T over 3 s. This preserves the original '
            'spring coefficients while removing snap/stop confounds. Other '
            'registered criteria are explicitly inapplicable to this control.',
            '- Added matched-grid 0.25 ms/10/1 and 4 ms/10/1 controls to separate '
            'dt dependence from the production timestep policy. They are not '
            'new accepted operating modes.',
            '- Added a three-trace native probe-motion supply audit after the '
            'first controls. It uses no new physics parameters and changes no '
            'registered metric or threshold.',
            '- Read contact force projection in float64 and logged exact '
            'sphere-box end geometry plus masked callback separations. The '
            'baseline states and pass flags are independently unchanged.',
            '- Selected core 121 with nice 19 because core 24 was busy; kept '
            'one CPU process active at a time. There were no S5 implementation '
            'failures requiring a numerical fix. One post-run source comment '
            'clarifies the D-pad replay interpretation; executed source bytes '
            'are preserved separately.', '',
            'No src, tests, shared protocol/metrics, engine source, shared '
            'environment, native asset, default policy, damping, mass or '
            'armature was changed. No hardware, station, GPU or renderer was '
            'used. The old SDK and a3 environment only were read. S4 is '
            'canceled; no L2 readiness assumption or access was made.', '',
            '## Verification handles and stop point', '',
            '- `rc4/data/*_index.json` and every relative NPZ/JSON handle '
            'contain all 416 formal full-resolution traces and frozen scores.',
            '- `rc4/per_run.csv`, `rc4/probe_failures.csv`, '
            '`rc4/work_audit/work_audit.json` and its extra NPZ motion records '
            'supply every table quantity, including native lower/upper-limit '
            'impulses and the worst/bottom frames.',
            '- `rc4/verification.json`, `rc4/data/*_executed_source.json`, '
            '`rc4/source_evidence/`, `rc4/final_source_manifest.json`, and '
            '`rc4/staged_scan.log` record scoring and provenance. The unchanged '
            'staged scanner uses the primary checkout\'s ignored config via '
            'read-only open redirection, as in prior steps.',
            '- Entry points: `rc/rc4.py`, `rc/rc4_work.py`, `rc/rc4_plan.json`, '
            'and `rc/report_rc4.py`. The only reused-model addition is optional '
            'scene-config kwargs for the two requested public flag controls; '
            'its previous defaults are preserved.', '',
            'The 32/1 and 128/16 setting is an RC4 probe-matrix candidate for '
            'the reviewer. No production adoption, full pad acceptance or '
            'new-wheel run is claimed. Await the separate L2-ready briefing.', '',
            '## Ruling S-2 (verbatim)', '', '```markdown',
            (root/'ruling_S2_VERBATIM.md').read_text().rstrip('\n'), '```', '']
    (root.parent/'S3_REPORT.md').write_text('\n'.join(out))
    print(root.parent/'S3_REPORT.md')


if __name__ == '__main__':
    main()
