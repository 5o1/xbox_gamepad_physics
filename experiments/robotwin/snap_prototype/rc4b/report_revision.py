"""American English Task R revision report from saved evidence only."""
import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def num(x):
    return 'not measured' if x is None else f'{x:.9g}'


def table(headers, rows):
    return ['| '+' | '.join(headers)+' |', '| '+' | '.join('---' for _ in headers)+' |',
            *('| '+' | '.join(map(str, row))+' |' for row in rows), '']


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data', type=Path, required=True)
    a = p.parse_args()
    root = a.data
    rev = root/'revision1'
    verification = read(rev/'verification.json')
    cost_verification = read(rev/'cost_verification.json')
    holds = verification['holds']
    matrix = verification['matrix']
    depth = verification['depth']
    exe = read(root/'execution.json')
    node_root = exe['node_mirror']+'/build/experiments/snap_phase3/rc4'
    source = Path(__file__).parent
    old = (root/'R_REPORT_initial.md').read_text()
    context = old.split('## Reviewer-verified context\n\n', 1)[1].split('## R1 setup and registered judgment', 1)[0]
    kinematic = [r for r in holds if r['group']=='r1']
    costs = {r['name']: r for r in cost_verification['rows']}

    def pad_cost(candidate):
        setting = 'zero' if candidate in ('l1c', 'l1a_l1c') else 'baseline'
        return ' / '.join(num(costs[f'pad_{setting}_dt{dt}']['native_median_us']) for dt in ('.001', '.004'))

    def stats(candidate):
        rows = [r for r in matrix if r['candidate']==candidate]
        point = sum(r['passed'] for r in rows if not r['probe'])
        probe = sum(r['passed'] for r in rows if r['probe'])
        return [point, probe, max(r['K1_worst_percent_Fp'] for r in rows), max(r['K5_overtravel_percent_T'] for r in rows), max(r['K6_percent_FpT'] for r in rows)]

    out = ['# Task R: RC4 alternatives — revision round 1 of 3', '',
           '## Failures and conclusion first', '',
           '**No tested L1 configuration is a full frozen-v2 GO at project position counts.** L1a contact-conditional compensation passes 184/184 point-force and 30/32 probe cases. '
           'L1a plus zero velocity iterations has the same counts. Both retain only the two 4 ms D-pad tap K5 failures (released-limit overtravel about 1.48% T, above the 1% limit). '
           'Zero velocity iterations alone remains 184/184 point-force and 12/32 probes. S7 was not entered because no L1 candidate passed the complete matrix.', '',
           '**The original R1 commanded-depth verdict remains mixed (33/48).** The reviewer authorized a separately labeled, post-hoc drive gate after seeing those data. '
           'Under that revised gate, the existing kinematic path is confirmed (48/48), the dynamic sphere and articulation fingertip paths are absent (48/48 each), and external qf also has no deficit (48/48). '
           'This is evidence about the tested static holds and solver paths, not full station snap/contact acceptance.', '',
           'The approved CFM hold control separates depth loss from drive force: button-link CFM=0 nearly removes the tested 4 ms depth loss while the actual-displacement force ratio still follows x_pred. '
           'Finite-mass contact holds have larger commanded-depth errors, up to about 9.41% T, despite their absent drive deficit. '
           'Changing the presser protocol therefore needs an owner decision and a newly registered acceptance matrix; it was not applied to frozen v2.', '',
           'L1b is a supported protocol proposal with no engine change. The measured station baseline below prices that unchanged option. '
           'The known boosted-count fallback has historical full-matrix correctness and freshly measured station cost; it is not adopted. '
           'L2 batch-isolation and L4 response-control notes, plus an upstream issue draft, were written only. Nothing was built or sent upstream.', '',
           f'For contacting-station throughput, the boosted fallback measured RTF {costs["station_boost_contact_dt.001"]["throughput_rtf"]:.4f} at 1 ms '
           f'and {costs["station_boost_contact_dt.004"]["throughput_rtf"]:.4f} at 4 ms, versus baseline '
           f'{costs["station_baseline_contact_dt.001"]["throughput_rtf"]:.4f} and {costs["station_baseline_contact_dt.004"]["throughput_rtf"]:.4f}. '
           'Thus the boosted 1 ms run is below realtime in aggregate, and the 4 ms run is only slightly above it; boosted p95 exceeds both timestep budgets. '
           'These are shared-node cost observations, not proof that the actual fingertip path requires the boost.', '',
           '## Reviewer-verified context', '', context.rstrip(), '',
           '## Ruling R-1 — verbatim', '',
           'The following revision was introduced after the initial kinematic data were observed. It does not rewrite that original gate.', '',
           '```markdown', (source/'RULING_R1.md').read_text().rstrip(), '```', '',
           '## R1 methods and evidence boundaries', '',
           'All new simulations used the existing l2dev1 environment on the assigned CPU node, core 24, nice 19, one simulation process at a time, cpu_workers=0, '
           'empty CUDA_VISIBLE_DEVICES and DISPLAY, and one OMP/MKL/OpenBLAS thread. No renderer, hardware command, installation, SDK build, environment modification, or production change occurred. '
           'The source and frozen metrics are those of this worktree; imported distribution metadata is retained separately from source identity.', '',
           'The unchanged Phase 2 V2Model is a fixed-root, one-DOF reduction populated with built URDF child mass, COM, and principal inertia. It is not a new full-gamepad mass-matrix measurement. '
           'The existing read-only native adapter calls createCache/commonInit/computeMassMatrix on this as-built subsystem; inversion of the 1x1 joint-space matrix gives r, '
           'including the actual D-pad revolute response. Native internal response agrees with inverse M within 1.01e-6 relative in the initial batch. '
           'The old scalar cache accessor retains a bounded small allocation until process exit; no new native code was compiled. '
           'URDF SHA256 is b52c15ea8190854e97fec1ee17b61b4b69d1bf01739df3aaf016369ddac87ec1, identical to the Phase 2 snap fixtures.', '',
           'Branch H only, relay off, widened [-10T,10T] limits, nominal registered k/c, zero armature/friction/gravity and link damping, and the flag on before scene creation. '
           'These are diagnostic prototype parameters, not identified hardware values. Each hold starts at H_reference+e with zero velocity; one unloaded zero-gain initialization step precedes the mass query, '
           'then q and velocity are reset. Each presser starts at the same commanded sphere center and has the same fixed center command for 0.5 s. There is no approach ramp. '
           'The D-pad uses the existing shared arc helper, fixture axis +X and cap normal -Z. F is generalized contact impulse/dt: N for prismatic controls and N*m about the actual axis for the D-pad. '
           'The common tail is (0.4,0.5] s. All requested contact tails retain contact points; limit impulses are zero in these widened-limit holds.', '',
           'The kinematic presser is the original 4 mm sphere. The dynamic 4 mm sphere has mass 0.2 kg and uniform-sphere inertia 0.4*m*R²; an independent world-to-sphere D6 joint locks its three translations. '
           'Its rotation remains free, with zero friction and no sphere torque. It is still a dynamic rigid actor in the regular contact solve; no joint attaches it to the gamepad. '
           'The fingertip is a separate fixed-root articulation with one prismatic child, mass 0.02 kg, the same sphere, and uniform-sphere inertia. Its prismatic axis points inward at the commanded contact location. '
           'A force drive with k=1e7 N/m, c=2*sqrt(k*m)=894.427 N*s/m, target zero and force cap 1e6 N holds its center. These are diagnostic servo settings selected before running the new paths, '
           'not changes to gamepad damping, mass, or armature. Measured maximum tail center errors are 4.577e-10 m and 2.029e-7 m, respectively.', '',
           'Presser counts stay at 10/1 or 64/16. The gamepad uses each requested count; the effective maximum is therefore 10/1, 32/1, 64/16, or 128/16. '
           'A separate eight-cell readback control records actual presser mass/counts for all four settings and both finite-mass paths. '
           'Island maxima are inferred from those readbacks, known scene membership, and the exact-tag batch-max source; no native island-count API was added. '
           'The kinematic actor contributes no count. Fixed roots and a world pin contribute no additional independently configured dynamic articulation.', '',
           'The revised gate is explicitly post-hoc: ratio_q = mean(F)/(k*(mean(q)-H_reference)); confirmed if every cell is within 0.25*(1-x_pred)+0.002 of x_pred; '
           'absent if every cell is within 0.002 of 1; otherwise mixed. The original ratio_cmd=mean(F)/(k*e_command) and signed depth error remain next to ratio_q. '
           'No frozen v2 scoring criterion, denominator, threshold, or protocol JSON was changed.', '']
    parameters=read(root/'r1/kinematic_index.json')
    out += ['Runtime parameter examples below use the first requested cell of each button. The D-pad has tiny float-dependent matrix variation across poses; '
            'every cell retains its own matrix and prediction. M is kg for prismatic coordinates or kg*m² for the revolute coordinate; k and c use N/m, N*s/m or N*m/rad, N*m*s/rad respectively.', '']
    out += table(['Button','Runtime M','Free r = inverse M','Nominal H k','Nominal c'],
                 [[name,*[num(value) for value in (r['free_mass_matrix'][0][0],r['free_inverse_mass_matrix'][0][0],r['nominal_k'],r['damping'])]]
                  for name in ('A','Guide','LB','Dpad_up') for r in [next(r for r in parameters if r['button']==name)]])
    summary_rows=[]
    for path in ('kinematic','dynamic','fingertip','qf'):
        rows=kinematic if path=='kinematic' else [r for r in holds if r['group']=='revision1/r1' and r['path']==path]
        verdict='confirmed' if all(r['confirmed'] for r in rows) else 'absent' if all(r['absent'] for r in rows) else 'mixed'
        summary_rows.append([path, len(rows), verdict, sum(r['confirmed'] for r in rows),sum(r['absent'] for r in rows),
                             f"{min(r['ratio_cmd'] for r in rows):.7g}..{max(r['ratio_cmd'] for r in rows):.7g}",
                             num(max(abs(r['depth_error_percent_T']) for r in rows))])
    out += table(['Path','Cells','Revised verdict','Confirmed cells','Absent cells','Command-depth ratio range','Max abs mean depth error %T'], summary_rows)
    for path in ('kinematic','dynamic','fingertip','qf'):
        rows=kinematic if path=='kinematic' else [r for r in holds if r['group']=='revision1/r1' and r['path']==path]
        out += [f'### R1: {path}', '']
        if path=='kinematic':
            out += ['Original commanded-depth verdict: **mixed, 33/48**, retained unchanged. Revised actual-displacement verdict: **confirmed, 48/48**. '
                    'Maximum absolute ratio_q-x_pred mismatch is 1.394e-6.', '']
        if path=='qf':
            out += ['No presser: apply qf=k*e_command every step, initialize at the requested equilibrium, retain the same gains/limits/tail. '
                    'The maximum instantaneous tail equilibrium error is 0.000984999558% T across all controls/settings; '
                    'maximum abs(ratio_q-1) is 9.481e-6. The historical A 1 ms result is not substituted for these new measurements.', '']
        out += table(['Button','dt ms','Gamepad / effective pos,vel','e/T','F steady','ratio_cmd','Depth error %T','ratio_q','x_pred','Revised cell judgment'],
                     [[r['button'],num(r['dt']*1000),f"{r['position_iterations']}/{r['velocity_iterations']}",num(r['depth_over_T']),num(r['F']),num(r['ratio_cmd']),num(r['depth_error_percent_T']),num(r['ratio_q']),num(r['x_pred']),
                       'confirmed' if r['confirmed'] else 'absent' if r['absent'] else 'mixed'] for r in rows])
    out += ['### CFM hold control — report only', '',
            'The six default-CFM controls reproduce the earlier values. Changing only button-link CFM to zero removes almost all measured depth loss in these six conditions. '
            'This supports CFM as the dominant depth-loss contribution in this static-hold setup, without establishing a universal contact-compliance model or a moving-contact fix. '
            'ratio_q remains at x_pred in both settings. CFM zero was not promoted into the frozen matrix: this control is report-only as ruled, and Phase 2 already found CFM zero did not fix the full probe matrix.', '']
    cfm=[r for r in holds if r['group'].startswith('revision1/cfm/')]
    out += table(['Button','pos/vel at 4 ms','CFM setting','ratio_cmd','Depth error %T','ratio_q','x_pred'],
                 [[r['button'],f"{r['position_iterations']}/{r['velocity_iterations']}",r['group'].split('/')[-1],num(r['ratio_cmd']),num(r['depth_error_percent_T']),num(r['ratio_q']),num(r['x_pred'])] for r in cfm])
    out += ['## R2 ladder', '',
            'GO still requires every unchanged registered v2 criterion over 184 point-force and 32 probe cases, all buttons and both timesteps, flag on. '
            'L1a changes only experiment controller gains while previous-step button/presser contact points exist: s=1/(1-h*(h*k+c)*r), k\'=s*k, c\'=s*c; otherwise nominal gains. '
            'r is the runtime free-response scalar and h uses the gamepad position count. The unchanged kinematic probe adds no island count. '
            'All per-step gains, contact-condition flags, readbacks, and native timing are saved in controller NPZ files alongside the unmodified scoring trace. '
            'Point-force/free cases have no presser and always use nominal gains. The offline audit compares their actual traces to baseline.', '',
            'Full-pad native costs below are **no-contact count controls** at 1 ms / 4 ms, in us/step, measured through AQ\'s existing pad-only ablation. '
            'For L1a and its compensated combination, only the count reference is listed: these are not integrated full-pad candidate timings and do not include per-step gain writes. '
            'The separately measured one-DOF matrix fixture timing includes the actual controller and contact-query overhead. '
            'N/R means unrun or design-only, not zero passes.', '']
    ladders=[]
    for candidate,label in [('baseline','Baseline control'),('l1a','L1a: conditional gains'),('l1c','L1c: zero velocity'),('l1a_l1c','L1c + L1a')]:
        s=stats(candidate)
        ladders.append([label,f'{s[0]}/184',f'{s[1]}/32',num(s[2]),num(s[3]),num(s[4]),pad_cost(candidate),'NO-GO; not station-integrated'])
    ladders.insert(2,['L1b: no engine fix; fingertip protocol proposal','N/R; protocol unapplied','N/R; current v2 baseline stays 12/32','N/R','N/R','N/R',pad_cost('baseline'),'Unchanged station baseline below; static-hold evidence only'])
    ladders += [['L1d: other exposed settings','N/R','N/R','N/R','N/R','N/R','N/R','No new supported candidate'],
                ['L2: batch threshold binding design','N/R','N/R','N/R','N/R','N/R','N/R','No binding/build; only disconnected-island isolation'],
                ['L3: extension-point alternatives','N/R','N/R','N/R','N/R','N/R','N/R','Not implemented; contact model changes need evidence'],
                ['L4: drive response design + issue draft','N/R','N/R','N/R','N/R','N/R','N/R','No implementation/build; not demonstrated to fix K5']]
    out += table(['Rung','Point-force','Probe','Worst K1 %Fp','Worst K5 %T','Worst K6 %FpT','Full-pad count reference us 1/4 ms','Station / decision'],ladders)
    out += ['S7 was not run: no L1 candidate passed the frozen matrix. No suite result or full-pad non-regression is inferred from a timing scene. '
            'The timing wrapper uses S7\'s exact snapshot resolver binding and only the exact reviewer-authorized in-memory native-cone allowlist addition '
            '`3.0.3+concon.physx5.6.1.a3.l2dev1`, preserving all a2/a3 entries and other checks. Each cost_context.json records before/after values, justification, and restoration. '
            'The immutable source and assets remain unchanged.', '',
            '### Remaining failures and depth behavior', '']
    failed=[]
    for candidate in ('l1a','l1a_l1c'):
        for r in depth:
            if r['candidate']==candidate and r['K5_overtravel_percent_T']>1:
                failed.append([candidate,r['button'],r['case'],num(r['dt']*1000),num(r['K5_overtravel_percent_T']),num(r['min_q_over_T']),num(r['minimum_q_time_s']),num(r['limit_impulse_at_minimum_q']),num(r['K6_percent_FpT'])])
    out += table(['Candidate','Button','Case','dt ms','K5 %T','Minimum q/T','Time s','Limit impulse at minimum q','K6 %FpT'],failed)
    out += ['The remaining K5 violations occur at the released stop (negative q), not because the probe commands a deeper pressed stop. '
            'The signed lower-stop evidence and raw limit impulse are retained. L1a resolves the force/energy deficit measured against actual joint q, '
            'while commanded presser depth can still differ from q. `revision1/matrix_depth.csv` reports contact-conditioned shortfall, bottom q/T, min/max q/T, '
            'and K1/K5/K6 for all 128 probe traces. No undertravel statistic is silently substituted for frozen K5.', '',
            '### L1d disposition and higher layers', '',
            'The new evidence suggests the already authorized CFM hold control and finite-mass-path check; both are complete. No additional existing L1 setting is supported by these measurements as a full-GO remedy.', '']
    out += table(['Skipped setting/idea','Reason'],[
        ['CFM zero in another full matrix','R-1 authorizes the new hold control as report-only; Phase 2 already found no full RC4 fix.'],
        ['Offsets/rest offsets, PCM, enhanced determinism','Phase 2 rejected them; no new R1 result reverses that evidence.'],
        ['PGS','Previously investigated without a full GO; the new evidence isolates a TGS path difference, not a new PGS candidate.'],
        ['Matched acceleration drive','Exact-tag source retains an equivalent implicit factor; not a new path-specific remedy.'],
        ['External-force flag off','Task requires flag on; point-force balance is already correct and L2 flag alone does not fix the kinematic path.'],
        ['Friction-every-iteration','Not wired into CPU TGS in the researched source; fixture friction is zero.'],
        ['Restitution, friction, torsional patch settings','No evidence justifies changing the diagnostic contact model to hide a drive/limit failure.'],
        ['Contact impulse/depenetration caps, joint or link max velocity, sleeping','Caps or sleeping could change/hide dynamics; no physically supported new value. Timing uses an awake pad.'],
        ['Compliant contact','Adds an unidentified spring in series; material damping needs a binding and fingertip-compliance evidence.'],
        ['CCD/speculative CCD','No relevant exposed implementation for this TGS articulation contact path in the source research.'],
        ['Smaller dt / boosted whole-pad iterations','Not a new low-cost L1 remedy; boosted counts are only the known fallback and cost controls.'],
        ['Mass, damping, armature masking','Explicitly forbidden; no such gamepad physical change was made.'],
        ['Kinematic finger proxies','Explicitly list-only station architecture change; not prototyped.'],
        ['Dominance/contact modification','Not an existing exposed L1 fix; changes coupling or contact physics.'],
        ['Contact-last/backports/local repeated drive sweeps','Engine work outside implementation scope; naive repeated TGS drive calls multiply accumulated drive impulse.'],
        ['Unmeasured newer limit behavior','5.7 prismatic-limit changes do not directly diagnose the revolute D-pad released-stop failure.']])
    out += ['L2 design: [L2_DESIGN.md](../../../../experiments/robotwin/snap_prototype/rc4b/L2_DESIGN.md) explains existing setSolverArticulationBatchSize/setSolverBatchSize bindings, exact source lines, '
            'default preservation, and an unexecuted disconnected/contacting-island test. This can price the known boosted fallback when separate islands are batched; it cannot split a contacting hand from the pad. '
            'Task R made no batch API call or build. L4 design and [UPSTREAM_ISSUE_DRAFT.md](../../../../experiments/robotwin/snap_prototype/rc4b/UPSTREAM_ISSUE_DRAFT.md) '
            'describe an opt-in per-DOF coefficient response scale or contact-aware response. The default remains unchanged. '
            'The dynamic-path absence is a required control, and neither proposal is claimed to fix the remaining revolute limit failure. The issue was not submitted.', '',
            '## Shared-node cost and the correctness trade-off', '',
            'Formal cost results use the exact S7 full-pad resource snapshot, manifest SHA256 '
            '`4f9bae3e25db4addf9c51702816445b0c1de32342bb356657b4e9ce424cd2e51`. The first pass used the older snapshot; '
            'all its outputs/logs remain under cost_legacy_snapshot and are excluded from these tables. See the cost-step bug record below.', '',
            'AQ engine_probe.py is reused unchanged (SHA256 a359b8e163deaa70b1cd91732b2843808dbe8e8ad4922ebf92fb3cf09241932b), together with the existing station benchmark. '
            'Station support source/config/probe inputs are ordinary files copied into this mirror; source provenance is retained. Robot meshes and other large input assets stay on the node and are read-only. '
            'The station has two 28-DOF robot articulations and a fixed-root full-controls gamepad, no rendering or hardware I/O. '
            'Robot gains, masses, armatures and collision settings retain the original station configuration. The pad is explicitly awakened every step; no sleep-threshold tuning is used. '
            'No snap controller is integrated into this timing scene: its gamepad has the original constant-gain physical model. These costs establish scheduling overhead, not station snap correctness.', '',
            'One process on core 24, nice 19, three repetitions of 3000 measured steps after 500 warmup steps. The original contact preparation step count is retained; '
            'at 4 ms its simulated duration is four times the 1 ms preparation. Measured timing is at steady target, not an equivalence claim for a moving trajectory. '
            'Native median and full-step median/p95 are medians of the three per-trial statistics. Full-step mean pools all 9000 measured backend calls; throughput RTF is total simulated time divided by their summed wall time. '
            'The separately labeled median-based ratio is dt/full-step median; budget misses use each requested dt. '
            'These are labeled shared-node observations, not dedicated-core latency guarantees. The setup smoke is excluded.', '']
    formal=[r for r in cost_verification['rows'] if not r['name'].startswith('smoke')]
    out += table(['Scope/condition','dt ms','Pad pos/vel','Native median us','Full median us','Full p95 us','Full mean us','Throughput RTF','Steps over dt','Contact pairs mean'],
                 [[r['name'],num(r['dt']*1000),'/'.join(map(str,r['iterations'])),num(r['native_median_us']),num(r['total_median_us']),num(r['total_p95_us']),num(r['total_mean_us']),num(r['throughput_rtf']),f"{r['over_dt_steps']}/{r['steps']}",num(r['contact_pairs_mean'])] for r in formal])
    for dt in ('.001','.004'):
        base=costs[f'station_baseline_contact_dt{dt}']
        boost=costs[f'station_boost_contact_dt{dt}']
        out += [f'Contacting station at {float(dt)*1000:g} ms: baseline full-step median {base["total_median_us"]:.3f} us '
                f'versus boosted {boost["total_median_us"]:.3f} us ({boost["total_median_us"]/base["total_median_us"]:.3f}x); '
                f'boosted p95 {boost["total_p95_us"]:.3f} us, median-based ratio {boost["median_rtf"]:.4f}. '
                f'Measured throughput RTF is {base["throughput_rtf"]:.4f} at baseline versus {boost["throughput_rtf"]:.4f} boosted. '
                'The boosted median is below the requested timestep, while its p95 exceeds it; the mean-based throughput figure is the relevant aggregate realtime measurement. '
                'These shared-node data do not establish a per-step latency guarantee.', '']
    out += ['L1b makes no engine/station change, so its measured station cost is the project-count baseline in the table. Its future protocol cost and moving-contact acceptance remain unmeasured because the protocol is only proposed. '
            'L1a/L1c were not integrated into the station because they are not full matrix GO configurations. Their full controller/fixture costs, including contact queries and gain writes, '
            'are in the next table; the full-pad no-contact measurements are count controls only. Zero gamepad velocity iterations also cannot force a connected robot island to zero when a robot requests more.', '',
            'For the unchanged kinematic frozen-v2 gate, the available known fallback remains 32/1 and 128/16, with historical 184/184 point-force and 32/32 probe passes. '
            'Its current station timing is priced above alongside the baseline; correctness and timing were not rerun as one acceptance experiment. '
            'The cost comparison shows the price of the fallback, not that realtime and actual fingertip drive correctness are fundamentally incompatible: '
            'the measured fingertip path has no drive deficit at project counts. A separately registered moving-contact/fingertip matrix is needed before relaxing any owner gate.', '']
    timing=[]
    for candidate in ('baseline','l1a','l1c','l1a_l1c'):
        for dt in (.001,.004):
            rows=[r for r in matrix if r['candidate']==candidate and r['dt']==dt]
            n=sum(r['steps'] for r in rows)
            timing.append([candidate,num(dt*1000),n,num(sum(r['steps']*r['physics_wall_us_per_step'] for r in rows)/n),num(sum(r['steps']*r['physics_cpu_us_per_step'] for r in rows)/n),num(sum(r['steps']*r['full_controller_us_per_step'] for r in rows)/n)])
    out += table(['One-DOF matrix fixture','dt ms','Steps','Physics wall us/step','Physics CPU us/step','Full controller us/step'],timing)
    out += ['## Unauthorized choices, defaults, and revision history', '',
            'No production choice was adopted. All experiment defaults and discretionary choices are stated here; the original report and raw sidecars remain available as history.', '']
    out += table(['Choice','Alternatives','Why / limitation'],[
        ['Post-hoc gate','Keep original denominator only','Explicit R-1 ruling; original mixed 33/48 is retained, not relabeled.'],
        ['Static initialization at requested centers; no approach ramp','Approach from a common free pose','Retains original kinematic setup; all three pressers receive identical fixed center commands. Moving equivalence is unmeasured.'],
        ['Final 0.1 s mean/std in each 0.5 s hold','Different tail/longer settling','Same window as original gate; no outcome-based window tuning.'],
        ['Scalar runtime inverse M in S3 reduction','Nominal protocol inertia or full gamepad inverse M','Uses as-built subsystem inertials and actual revolute response; full-pad coupling not remeasured.'],
        ['World D6 translation pin for 0.2 kg sphere','Stiff Cartesian servo or a prismatic support','Permitted independent hold mechanism; no joint to gamepad; free sphere rotations are irrelevant at zero friction.'],
        ['Fingertip k=1e7 N/m and critical servo damping','World pin, other stiffness/damping','Chosen before new runs for submicrometer holding error, then measured; synthetic servo, not gamepad parameter masking.'],
        ['Fingertip prismatic limits [-1,1] m, target zero, no armature/friction or body drag','Tighter limits, added resistance','Synthetic support range is far outside measured servo motion. Its fixed root has no dynamic mass role. Other unmodified wheel defaults are not claimed as calibrated physical values.'],
        ['Uniform-sphere presser inertia 0.4*m*R²','Measured robot inertia','Synthetic spheres specified for the experiment; no mechanical replica claim.'],
        ['Presser policy 10/1 or 64/16; gamepad registered sweep','Raise presser count with gamepad or change mass','Preserves common baseline and keeps effective maximum unambiguous; supplemental actual readback control included.'],
        ['Existing offsets/rest offsets, CFM 0.025, zero friction/restitution','Retune contact model','Preserves baseline. Only approved report-only CFM controls change button CFM.'],
        ['Existing generic cap, 1e6 force cap, 1e6 max velocity, no root/gravity/body damping','Tune shape or caps','Inherited diagnostic fixture; not calibrated hardware; no widened-limit impulse.'],
        ['Flag-on CPU TGS; other exposed scene defaults unchanged','Flag off, PGS, extra scene tuning','Required task setup; no newly supported full-GO setting from R1.'],
        ['Previous-step contact point list, not impulse threshold, for gain switching','Current-step contact, positive-force test','Implements L1a exactly; first-contact/release lag retained and tested.'],
        ['Same model factory for baseline and L1 variants','Separate duplicated runners','Reuses unchanged frozen execution/scoring; initialization step and timing instrumentation common to controls.'],
        ['No-contact full-pad timing shared at equal counts','Integrate failed snap alternatives into station','No viable full-GO candidate; avoid presenting unvalidated station snap behavior. Matrix timing separately includes controller cost.'],
        ['AQ station source/config copied as ordinary files','Run directly in original workbench or ST mirror','Keeps generated files in own mirror with source hashes. ST mirror is not used in this revision.'],
        ['Core 24 nice 19, single simulation process','Dedicated node or dynamic core selection','Required shared-node allocation; no isolated performance claim. Large raw data remains node-side.'],
        ['Three 3000-step trials, 500 warmup, awake pad','Short timing/no warmup/natural sleep','Reuses established benchmark; prevents sleeping from masking costs.'],
        ['4 ms constant override in imported station module, per-call dt adapter','Edit station source or retain 1 ms clock','Process-only setting before creation; actual dt and robot/pad counts read back. Prep step counts retained and duration disclosed.'],
        ['Correct S7 snapshot for final cost','Older first-pass snapshot','Input receipt audit found mismatch; original pass archived; formal comparisons rerun, not relabeled.'],
        ['Exact L2 native-cone allowlist addition and immutable resolver','Edit guard/version metadata or resources','Explicit Task R/S7 authorization; before/after/restoration recorded; every other check unchanged.'],
        ['No new L1d variant','Tune caps, limits, velocity, gains further','No measured/source-supported physical setting left; prohibited masking and design-only layers respected.'],
        ['No plots','Up to three diagnostic plots','Complete numerical tables, per-frame traces, CSVs and offline audit suffice.'],
        ['Design-only L2/L4 and unsent issue','Implement/build/submit','Explicit scope restriction.'],
        ['Supplementary eight-cell presser readback control','Assume requested presser counts','Adds actual mass/count receipts without rewriting earlier full holds; all maxima match.']])
    out += ['Revision 1 bug budget: R1 continuation 0/3 numeric/simulator bugs; matrix 0/3; cost 1/3; L4 design review 1/3. '
            'Cost B1 was the older resource snapshot described above, fixed by preserving the first pass and rerunning against S7\'s exact snapshot. '
            'L4 design B1 was the existing helper\'s zero-response guard: simply passing scaled r=0 would disable the drive. The corrected design scales only the denominator and tests positivity against original r; it was not implemented or numerically validated. '
            'The original pre-ruling B1/B2/B3 analysis/metadata issues remain in R_REPORT_initial.md. Original q0=0 inherited metadata is still preserved there; '
            'actual initial q was target_q, and later runner metadata is explicit. The exact executed revision-one hold source is saved and hash matched; '
            'the later readback-field addition is used only by the supplemental control. No mismatch or K5 failure was treated as a bug to evade a stop or criterion.', '',
            '## Verification handles, raw data, and SHA256', '',
            f'Local report/evidence summaries: `{root.resolve()}`. Canonical complete node raw data: `{node_root}`. '
            'Large matrix/controller NPZ files, station inputs, derived URDFs and all trial timings remain on the node; local matrix directories may contain only a subset copied before the node-retention decision. '
            'Use the node manifest as the authority for complete membership.', '',
            f'Offline frozen rescoring: {verification["matrix_cells"]} complete traces; hold recomputation: {verification["hold_cells"]} cells. '
            f'Numerical errors: {len(verification["errors"])}; frozen source hash mismatches: {len(verification["frozen_source_errors"])}. '
            f'L1a point-force/free traces are bitwise identical to baseline in {verification["l1a_point_force_identical_cases"]}/{verification["l1a_point_force_compared_cases"]} cases '
            'for q, velocity, relay state, commanded/measured force, native drive force and limit impulse. '
            'Gain-scale arithmetic/readbacks, unmodified profiles/clocks, actual iteration settings, nominal free gains, preserved probe counts, and flag/launch receipts were checked. '
            'Cost trial arrays and summaries were recomputed independently; all native-cone exceptions restored. Verification files retain every discrepancy list, not only a success flag.', '',
            '`revision1/verification.json`, `r1_cells.csv`, `matrix_cells.csv`, `matrix_depth.csv`, and `cost_verification.json` contain derived values. '
            '`revision1/node_raw_sha256.json` hashes every canonical raw evidence file; local `SHA256SUMS` covers the delivered subset and report. '
            'Per-run source manifests and executed source snapshots retain source identity. The native adapter SHA256 is '
            '`32c375fe1d384f222012e3a81f18732674377eab73d37edf96f457da059b6a2e`. Source assets, protocols, src/, tests/, defaults, environments, and SAPIEN/PhysX source trees were not edited.', '',
            'One R1 cell (fingertip, A, 4 ms 64/16, e=0.3T):', '',
            '```bash', 'cd "$NODE_ROOT"',
            'export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1',
            'export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src',
            'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
            '  -m experiments.robotwin.snap_prototype.rc4b.r1 \\',
            '  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" \\',
            '  --output "$OUT/reproduce_r1" --path fingertip --buttons A --grid 2 --depths 0.3', '```', '',
            'One frozen v2 matrix cell (L1a, A, 4 ms probe ramp):', '',
            '```bash', 'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
            '  -m experiments.robotwin.snap_prototype.rc4b.matrix \\',
            '  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" \\',
            '  --output "$OUT/reproduce_matrix" --candidate l1a --buttons A --dt 0.004 --cases C5r@r4', '```', '',
            'Exact executed node commands and input locations are in execution.json and revision1/run_*.sh. '
            'These reproduction commands use fresh output directories. No push, tag, issue submission, production deployment, protocol adoption, or hardware action was performed.', '']
    (root/'R_REPORT.md').write_text('\n'.join(out))
    files={str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(root.rglob('*'))
           if f.is_file() and f.name!='SHA256SUMS'}
    (root/'SHA256SUMS').write_text(''.join(f'{sha}  {name}\n' for name,sha in files.items()))
    print(root/'R_REPORT.md')


if __name__=='__main__':
    main()
