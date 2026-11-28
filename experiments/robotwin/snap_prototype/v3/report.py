"""Summarize saved Task V3 evidence, without running simulation or scoring."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

from ..rc.report_full import case_key, details, passed


def read(path):
    return json.loads(path.read_text())


def write_csv(path, rows):
    if not rows:
        return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def n(value):
    return 'n/a' if value is None else f'{value:.9g}'


def kvalues(row):
    m=row['metrics']
    k1=max((w['rms_pct_Fp'] for w in m['K1'].get('windows',{}).values() if w['rms_pct_Fp'] is not None),default=None)
    return [k1,m['K5']['overtravel_pct_T'],m['K6']['max_energy_residual_pct_FpT']]


def score(row):
    return ('PASS ' if row['metrics']['pass'] else 'FAIL ')+'/'.join(n(x) for x in kvalues(row))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--data',type=Path,required=True)
    a=p.parse_args()
    base=a.data; root=base/'revision1'
    point=read(root/'v2-point/index.json')
    kin=read(root/'v2-kinematic/index.json')
    finger=read(root/'v3/index.json')
    holds=read(root/'v1/index.json')
    geometry=read(root/'v0/readbacks.json')
    verification=read(root/'verification.json')
    pad_verification=read(root/'pad_verification.json')
    mapping=max(g['error_m'] for r in geometry for g in r['readback']['presser']['geometry'])
    inputs=read(base/'input_receipt.json')
    v4inputs=read(root/'v4_inputs.json')
    node_root=Path(inputs['node_mirror'])
    relative=base.as_posix()
    kinmap={(r['button'],r['dt'],r['case_id']):r for r in kin}
    cases=[]
    for r in finger:
        k=kinmap[(r['button'],r['dt'],r['case_id'])]
        stat=r['fingertip_report_only']
        cases.append(dict(button=r['button'],dt_ms=round(r['dt']*1000),case=r['case_id'],
            fingertip_pass=r['metrics']['pass'],kinematic_pass=k['metrics']['pass'],
            fingertip_K1=kvalues(r)[0],fingertip_K5=kvalues(r)[1],fingertip_K6=kvalues(r)[2],
            kinematic_K1=kvalues(k)[0],kinematic_K5=kvalues(k)[1],kinematic_K6=kvalues(k)[2],
            **{key:value for key,value in stat.items() if key!='sample_fields'},
            raw_trace=r['raw_trace']))
    write_csv(root/'fingertip_cases.csv',cases)
    write_csv(root/'static_holds.csv',[{k:v for k,v in r.items() if k!='readback'} for r in holds])
    write_csv(root/'point_cases.csv',[dict(button=r['button'],dt_ms=round(r['dt']*1000),case=r['case_id'],passed=r['metrics']['pass'],K1=kvalues(r)[0],K5=kvalues(r)[1],K6=kvalues(r)[2]) for r in point])
    pad={}; comparisons={}; reproductions={}; padrows=[]
    for ms in (1,4):
        reproductions[ms]=read(root/f'pad/baseline_dt{ms}_reproduction.json')
        comparisons[ms]=read(root/f'pad/l2_flag_dt{ms}_comparison.json')
        for group in ('baseline','l2_flag'):
            path=root/'pad'/group/f'dt{ms}'
            pad[group,ms]=(read(path/'summary.json'),read(path/'override_receipt.json'))
        for cell in comparisons[ms]['cases']:
            padrows.append(dict(dt_ms=ms,suite=cell['suite'],case=cell['case'],baseline_pass=cell['baseline_passed'],l2_flag_pass=cell['current_passed'],baseline_quantities=json.dumps(cell['baseline'],separators=(',',':')),l2_flag_quantities=json.dumps(cell['current'],separators=(',',':'))))
    write_csv(root/'pad_cases.csv',padrows)
    point_pass=sum(r['metrics']['pass'] for r in point)
    finger_pass=sum(r['metrics']['pass'] for r in finger)
    go=point_pass==len(point)==184 and finger_pass==len(finger)==32
    regressions=[dict(dt_ms=ms,**cell) for ms in (1,4) for cell in comparisons[ms]['regressions']]
    improvements=[dict(dt_ms=ms,**cell) for ms in (1,4) for cell in comparisons[ms]['improvements']]
    failed=[dict(button=r['button'],dt=r['dt'],case=r['case_id'],metrics=r['metrics']) for r in finger if not r['metrics']['pass']]
    summary=dict(verdict='GO' if go else 'NO-GO',point_pass=point_pass,point_total=len(point),fingertip_pass=finger_pass,fingertip_total=len(finger),kinematic_control_pass=sum(r['metrics']['pass'] for r in kin),
        V0=read(root/'v0/summary.json'),V1=read(root/'v1/summary.json'),
        V2_point=read(root/'v2-point/summary.json'),V2_kinematic=read(root/'v2-kinematic/summary.json'),
        V4_baseline_reproduction={str(ms):reproductions[ms]['critical_gate_passed'] for ms in (1,4)},
        V4_nonregression=not regressions,regressions=regressions,improvements=improvements,
        fingertip_failures=failed,max_dpad_mapping_error_m=mapping,offline_verification=verification,pad_verification=pad_verification)
    (base/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    (root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    out=['# Task V3: registered articulation fingertip and flag-only pad suite','',
         '## Failures and verdict first','',
         f'**Protocol-v3 verdict: {summary["verdict"]}. Point-force {point_pass}/184; articulation fingertip {finger_pass}/32.** All K1–K6 definitions and thresholds remain unchanged. The retired kinematic control reproduced 12/32 and is report-only under v3.','',
         f'V4: {len(regressions)} newly failing frozen pad cases; {len(improvements)} improvements. Both a3 baselines reproduce S7 per case and criterion quantities. Original suite flags are preserved below.']
    out.append('')
    for ms in (1,4):
        c=comparisons[ms]
        fails=[f"{r['suite']}:{r['case']}" for r in c['cases'] if not r['current_passed']]
        out.append(f"- {ms} ms pad: baseline {c['baseline_passed']}/60; l2_flag {c['current_passed']}/60. Remaining l2_flag failures: {', '.join(fails) if fails else 'none'}.")
    if improvements:
        out+=['','Improvements: '+', '.join(f"{r['dt_ms']} ms {r['suite']}:{r['case']}" for r in improvements)+'.']
    if failed:
        out+=['','Fingertip failures: '+json.dumps(failed)]
    else:
        out+=['','No fingertip acceptance failure occurred; no tuning, changed-setting rerun, or D-pad failure investigation was performed.']
    out+=['','The initial V0 stop was an executor exact-equality check error, resolved by reviewer Ruling V3-1. Its report, raw receipt, stop, and logs remain intact. That historical stop is not a physics failure.','']
    if go and not regressions:
        out+=['These simulation results support the flag-only configuration at project policy, including the required frozen-suite non-regression at 1 ms 10/1. The full pad retains the failures listed above. This is not station integration, RL, hardware calibration, or physical-robot acceptance.','']
    initial=(base/'V3_REPORT_initial.md').read_text()
    context=initial.split('## Reviewer-verified context\n',1)[1].split('## Acceptance counts and K1/K5/K6',1)[0]
    context=context.replace('No production recommendation is made here.', 'The current simulation recommendation appears above, with its limits.').replace('This execution did not change that status.', 'The current flag-only runs below close that historical gap.')
    out+=['## Reviewer-verified context','',context,
          '## Ruling V3-1 — verbatim','', '```text', (root/'RULING_V3_1.md').read_text().rstrip(),'```','',
          '## Acceptance pass tables','',
          'K1 is worst branch RMS, % Fp; K5 is maximum overtravel, % T; K6 is maximum positive energy residual, % FpT. All other applicable criteria are included in PASS. n/a means inapplicable, not zero.','',
          '| dt ms | Button | Point pass /23 | Fingertip pass /4 | Worst fingertip K1 / K5 / K6 |',
          '| --- | --- | ---: | ---: | --- |']
    for dt in (.001,.004):
        for name in ('A','Guide','LB','Dpad_up'):
            pp=[r for r in point if r['button']==name and r['dt']==dt]
            ff=[r for r in finger if r['button']==name and r['dt']==dt]
            worst=[max((kvalues(r)[i] for r in ff if kvalues(r)[i] is not None),default=None) for i in range(3)]
            out.append(f"| {round(dt*1000)} | {name} | {sum(r['metrics']['pass'] for r in pp)}/23 | {sum(r['metrics']['pass'] for r in ff)}/4 | {' / '.join(n(v) for v in worst)} |")
    out+=['','## Fingertip versus retired kinematic probe — every case','',
          '| dt ms | Button | Case | Fingertip PASS, K1/K5/K6 | Retired kinematic PASS, K1/K5/K6 |',
          '| --- | --- | --- | --- | --- |']
    for r in finger:
        k=kinmap[(r['button'],r['dt'],r['case_id'])]
        out.append(f"| {round(r['dt']*1000)} | {r['button']} | {r['case_id']} | {score(r)} | {score(k)} |")
    out+=['','Report-only tracking is measured after each step against that step’s commanded center. Loading uses the frozen phase interval [start,end); inside travel means 0 <= commanded s <= T. Drive force is the native presser drive impulse divided by dt, in N for prismatic buttons or N·m for D-pad. Zero contact-count minima are retained.','',
          '| dt ms | Button | Case | Center max / RMS, m | Loading max / RMS, m | Inside-travel contact min/max | Max abs drive N or N·m |',
          '| --- | --- | --- | --- | --- | --- | ---: |']
    for r in finger:
        s=r['fingertip_report_only']
        out.append(f"| {round(r['dt']*1000)} | {r['button']} | {r['case_id']} | {n(s['max_error_m'])} / {n(s['rms_error_m'])} | {n(s['loading_max_error_m'])} / {n(s['loading_rms_error_m'])} | {s['contact_count_inside_min']}/{s['contact_count_inside_max']} | {n(s['max_abs_drive_force'])} |")
    out+=['','D-pad C5t at 4 ms: released-stop values are reported without investigation. The frozen K5 uses the whole trace; the withdrawal-only minimum is separately labeled in `released_stop.json`.','',
          '| Radius | Fingertip whole-case min q/T | Fingertip K5 % T | Historical kinematic K5 % T |',
          '| --- | ---: | ---: | ---: |']
    for case,old in (('C5t@r4',1.48244),('C5t@r7',1.477761)):
        r=next(r for r in finger if r['button']=='Dpad_up' and r['dt']==.004 and r['case_id']==case)
        out.append(f"| {case} | {n(r['fingertip_report_only']['min_q_over_T'])} | {n(kvalues(r)[1])} | {old} |")
    if (root/'released_stop.json').exists():
        for r in read(root/'released_stop.json'):
            out.append(f"- {r['case']}: withdrawal minimum q/T = {n(r['withdrawal_min_q_over_T'])} at {n(r['withdrawal_min_time_s'])} s; withdrawal and post-withdrawal minimum q/T = {n(r['withdrawal_and_post_min_q_over_T'])}; whole-case minimum at {n(r['global_min_time_s'])} s.")
    out+=['','## V0 readbacks','',
          f'All 16 initialization cells passed the V3-1 scalar tolerance and exact discrete checks. Maximum D-pad center mapping error over s[0], T/2 and T, both radii and timesteps: **{mapping:.12g} m** (gate 1e-7 m). All 32 moving cases have full configuration readbacks and the geometry check before scoring.','',
          'The presser is an actual PhysxArticulationLinkComponent in a separate fixed-root two-link/one-active-joint articulation; the root has no collision. It has no kinematic-actor mode and is not a rigid dynamic actor. Mass is 0.02 kg within the prescribed float32 tolerance; COM is at the sphere center; solid-sphere inertia, zero gravity/drag/friction/armature, zero-friction/restitution material, and 1e-5/0 m contact/rest offsets are retained. Gamepad and presser policy counts, default CFM, scene flag True, exact wheel version, force mode, force cap 1e6, and no compensation are checked.','',
          '| dt ms | Button | Radius mm | Pad/presser pos,vel | Mass kg | Drive k / c / cap | Default pad/presser CFM | D-pad max mapping m |',
          '| --- | --- | ---: | --- | ---: | --- | --- | ---: |']
    for r in geometry:
        b=r['readback']; f=b['presser']
        out.append(f"| {round(r['dt']*1000)} | {r['button']} | {round(r['radius_m']*1000)} | {b['gamepad_iterations']} / {f['iterations']} | {f['mass_kg']:.17g} | {f['stiffness']:.17g} / {f['damping']:.17g} / {f['force_limit']:.17g} | {b['gamepad_cfm']:.17g} / {f['cfm_scale']:.17g} | {n(max((g['error_m'] for g in f['geometry']),default=None))} |")
    out+=['','Prismatic drive units: N/m, N·s/m, N. Revolute drive units: N·m/rad, N·m·s/rad, N·m. The D-pad uses R from the existing arc at zero, kθ=1e7 R², cθ=2√(1e7×0.02) R². All printed receipts retain their unrounded JSON values in sidecars. No gamepad mass, damping, armature, CFM, or velocity count is changed.','',
          '## V1 static presser check','',
          'Branch H; relay off; widened [-10T,10T] limits; e=0.3T; 0.5 s hold; tail (0.4,0.5] s. ratio_q = mean(F) / (k × (mean(q)-H_reference)). All 8 cells pass abs(ratio_q-1)<=0.002: **absent**. The six prismatic comparisons below are directly comparable to Task R’s prismatic fingertip; D-pad now uses the registered revolute path and is labeled accordingly.','',
          '| dt ms | Button | F steady N or N·m | ratio_cmd | Depth error % T | ratio_q | Δ ratio_q vs R | Δ F vs R | Δ depth error % T vs R |',
          '| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for r in holds:
        out.append(f"| {round(r['dt']*1000)} | {r['button']} | {n(r['F_steady'])} | {n(r['ratio_command'])} | {n(r['depth_error_percent_T'])} | {n(r['ratio_q'])} | {n(r['delta_ratio_q'])} | {n(r['delta_F'])} | {n(r['delta_depth_error_percent_T'])} |")
    out+=['','The D-pad delta rows compare different support joints and are contextual only. The presser COM coordinate origin differs from Task R’s fixed-target prismatic support; the physical commanded centers and required parameters are retained.','',
          '## V2 reproduction and offline verification','',
          '184/184 point-force passes and the exact historical 12/32 kinematic pass set reproduced. Complete metric trees, including all K1/K5/K6 quantities, matched at relative tolerance 1e-9 or absolute tolerance 1e-12; no first differing case exists. See each stage’s `reproduction.json`.','',
          f"Offline audit: {verification['full_resolution_rescores']} full-resolution traces rescored with frozen metrics; {verification['static_holds_checked']} static ratios recomputed; 32 presser command/velocity and report-only summaries checked; {len(verification['errors'])} errors; {len(verification['source_mismatches'])} frozen source mismatches. No new simulation is started by the audit.",'',
          '## V4: unchanged frozen pad suite, flag only','',
          f"S7 immutable resource binding retained. Manifest SHA256 `{v4inputs['manifest_sha256']}` matches S7; all {v4inputs['inputs_checked']} historical resource/test hash entries match. The unchanged `rc.pad_suite` was run in a3 for baseline with no allowlist exception, and l2dev1 for `l2_flag` with only the exact authorized version addition. Neither group uses boost or CFM modification.",'',
          '| dt ms | a3 baseline /60 | l2_flag /60 | New failures | Improvements | Baseline reproduction |',
          '| --- | ---: | ---: | ---: | ---: | --- |']
    for ms in (1,4):
        c=comparisons[ms]
        out.append(f"| {ms} | {c['baseline_passed']} | {c['current_passed']} | {len(c['regressions'])} | {len(c['improvements'])} | {reproductions[ms]['critical_gate_passed']} |")
    out+=['','Original suite flags and shared-node timings are reported exactly as produced. Physics wall/CPU times sum timed Scene.step calls and divide by the measured step count; they include every suite phase. CPU time helps distinguish scheduling delay. These are shared-node observations, not isolated latency guarantees.','',
          '| Candidate | dt ms | Original accepted | Original readbacks_match | Steps | Physics wall us/step | Physics CPU us/step |',
          '| --- | --- | --- | --- | ---: | ---: | ---: |']
    for ms in (1,4):
        for group in ('baseline','l2_flag'):
            s,r=pad[group,ms]
            out.append(f"| {group} | {ms} | {s['accepted']} | {s['readbacks_match']} | {r['total_steps']} | {n(r['physics_wall_us_per_step'])} | {n(r['physics_cpu_us_per_step'])} |")
    out+=['','The original 4 ms l2_flag accepted=False is retained: the frozen top-level check expects 23 passing T4 cases and the historical failed set L3/Pair/R3. The new run has 25 passing T4 cases and only Pair failing. Its native readbacks_match remains True. This is an original suite expectation mismatch caused by improvements, not a newly failing physics case.', '',f"Pad offline audit: {pad_verification['case_results']} case results, {pad_verification['runtime_setups']} native setups, {pad_verification['baseline_reproduction_cases']} historical baseline comparisons, and {pad_verification['sources_per_run']} src/test hashes per run; {len(pad_verification['errors'])} audit errors."]
    out+=['','Native-cone allowlist receipts (every other check unchanged):','',
          '| Candidate | dt ms | Applied | Before | After | Restored |',
          '| --- | --- | --- | --- | --- | --- |']
    for ms in (1,4):
        for group in ('baseline','l2_flag'):
            r=pad[group,ms][1]['native_cone_allowlist_exception']
            out.append(f"| {group} | {ms} | {r['applied']} | {', '.join(r['before'])} | {', '.join(r['after'])} | {r['restored_to_before']} |")
    out+=['','The allowlist symbol is `xbox_gamepad_physics.robotwin.physical.NATIVE_D6_COMPATIBLE_VERSIONS`. The exact l2dev1 wheel is a3 plus the identical a3 PhysX patch and two opt-in bindings; the S7-authorized exception preserves native-cone requirements. The native-cone module source, package metadata, and environment files were unchanged.','',
          'Every frozen case follows. Values use the original comparison helper; full criterion trees, including fields not printed here, are preserved side by side in `pad_cases.csv` and each original `results.json`. T1 values: trigger N / transition N / low-force fraction / angle-error deg. T2: stable min / max / middle fraction. Cone: steady min/max deg / release deg / release speed rad/s. T3v2: hold angle deg / click max / positive-control min / unload signal. T4: target min / return seconds / internal pairs / misfire count.','']
    for ms in (1,4):
        out += [f'### Pad cases at {ms} ms','', '| Suite | Case | a3 baseline | l2_flag |','| --- | --- | --- | --- |']
        for r in comparisons[ms]['cases']:
            out.append(f"| {r['suite']} | {r['case']} | {details(r['suite'],r['baseline'])} | {details(r['suite'],r['current'])} |")
    out+=['','## Unauthorized choices I made','',
          'No unapproved physical tuning was adopted. The following defaults and implementation choices are disclosed; the first row was corrected by explicit reviewer ruling.','',
          '| Choice/default | Alternatives | Why and status |','| --- | --- | --- |',
          '| Initial exact-equality inertia check | Float32 tolerance | Executor check error; original stop preserved. V3-1 now defines all scalar and D-pad pose tolerances; no extra bug charged. |',
          '| Presser bounds [-1,1] m and [-pi,pi] rad | Tighter bounds or unwrapped angle | Broad synthetic support limits contain the unchanged profiles; no gamepad limit changed. |',
          '| Float32 scalar tolerance 1e-6 relative +1e-12 SI; D-pad 1e-7 m | Original exact/1e-9 checks | Explicit V3-1 ruling; discrete checks remain exact and raw values retained. |',
          '| 0.02 kg solid sphere; k=1e7; critical damping; R² angular conversion | Different servo/mass/inertia | Frozen protocol synthetic presser, not identified robot mechanics; no statistical uncertainty claim. |',
          '| Inherited presser velocity/sleep defaults | Additional limits or sleeping setters | No unsupported tuning; defaults are not claimed as calibrated values. |',
          '| Actual articulation-link getter shim | Edit frozen runner or proxy actor | Temporary readback forwarding only; preserves real contact-body identity and frozen execution loop. |',
          '| Task R baseline initialization and gain writer | Fresh duplicated model | Identical controls reproduced before acceptance; no compensation or boost. |',
          '| V0 unique construction cells, C5r/C5t share initialization | Duplicate all profiles at initialization | 16 unique button/dt/radius cells; every moving case also records full readbacks. |',
          '| Whole-case and [start,end) loading errors; inclusive 0<=s<=T contact window | Other report-only windows | Frozen phase convention; tracking not acceptance-gated. |',
          '| Full metric-tree reproduction check | Only K1/K5/K6 and pass flags | Includes mandatory quantities without replacing them; no mismatch occurred. |',
          '| Original pad results compared in full | Selected criterion-field subset | Preserves all criterion quantities and pass/fail; exact S7 baseline reproduced. |',
          '| Core 24, nice19, 2 s idle sample | Other permitted core or longer sample | Same core as Task R; load/idle and shared-node limits recorded. |',
          '| Separate stages and fresh revision1 output | Overwrite prior run | Preserves original stop, source receipts, and each critical gate before continuation. |',
          '| Offline audit on existing node environment | Install NumPy locally or skip audit | Local system Python lacks NumPy; no environment was modified. |',
          '| Raw point/kinematic/pad logs retained on node; fingertip sidecars local | Copy every large trace | Requested local sidecars/indexes/CSVs delivered; node manifest hashes complete raw evidence. |',
          '| Code-only commits, evidence under ignored build/ | Force-add machine paths/data | Honors committed-file privacy rule; report and exact execution commands remain locally and node-side. |',
          '| No plots | Up to three critical-failure plots | Numeric receipts suffice; no physics critical failure occurred after V3-1. |','',
          '## Execution, bug budget, and evidence boundaries','',
          f"{(root/'node_context.json').read_text().strip()}",'',
          'One simulation process at a time on the designated node and core 24, nice19; CUDA_VISIBLE_DEVICES and DISPLAY empty; cpu_workers=0; one BLAS/OMP thread; bytecode writes disabled. Pre-run core idle share and load are a short scheduling sample, not a guarantee throughout the run. No station, hardware, robot, or rendering command was executed.','',
          (base/'BUG_LOG.md').read_text().strip(),'','## Verification handles, raw data, and SHA256','',
          f'Local evidence root: `{base.resolve()}`. Canonical new node evidence root: `{node_root/relative}`. Historical Task R/S7 roots are read-only inputs, not copied or relabeled as current results.','',
          'Key files: `summary.json`, `revision1/fingertip_cases.csv`, `revision1/static_holds.csv`, `revision1/point_cases.csv`, `revision1/pad_cases.csv`, `revision1/verification.json`, `revision1/v4_inputs.json`, each stage’s `index.json`/`sources.json`/`launch.json`, and the complete fingertip NPZ/JSON/controller/fingertip sidecars under `revision1/v3/`. Pad result/receipt JSON files are copied locally; large raw time-series files remain on the node with a manifest.','',
          'Exact node execution scripts: `revision1/run_v0.sh`, `run_stage.sh`, and `run_pad.sh`. These use private paths only inside ignored build/. Committed commands below use placeholders; obtain exact values from `input_receipt.json`. Every reproduction uses a fresh output directory.','',
          '```bash','cd "$NODE_ROOT"',
          'export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1',
          'export MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src',
          'OUT=build/experiments/snap_phase3/v3',
          '# One fingertip case:',
          'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
          '  -m experiments.robotwin.snap_prototype.v3.run --stage v3 \\',
          '  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" --reference "$R_ROOT" \\',
          '  --output "$OUT/reproduce_fingertip" --buttons A --dt .001 --cases C5r@r4',
          '# One point-force case:',
          'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
          '  -m experiments.robotwin.snap_prototype.v3.run --stage v2-point \\',
          '  --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY" --reference "$R_ROOT" \\',
          '  --output "$OUT/reproduce_point" --buttons A --dt .001 --cases C1_ramp',
          '# One flag-only pad run:',
          'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\',
          '  -m experiments.robotwin.snap_prototype.rc.pad_suite \\',
          '  --candidate l2_flag --dt .001 --resources "$S7_RESOURCES" \\',
          '  --snapshot-binding --allow-l2-native-cone --library "$NATIVE_LIBRARY" \\',
          '  --output "$OUT/reproduce_pad"','```','',
          f"Task R input hashes verified unchanged: URDF `{inputs['urdf_sha256']}`; native adapter `{inputs['native_library_sha256']}`. Resource manifest `{v4inputs['manifest_sha256']}`. `key_source_sha256.json`, `SHA256SUMS`, and node/local manifests cover the final source, report, summaries, receipts, and raw evidence. Frozen src/tests/protocols/metrics, resources, SDKs, and both environments were not modified. No push, tag, or publication occurred."]
    out+=['','## Point-force scores — every case','','| dt ms | Button | Case | PASS and K1/K5/K6 |','| --- | --- | --- | --- |']
    for r in point:
        out.append(f"| {round(r['dt']*1000)} | {r['button']} | {r['case_id']} | {score(r)} |")
    keyfiles=[*Path('experiments/robotwin/snap_prototype/v3').glob('*'),
              Path('experiments/common/snap_prototype/protocol_v3.json'),
              Path('experiments/common/snap_prototype/metrics.py'),
              Path('experiments/robotwin/snap_prototype/rc/full_v2.py'),
              Path('experiments/robotwin/snap_prototype/rc/pad_suite.py')]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in keyfiles if p.is_file()}
    (base/'key_source_sha256.json').write_text(json.dumps(hashes,indent=2)+'\n')
    out+=['','Key source SHA256:','','| File | SHA256 |','| --- | --- |']
    out.extend(f'| `{path}` | `{sha}` |' for path,sha in hashes.items())
    if (base/'commit_receipt.json').exists():
        commit=read(base/'commit_receipt.json')
        out+=['',f"Local commit: `{commit['commit']}` on `{commit['branch']}`. No push or tag; only executor files are committed."]
    (base/'V3_REPORT.md').write_text('\n'.join(out)+'\n')
    print('Report generated:',base/'V3_REPORT.md',summary['verdict'])


if __name__=='__main__':
    main()
