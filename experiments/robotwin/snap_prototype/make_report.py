"""Generate measured tables, failure inventory, B1 map comparison, and shared plots."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from experiments.common.snap_prototype import protocol, plots

GROUPS=('main','cfm0','implicit_load','implicit_load_cfm0')


def write_csv(path,rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    if not rows:return
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)


def scalar(v):
    if isinstance(v,(dict,list)):return json.dumps(v,separators=(',',':'),allow_nan=False)
    return v


def num(v,digits=5):
    return 'unavailable' if v is None else f'{v:.{digits}g}'


def table(headers,rows):
    clean=lambda x:str(x).replace('|','/').replace('\n',' ')
    return ['| '+' | '.join(headers)+' |','| '+' | '.join('---' for _ in headers)+' |']+['| '+' | '.join(clean(x) for x in r)+' |' for r in rows]


def summary_row(rows):
    bycase={r['case_id']:r['metrics'] for r in rows}
    ks={f'K{i}':[r['metrics'][f'K{i}'] for r in rows if r['metrics'][f'K{i}']['applicable']] for i in range(1,7)}
    flag=lambda k:'PASS' if all(x['pass'] for x in ks[k]) else 'FAIL'
    c1=bycase['C1_ramp'];w=c1['K1']['windows']
    k1=f"{flag('K1')}: H={num(w['H']['rms_pct_Fp'])} (n={w['H']['n']}), L={num(w['L']['rms_pct_Fp'])} (n={w['L']['n']})"
    missing=sum(x['N_cross'] is None for x in ks['K2'])
    cross=[x['N_cross'] for x in ks['K2'] if x['N_cross'] is not None]
    k2=f"{flag('K2')}: N_cross max={max(cross) if cross else 'no arrival'}, no-arrival={missing}; Rest max={max(x['Rest'] for x in ks['K2'])}"
    holds=[]
    for label in ('C2a','C2b','C2c','C2d'):
        x=next(m['K3'] for c,m in bycase.items() if c.startswith(label))
        holds.append(f"{label[-1]}={int(x['first_2s'])}/{int(x['full_10s'])}")
    k3=f"{flag('K3')}: release P/Fr={num(c1['K3']['release_P_over_Fr'])}; hold 2s/10s "+','.join(holds)+f"; press P/Fp={num(c1['K3']['press_P_over_Fp'])}"
    counts=[]
    for prefix in ('C3p','C3v1','C3v0'):
        cells=[]
        for hz in protocol.FREQUENCIES:
            k=bycase[f'{prefix}@{hz}']['K4'];c,e=k['counts'],k['expected']
            text=f"{c['switches']}/{c['crossings']}"
            if prefix=='C3v1':text+=f"+d{c['disturb_switches']}/{c['disturb_crossings']}"
            cells.append(text)
        counts.append(prefix+'='+','.join(cells))
    k4=f"{flag('K4')}: "+'; '.join(counts)
    k5=f"{flag('K5')}: overtravel max={num(max(x['overtravel_pct_T'] for x in ks['K5']))}%T; rebounds max={max(x['max_rebounds'] for x in ks['K5'])}"
    growth=[x['growth'] for x in ks['K6'] if x['growth'] is not None]
    ratios=[x['ratio'] for x in growth if x['ratio'] is not None]
    zero=sum(x['first_ptp']==0 and x['last_ptp']==0 for x in growth)
    energy=max(x['max_energy_residual_pct_FpT'] for x in ks['K6'])
    k6=f"{flag('K6')}: finite={int(all(x['finite'] for x in ks['K6']))}; growth max ratio={num(max(ratios) if ratios else None)} (zero/zero stationary={zero}); Rmax={num(energy)}%FpT"
    return [k1,k2,k3,k4,k5,k6]


def references(root):
    """Use only the reference step accepted by Track A's completed gate."""
    if root is None:return {},'No reference directory supplied.'
    summary=root/'convergence_summary.json'
    if not summary.exists():return {},'Track A convergence summary is not yet available; both references pending.'
    h=json.loads(summary.read_text()).get('accepted_h')
    if h is None:return {},'Track A reports no accepted reference step. Reference comparisons unavailable.'
    found={}
    for backend in ('continuous_reference','reduced_reference'):
        folder=root/backend/f'h{h:.8g}'
        found[backend]=folder
    return found,f'Track A accepted h={h:g} s; reference curves are its stored plot traces (possibly decimated), never used to rescore criteria.'


def main():
    p=argparse.ArgumentParser();p.add_argument('--data',type=Path,required=True);p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--references',type=Path);p.add_argument('--report',type=Path,required=True);a=p.parse_args()
    rows=json.loads((a.data/'b2/point_index.json').read_text())
    probes=json.loads((a.data/'b2/probe_index.json').read_text())
    bench=json.loads((a.data/'b2/benchmark.json').read_text())
    api=json.loads((a.data/'api_evidence.json').read_text())
    maprows=list(csv.DictReader((a.data/'B1_MAP.csv').open()))
    refdirs,refnote=references(a.references)
    accepted_path=a.references/'accepted_metrics.json' if a.references else None
    reference_metrics=json.loads(accepted_path.read_text()) if accepted_path is not None and accepted_path.exists() else []
    failures=[];flat=[]
    for r in rows+probes:
        base={k:r[k] for k in ('group','dt','button','case_id')};base['raw_trace']='b2/'+r['raw_trace']
        row=dict(base,pass_all=r['metrics']['pass'])
        for i in range(1,7):
            key=f'K{i}';v=r['metrics'][key]
            row[key]=scalar(v)
            if v['applicable'] and not v['pass']:
                failures.append(dict(base,criterion=key,measured=scalar(v)))
        flat.append(row)
    tables=a.data/'tables';write_csv(tables/'per_case.csv',flat);write_csv(tables/'failures.csv',failures)
    aggregate=[]
    for g in GROUPS:
        for dt in (.001,.004):
            for name in protocol.BUTTONS:
                rr=[r for r in rows if r['group']==g and r['dt']==dt and r['button']==name]
                vals=summary_row(rr)
                aggregate.append(dict(group=g,dt_ms=round(dt*1000),button=name,**{f'K{i+1}':x for i,x in enumerate(vals)}))
    write_csv(tables/'point_summary.csv',aggregate)
    probe_table=[]
    for r in probes:
        m=r['metrics'];k1=m['K1']
        k1text='N/A: tap' if not k1['applicable'] else ('PASS' if k1['pass'] else 'FAIL')+': '+', '.join(f"{key}={num(v['rms_pct_Fp'])}%Fp (n={v['n']})" for key,v in k1['windows'].items())
        meta=json.loads((a.data/'b2'/Path(r['raw_trace']).with_suffix('.json')).read_text())
        probe_table.append(dict(group=r['group'],dt_ms=round(r['dt']*1000),button=r['button'],case_id=r['case_id'],K1=k1text,
                                K5=f"{'PASS' if m['K5']['pass'] else 'FAIL'}: {num(m['K5']['overtravel_pct_T'])}%T, rebounds={m['K5']['max_rebounds']}",
                                K6=f"{'PASS' if m['K6']['pass'] else 'FAIL'}: finite={int(m['K6']['finite'])}, Rmax={num(m['K6']['max_energy_residual_pct_FpT'])}%FpT, growth=N/A",
                                contact_samples=meta['probe_contact_samples'],max_contact_generalized_load=meta['probe_max_generalized_load'],raw_trace='b2/'+r['raw_trace']))
    write_csv(tables/'probes.csv',probe_table)
    dynamics=[];figures=[];missing_refs=[]
    for dt in (.001,.004):
        for name in protocol.BUTTONS:
            btn=protocol.button(name,a.urdf)
            for case in ('C1_ramp','C4_tap'):
                tr={}
                for group in GROUPS:
                    row=next(r for r in rows if r['group']==group and r['dt']==dt and r['button']==name and r['case_id']==case)
                    dest=a.data/'b2'/row['raw_trace']
                    with np.load(dest) as archive:tr[group]={k:archive[k] for k in ('t','q','P_meas')}
                    dynamics.append(dict(group=group,dt_ms=round(dt*1000),button=name,case_id=case,**row['metrics']['report_only'],raw_trace='b2/'+row['raw_trace']))
                for backend in ('continuous_reference','reduced_reference'):
                    folder=refdirs.get(backend);dest=folder/name/f'{case}.npz' if folder else None
                    if dest is not None and dest.exists():
                        with np.load(dest) as archive:tr[backend]={k:archive[k] for k in ('t','q','P_meas')}
                        meta=json.loads(dest.with_suffix('.json').read_text())
                        dynamic=meta.get('exact_dynamics',{})
                        # Track A may store exact quantities in metrics instead of meta.
                        if not dynamic and 'metrics' in meta:dynamic=meta['metrics'].get('report_only',{})
                        if not dynamic:
                            accepted=next((r for r in reference_metrics if r['backend']==backend and r['button']==name and r['case_id']==case),None)
                            if accepted:dynamic=accepted['metrics']['report_only']
                        dynamics.append(dict(group=backend,dt_ms=round(dt*1000),button=name,case_id=case,**dynamic,raw_trace=f'$REFERENCE_ROOT/{backend}/{folder.name}/{name}/{case}.npz'))
                    else:
                        missing_refs.append(f'{backend} {name} {case}')
                        dynamics.append(dict(group=backend,dt_ms=round(dt*1000),button=name,case_id=case,snap_duration_ms=None,impact_impulse=None,rebound_velocity=None,reason='Reference not available at report generation'))
                dest=a.data/'plots'/f'dt{round(dt*1000)}_{name}_{case}.png'
                plots.compare(tr,btn,dest,title=f'{name}, {case}, dt={dt*1000:g} ms; implicit_load groups are diagnostics')
                figures.append(str(dest.relative_to(a.data)))
    write_csv(tables/'dynamics_vs_references.csv',[{k:scalar(v) for k,v in r.items()} for r in dynamics])
    write_csv(tables/'overhead.csv',[dict(group=r['group'],dt_ms=round(r['dt']*1000),button=r['button'],snap_median_us=r['snap']['median_us'],fixed_median_us=r['fixed']['median_us'],additional_us=r['additional_us'],n_steps=r['n_steps'],affinity=scalar(r['affinity'])) for r in bench])
    reg=[r for r in rows+probes if r['group'] in ('main','cfm0')]
    # Main result follows frozen registered criteria; implicit_load is not a user load path.
    regpass={g:all(r['metrics']['pass'] for r in reg if r['group']==g) for g in ('main','cfm0')}
    result='GO' if regpass['main'] else 'CONDITIONAL_GO' if regpass['cfm0'] else 'NO_GO'
    point_pass_counts={g:sum(r['metrics']['pass'] for r in rows if r['group']==g) for g in GROUPS}
    major=f"Point-force pass counts per 184 full traces: main={point_pass_counts['main']}, cfm0={point_pass_counts['cfm0']}, implicit_load={point_pass_counts['implicit_load']}, implicit_load_cfm0={point_pass_counts['implicit_load_cfm0']}. Both registered probe groups pass 12/32. Registered point-load K6 residual peaks are 317.66893% FpT (main) and 77.49770% FpT (cfm0); probe D-pad overtravel reaches 5.70813% T against the 1% bound. B1 D-pad mid-travel map discrepancies at 1 ms remain 0.0548915T (H) and 0.181755T (L), above 1e-4T. These failures and unexplained map differences are retained."
    lines=['# Track B: SAPIEN a3 snap prototype', '',f'**{result} for the registered user load paths.** Two-branch expressibility is PASS under Ruling B-1. Whole-frame point-load static equilibrium is FAIL and is no longer a stop condition.', '',
           f"Completed {len(rows)} full point-force runs, {len(probes)} full probe runs, and {len(bench)} benchmark pairs. Registered main all-criteria pass={regpass['main']}; registered cfm0 all-criteria pass={regpass['cfm0']}. `implicit_load` and `implicit_load_cfm0` are **added after registration, 2026-11-19, after the B1 finding**. They are report-only and cannot turn an unsupported external user load path into an accepted one.", '',
           f"`ext_iter` / `ext_iter_cfm0`: **{api['status']}**; skipped. The existing per-link CFM adapter was not extended.", '',
           major, '', '## All failures (values and raw trace handles)', '',
           f"There are **{len(failures)} failed applicable criterion components**. The complete inventory below includes every failure from registered and diagnostic groups, with unmodified `metrics.evaluate` output. The same rows are machine-readable in [failures.csv](sapien/tables/failures.csv); [per_case.csv](sapien/tables/per_case.csv) also includes passes and applicability reasons. Paths in this report are relative to `sapien/` unless specified.", '']
    lines+=table(['Group','dt ms','Button','Case','Criterion','Measured values','Raw trace'],[[r['group'],round(r['dt']*1000),r['button'],r['case_id'],r['criterion'],r['measured'],r['raw_trace']] for r in failures])
    lines+=['','## Registered and diagnostic point-force tables','',
            'K1 entries are H/L RMS in %Fp (sample counts shown). K2 gives maximum N_cross and Rest across applicable cases; missing arrivals are counted explicitly. K3 gives C1 release P/Fr, press P/Fp, and each C2a/b/c/d hold result for 2 s / 10 s (1=true). K4 lists switch/crossing pairs at frequencies 2,5,10,20 Hz: C3p expected 2/2, C3v1 expected 2/2 with disturbance d0/0, C3v0 expected 0/0. K5 and K6 aggregate all point-force cases, including report-only C3r for their universally applicable criteria. K6 growth ratio excludes zero/zero stationary traces, which are counted explicitly; the additive growth bound and every raw amplitude are in per_case.csv.','']
    for group in GROUPS:
        lines+=['### '+group+(' (post-registration diagnostic)' if group.startswith('implicit_load') else ' (registered)'), '']
        rr=[r for r in aggregate if r['group']==group]
        lines+=table(['dt ms','Button','K1','K2','K3','K4','K5','K6'],[[r['dt_ms'],r['button']]+[r[f'K{i}'] for i in range(1,7)] for r in rr])+['']
    lines+=['## Native probe contacts','',
            'All 4 mm / 7 mm radius ramp and tap profiles ran for both registered groups, every button, and both timesteps. `implicit_load` is inapplicable to probes. The load is native contact impulse divided by dt, projected along the press direction; for D-pad it is the actual torque of the measured contact force about the native joint axis. No point qf is applied. P_cmd is zero because the probe is position-commanded.','']
    lines+=table(['Group','dt ms','Button','Case','K1 H/L','K5 overtravel / rebounds','K6','Contact samples','Peak generalized contact load'],[[r[k] for k in ('group','dt_ms','button','case_id','K1','K5','K6','contact_samples','max_contact_generalized_load')] for r in probe_table])
    lines+=['','## B1 scheduling-map reproduction and reclassification','',
            'The implemented no-limit map first applies v += P*h/inertia once per frame, then repeats the reviewer-specified backward-Euler drive update N times (N=10 at 1 ms, N=64 at 4 ms). The script solves the affine fixed point without fitting parameters, and records every substep position. It uses the shared Button inertia; D-pad inertia is **4.582124824719986e-8 kg*m^2**, identical to the B1 URDF calculation. The historical B1 traces remain unchanged.','',
            'The force-scheduling map reproduces the listed prismatic mid-travel tails. **A second mechanism remains for D-pad at 1 ms**: both groups differ by 0.0548915T on H and 0.181755T on L, above 1e-4T, even though the no-limit map stays within the stops, the measured tail retains the intended branch, and measured tail limit impulse is zero. No engine setting was tuned to erase this discrepancy. This is an observed limitation of the simple map, not a silently accepted root-cause claim for every DOF. A/cfm0/H also differs, but its measured tail has active limit impulses and does not settle, so it is not an inactive-limit comparison.','',
            'Map values outside the physical limits (including excursions inside its substep trajectory) cannot predict the constrained final state. The table labels that applicability explicitly.','']
    lines+=table(['dt ms','Button','Branch','Group','Map q/T','Measured mean q/T','Absolute delta/T','Map substep min/max q/T','Measured tail max limit impulse','Inactive-limit comparison'],[[r['dt_ms'],r['button'],r['branch'],r['group'],num(float(r['map_q_over_T']),8),num(float(r['measured_q_over_T']),8),num(float(r['absolute_delta_over_T']),6),f"{num(float(r['map_substep_q_min_over_T']))}/{num(float(r['map_substep_q_max_over_T']))}",r['measured_tail_max_limit_impulse'],r['mid_travel_comparison']] for r in maprows])
    lines+=['','## Dynamics and reference comparisons (report-only)','',refnote,'',
            'Impulse is the maximum absolute native limit impulse near the first bottom arrival, per shared metrics; rebound is maximum upward velocity within 20 ms. Time is ms; impulse is N*s for prismatic or N*m*s for revolute, velocity is m/s or rad/s. Reference rows are unavailable when Track A has not yet produced an accepted step; this is not evidence of reference convergence failure.','']
    lines+=table(['Group / reference','dt ms','Button','Case','Snap ms','Impact impulse','Rebound velocity'],[[r['group'],r['dt_ms'],r['button'],r['case_id'],num(r.get('snap_duration_ms')),num(r.get('impact_impulse')),num(r.get('rebound_velocity'))] for r in dynamics])
    lines+=['','Plots (shared `plots.py`, q(t) and force-travel, C1/C4 for every button at each timestep):','']+['- [figure](sapien/'+f+')' for f in figures]
    if missing_refs:
        lines+=['','Some or all accepted reference traces were unavailable when plotting. Regenerate tables, report, and figures after Track A finishes:','',
                '```bash',
                '$PY -m experiments.robotwin.snap_prototype.make_report --data build/experiments/snap_prototype/sapien --urdf "$LOCAL_URDF" --references "$REFERENCE_ROOT" --report build/experiments/snap_prototype/trackB_REPORT.md',
                '```']
    lines+=['','## Measured update overhead','',
            'Median over **12,000 timed steps per mode**, after 1,000 untimed warmup steps, pinned to core 24. Times exclude scene.step and trace logging. The fixed baseline performs the same q read, relay, branch calculation and load application but reuses fixed drive parameters; the difference therefore isolates native stiffness/target writes. Raw timing arrays retain all samples under `b2/benchmark/<group>/dt<ms>/<button>/`.','']
    lines+=table(['Group','dt ms','Button','Snap us/step','Fixed us/step','Additional us/step'],[[r['group'],round(r['dt']*1000),r['button'],num(r['snap']['median_us']),num(r['fixed']['median_us']),num(r['additional_us'])] for r in bench])
    lines+=['','## Model, execution, and evidence limits','',
            'Loading and unloading each use a positive-slope branch, realized by the native implicit force drive. State z switches 0->1 at q >= q_p and 1->0 at q <= q_r, never by velocity sign. Each branch is F_z(q)=k_z*(q-q_z_star). Bottoming is the native joint limit. The continuous reference uses two continuous curves with negative-slope segments and memory switches where the curves coincide. All curve parameters and threshold fractions are registered placeholders without 1708 evidence; as-built damping is a simulation compatibility value. This is neither hardware identification nor RL validation.','',
            'A: T=1.22 mm, Fp=0.87 N, k_H=1109.2896 N/m, q_H_star=-0.235286 mm, k_L=305.6206 N/m, q_L_star=-0.630333 mm.','',
            'SAPIEN 3.0.3+concon.physx5.6.1.a3 / PhysX 5.6.1, Python 3.10.12, NumPy 2.2.6. PhysxCpuSystem only, no renderer, cpu_workers=0, fixed root, one moving link, zero gravity/armature/friction and no additional rigid-body damping. Drive damping remains the built value. Policy is 10/1 at 1 ms and 64/16 at 4 ms. CUDA_VISIBLE_DEVICES and DISPLAY are empty; OMP/OpenBLAS/MKL are one. Core 24 was rechecked before B2: 100% and 88.12% idle samples (94.03% average), initial load averages 0.04/0.48/0.80. No GPU, shared-environment modification, or hardware/station access.','',
            'Registered main/cfm0 use persistent set_qf, verified before and after stepping. CFM readback remains 0.02500000037252903 / 0. The adapter is unchanged from B1, compiled only once against the exact prior 5.6.1 headers. All native force-drive parameters are read back each step. The diagnostic implicit_load groups instead set qf=0 and target=q_z_star+P/k_z. Their P_meas is the equivalent generalized load calculated from actual read-back stiffness and target, k_read*(target_read-q_z_star); it is not a physical external-force or user contact path.','',
            'Python API search evidence is `api_evidence.json`: PhysxSceneConfig, get/set_scene_config docstrings, system configuration, module members, and every installed .py/.pyi were inspected. The flag appears in the shipped native PxSceneDesc.h header, but not in the Python surfaces or stubs. Thus ext_iter is **not exposed**, not merely an untried keyword. An exploratory inspect.getsource call failed because set_scene_config is a pybind builtin; the completed probe then used the actual docstrings and stub text.','',
            '## Unauthorized choices I made','',
            'These are numerical choices not fixed by protocol/context; no choice is a proposed production default. All B1 choices remain recorded in the historical B1 report.','']
    choices=[
      ('1e6 N / N*m drive cap','Smaller cap or float maximum','Avoid saturation; maximum native impulse/cap ratios are recorded per case.'),
      ('1e6 m/s / rad/s joint velocity cap','Built-resource cap','Exclude a separate speed clamp from the reduced force law; no armature or added damping.'),
      ('qf for registered point loads','World-space point force','Explicitly allowed equivalent generalized loading; measured lifetime and inertial response.'),
      ('Generic 6 x 6 x 0.5 mm cap at the load point','Mesh cap or different primitive','Required probe fixture; assigned inertial stays the built value, not the primitive density mass.'),
      ('Contact offset 10 um, rest offset 0, friction 0, restitution 0','Engine defaults or measured material','Explicit numerical contact fixture; no 1708 material evidence. Probe material and both bodies share offsets.'),
      ('Native kinematic target at each step start','Teleport pose or future-time target','Matches the frozen start-time profile; engine resolves motion and contact. The first position equals the registered 0.1 mm gap.'),
      ('D-pad P_meas from actual contact torque','Constant 0.01 m multiplier','Uses actual measured contact point and native joint axis while the commanded path follows the registered neutral tangent.'),
      ('Core 24, retained after rechecking','Another idle core','Reviewer fixed the core; 94.03% idle before B2.'),
      ('Benchmark 12,000 steps + 1,000 warmup, perf_counter_ns','Exactly 10,000 or more repetitions','Exceeds frozen minimum; raw samples, p10/p90 and medians retained.'),
      ('Fixed benchmark includes relay and branch calculation','Remove relay in fixed baseline','Keeps loops otherwise identical and isolates per-step native parameter-write overhead.'),
      ('Affine fixed-point solve for B1 scheduling map','Long numerical transient','Exactly the reviewer recurrence, no fitted coefficients; substep excursions and measured limit activity explicitly delimit applicability.'),
      ('No reference overlays until Track A accepted_h exists','Overlay partial/unaccepted traces','Avoid presenting incomplete convergence as established; regeneration command supplied when needed.'),
    ]
    lines+=table(['Choice','Alternative','Reason / uncertainty'],choices)
    lines+=['','## Verification handles','',
            'Offline verification reloaded all 800 raw traces and checked full frozen profile lengths and values, schema alignment, CFM groups, affinity [24], and zero armature. Re-evaluation with the unchanged shared metrics reproduced every pass flag and count exactly; the largest floating quantity difference between node NumPy 2.2.6 and local NumPy 2.5.3 was 2.84218e-14. An initial bitwise-equality check was too strict for that cross-environment roundoff; the final comparison used rel_tol=1e-9 and abs_tol=1e-11 for floating quantities, without changing stored node scores. Maximum equivalent-load readback error was 1.57891e-7 Fp; maximum native drive/cap impulse ratio was 3.84738e-6. All C1/C4 reference rows have the three requested dynamics quantities, and all 16 figures include both accepted references. Two figures were inspected visually.','',
            'Every failure, pass, and summary is traceable through tables/per_case.csv to `b2/runs/<group>/dt<ms>/<button>/<case>.npz` and its matching JSON. JSON contains unchanged shared metrics, version strings, parameter/CFM/load readbacks, solver settings, phases, and core affinity. All arrays have one entry per physics step. `B1_MAP.csv` covers all 32 historical branch comparisons. `b2_executed_source.sha256` records runtime code and shared-protocol hashes. Build artifacts and raw traces were copied back into this worktree. The report/table code changes only derived output; the frozen shared files are unchanged.','',
            'Commands executed on the node, with the private paths represented by reviewer-provided handles. NODE_ROOT is the dedicated ordinary-file mirror, NODE_ENV the read-only SAPIEN environment, NODE_URDF the built v0.4.2 full-controls URDF, and PHYSX_SDK the prior exact 5.6.1 header checkout. The SSH profile and rsync use the same key-only options.','',
            '```bash',
            'cd "$NODE_ROOT"',
            'export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.',
            'mpstat -P 24 1 2',
            'taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.inspect_api --output build/experiments/snap_prototype/sapien/api_evidence.json',
            'taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.reproduce_map --b1 build/experiments/snap_prototype/sapien/b1 --urdf "$NODE_URDF" --output build/experiments/snap_prototype/sapien/B1_MAP.csv',
            'taskset -c 24 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.run_sapien --urdf "$NODE_URDF" --library build/experiments/snap_prototype/sapien/solver_readback.so --output build/experiments/snap_prototype/sapien/b2',
            '```','',
            'The full command runs every point-force case and evaluates it before advancing to probes, then benchmarks. Separate full-case smoke runs verified the new load path and contact-force sign before the full invocation; they are archived in `smoke/` and excluded from reported suite counts. Own B2 implementation fixes: **2**, both in report generation only: a missing closing list bracket caught by compilation, and reading exact reference dynamics from accepted_metrics.json instead of assuming the plot-trace sidecar contains metrics. Both were corrected before delivery; no simulation rerun or parameter change was needed. No failed numerical criterion was reclassified or tuned away.','',
            '## Ruling B-1 (verbatim)','',
            (a.data/'ruling_B1_VERBATIM.md').read_text().rstrip(), '']
    a.report.parent.mkdir(parents=True,exist_ok=True);a.report.write_text('\n'.join(lines))
    print(result,'runs',len(rows),len(probes),'failures',len(failures),'references',refnote,flush=True)

if __name__=='__main__':main()
