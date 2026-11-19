"""Append Ruling A-1 and report-only click_limit results; preserve main artifacts."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from experiments.common.snap_prototype.make_report import cell,engine_summary,fmt,table
from experiments.common.snap_prototype.plots import compare
from experiments.common.snap_prototype.protocol import BUTTONS,button
from .click_limit import LABEL

ROOT=Path(__file__).resolve().parents[3]
BASE=ROOT/'build/experiments/snap_prototype'
OUT=BASE/'mujoco/click_limit'
MARKER='\n## Post-registration diagnostic: click_limit\n'


def write_csv(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def verify_preserved(report_prefix):
    records=json.loads((OUT/'registered_baseline.json').read_text())
    for filename,record in records.items():
        data=report_prefix.encode() if filename=='build/experiments/snap_prototype/trackA_REPORT.md' else (ROOT/filename).read_bytes()
        if hashlib.sha256(data).hexdigest()!=record['sha256']:
            raise ValueError('Registered artifact changed: '+filename)
    return len(records)


def main():
    rows=json.loads((OUT/'metrics.json').read_text())
    refs=json.loads((BASE/'reference/accepted_metrics.json').read_text())
    main_rows=json.loads((BASE/'mujoco/metrics.json').read_text())
    report=BASE/'trackA_REPORT.md';prefix=report.read_text().split(MARKER)[0]
    preserved=verify_preserved(prefix)
    failures=[]
    for row in rows:
        for criterion in (f'K{i}' for i in range(1,7)):
            k=row['metrics'][criterion]
            if k['pass'] is False:
                failures.append(dict(button=row['button'],dt=row['dt'],case_id=row['case_id'],criterion=criterion,value=k,trace=row['trace']))
    flat=[];dynamics=[];settings=[]
    for r in rows:
        trpath=ROOT/r['trace'];meta=json.loads(trpath.with_suffix('.json').read_text())
        flat.append(dict(button=r['button'],dt=r['dt'],case_id=r['case_id'],trace=r['trace'],**{f'K{i}':cell(r['metrics'][f'K{i}']) for i in range(1,7)},report_only=json.dumps(r['metrics']['report_only'])))
        if not any(x['button']==r['button'] and x['dt']==r['dt'] for x in settings):
            settings.append(dict(button=r['button'],dt=r['dt'],**meta['solver_settings'],**meta['diagnostic']))
        for backend in ('continuous_reference','reduced_reference'):
            ref=next(x for x in refs if x['backend']==backend and x['button']==r['button'] and x['case_id']==r['case_id'])
            row=dict(button=r['button'],dt=r['dt'],case_id=r['case_id'],reference=backend,engine_trace=r['trace'],reference_trace=ref['trace'])
            for key in ('snap_duration_ms','impact_impulse','rebound_velocity'):
                a,b=r['metrics']['report_only'][key],ref['metrics']['report_only'][key]
                row[key]=a;row[key+'_reference']=b;row[key+'_delta']=None if a is None or b is None else a-b
            dynamics.append(row)
    write_csv(OUT/'tables.csv',flat);write_csv(OUT/'dynamics.csv',dynamics)
    if failures:write_csv(OUT/'failures.csv',[{**r,'value':json.dumps(r['value'])} for r in failures])
    else:(OUT/'failures.csv').write_text('button,dt,case_id,criterion,value,trace\n')
    (OUT/'tables.json').write_text(json.dumps(dict(group='click_limit',label=LABEL,rows=rows,failures=failures,settings=settings),indent=2))
    images=[]
    for name in BUTTONS:
        for case in ('C1_ramp','C4_tap'):
            traces={}
            for backend in ('continuous_reference','reduced_reference'):
                row=next(r for r in refs if r['backend']==backend and r['button']==name and r['case_id']==case)
                traces[backend]=dict(np.load(ROOT/row['trace']))
            for suite,label in ((main_rows,'Registered'),(rows,'click_limit')):
                for dt in (.001,.004):
                    row=next(r for r in suite if r['button']==name and r['case_id']==case and r['dt']==dt)
                    traces[f'{label} {dt*1000:g} ms']=dict(np.load(ROOT/row['trace']))
            path=BASE/'mujoco/plots'/f'{name}_{case}_click_limit.png'
            compare(traces,button(name),path,f'{name} {case}: post-registration click_limit')
            images.append(path)
    counts={f'K{i}':sum(r['criterion']==f'K{i}' for r in failures) for i in range(1,7)}
    lines=[MARKER.strip(),'','**Report-only: '+LABEL+'.**',
           'The registered MuJoCo verdict remains **NO_GO (K5)**. All original report content, registered tables, reference data, traces and eight plots are preserved. This diagnostic does not amend registration or approve this limit policy for these buttons or timesteps.','',
           f'Completed {len(rows)} runs: 184 point-force cases, evaluated before 32 probe cases. Per-criterion failures: '+str(counts)+'.','']
    if failures:
        lines+=[table(['Button','dt (ms)','Case','Criterion','Measured values'],[[r['button'],r['dt']*1000,r['case_id'],r['criterion'],json.dumps(r['value'],separators=(',',':'))] for r in failures])]
    lines+=['### Reviewer ruling, verbatim','', '```text',Path(__file__).with_name('RULING_A_1.md').read_text().rstrip('\n'),'```','',
            '### Implementation and policy readback','',
            'The existing builder (src/xbox_gamepad_physics/mujoco/builder.py:198–205) writes solreflimit, solimplimit and margin to the joint. The diagnostic uses that native mechanism. It does not shift range [0,T], joint ref=0, spring reference, cap geometry or load coordinate. Positive margin shifts the active native limit reference inward; applying an additional manual range/reference shift would double it.',
            '', 'Pinned fork source: [joint margin and limit instantiation, engine_core_constraint.c:1197–1228](https://github.com/5o1/mujoco/blob/ac1bfe32700667d98b0eea412900beef5d98cbc2/src/engine/engine_core_constraint.c#L1197-L1228) reads the hinge/slide raw coordinate and activates when distance<margin. [Constraint reference, lines 3189–3196](https://github.com/5o1/mujoco/blob/ac1bfe32700667d98b0eea412900beef5d98cbc2/src/engine/engine_core_constraint.c#L3189-L3196) uses position−margin. Thus the upper reference is T−margin and the lower is +margin, with unchanged nominal range.',
            '', 'Read from CLICK_LIMIT_RESPONSE: policy_id=mujoco-click-stop-margin10nm-20261107-approved; solreflimit=[1e-6 s,5]; solimplimit=[0.9999,0.9999,0.001,0.5,2]. Existing global settings remain discrete, Newton, 100 iterations, tolerance=1e-8, refsafe disabled (disableflags=4096), diagexact disabled (enableflags=0), gravity=[0,0,0], zero armature. Registered timestep is 0.001/0.004 s. No spring, relay, damping, contact, load-profile or metric change. This policy was approved for stick clicks at 0.0005 s, not this diagnostic scope.',
            '',table(['Button','dt (ms)','Margin (native coordinate)','Physical margin (m)','Inertia (kg or kg m²)','Damping (generalized SI)'],[[s['button'],s['dt']*1000,fmt(s['native_margin'])+' '+s['native_margin_unit'],fmt(s['margin_at_load_point_m']),fmt(s['inertia']),fmt(s['damping'])] for s in settings]),
            'The solimp width is copied numerically exactly as ruled: 0.001 in native joint coordinates (m for slides, rad for hinge). Because d0=dw=0.9999, impedance is constant and this width does not define an impedance transition. All geom contact parameters remain exactly those recorded for MuJoCo_main. Every trace has a full settings/units sidecar and generated XML.',
            '', '### Point-force criteria','',
            table(['dt (ms)','Button','K1 H/L RMS %Fp','K2 max N_cross / Rest','K3 P/Fr; hold 2s /10s','K4 counts / expected','K5 max overtravel %T / rebounds','K6 finite / max growth ratio / max residual %FpT'],[engine_summary(rows,n,dt) for dt in (.001,.004) for n in BUTTONS]),
            '### Observed limit activation','',
            'Existing C1 traces show transient crossings before the native bottom-limit row acts. A at 1 ms: step 1502 starts at q/T=0.4503978921, ends at 1.0755027621, and logs zero limit impulse; the next step logs 0.0005538742892 N s. Guide at 4 ms: step 377 starts at 0.4516975604, ends at 1.7515223894, with zero limit impulse; the next step logs 0.001345129160 N s. These are measurements from the completed diagnostic, consistent with the source activation rule on the step-start coordinate. They do not isolate each limit-policy parameter or every remaining source of overtravel.', '',
            '### Probe criteria','',table(['Button','dt (ms)','Case','K1','K5','K6'],[[r['button'],r['dt']*1000,r['case_id']]+[cell(r['metrics'][k]) for k in ('K1','K5','K6')] for r in rows if r['case_id'].startswith('C5')]),
            '### Dynamics versus both references','', '[dynamics.csv](mujoco/click_limit/dynamics.csv) contains each diagnostic snap duration, impact impulse and rebound velocity, both reference values, differences, and source trace paths. C3r switch counts remain report-only. No new dynamics criterion is introduced.','',
            '### Comparison plots','']
    lines += [f'![{p.stem}]({p.relative_to(BASE)})' for p in images]
    lines += ['','### Choices and scope','',
              '- Reviewer-confirmed dimensional conversion: the policy margin is a length. MuJoCo reads hinge margins in radians, so Dpad_up uses 1e-8 m / 0.01 m = **1e-6 rad**, preserving the physical 10 nm. Prismatic margins stay **1e-8 m**. A literal 1e-8 rad would represent only 0.1 nm at this lever and was not used.',
              '- The three joint-limit attributes form the single changed policy bundle. This isolates that bundle from the registered main group; it does not distinguish the individual effects of solref, solimp and margin. No additional parameter sweep or tuning was performed.',
              '- The diagnostic reuses the registered runner, native spring expression, load/probe profiles, full-resolution logging, unchanged evaluator and plotting helper. Both references remain at accepted h=1.25 µs. No new overhead measurement or reference run was requested or performed.',
              '', '### Regeneration and verification','',
              '```bash\nOPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 $PY -B experiments/mujoco/snap_prototype/run_mujoco.py --group click_limit --dpad-margin-rad 1e-6\nMPLCONFIGDIR=$REPO/build/experiments/snap_prototype/mujoco/click_limit/mpl_cache $PY -B -m experiments.mujoco.snap_prototype.report_click_limit\n$PY -B experiments/common/snap_prototype/recompute_cell.py <diagnostic-trace.npz> <case> <button> <dt>\n```',
              '', '[Diagnostic JSON](mujoco/click_limit/tables.json), [all-case CSV](mujoco/click_limit/tables.csv), [failure CSV](mujoco/click_limit/failures.csv), and [dynamics CSV](mujoco/click_limit/dynamics.csv) retain raw-trace paths for every row. All traces are full resolution. All 216 rows were recomputed from NPZ/sidecars with the unchanged evaluator and matched exactly. All 216 generated XMLs differ from their registered counterparts only in solreflimit, solimplimit and margin; step times, commanded loads and probe trajectories match exactly. Detailed audit: [verification.json](mujoco/click_limit/verification.json). Run log: [run.log](mujoco/click_limit/run.log).',
              '',f'Before appending this section, {preserved} pre-existing files were checked against their baseline SHA256 values; the original report prefix is checked separately in the same audit. The frozen evaluator and protocol are unchanged.']
    report.write_text(prefix+'\n'+'\n'.join(lines)+'\n')
    print(json.dumps(dict(runs=len(rows),failures=counts,preserved_files=preserved,plots=len(images))))

if __name__=='__main__':main()
