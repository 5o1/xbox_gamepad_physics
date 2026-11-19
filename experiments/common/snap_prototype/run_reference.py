"""Complete point-force convergence study, then accepted-h references and probes.

Run: $PY -B -m experiments.common.snap_prototype.run_reference
No case is shortened. One process, all full-resolution calculations. Stored
traces are decimated to at most 2 kHz for plots; recompute_cell regenerates them.
"""
import csv
import gc
import json
from pathlib import Path
import time
import numpy as np
from .protocol import BUTTONS,CASES,PROBE_CASES,button,load
from .metrics import evaluate
from .reference import OUT,simulate,save_trace

STEPS=load()['reference_convergence_gate']['steps_s']
BACKENDS=('continuous_reference','reduced_reference')

def compare(coarse,fine,mc,mf,b,h):
    # Post-step state alignment: include every fine sample, interpolate coarse
    # positions only between its neighboring stored full-resolution endpoints.
    qc,qf=coarse['q'],fine['q']
    exact=np.max(np.abs(qc-qf[1::2]))
    mid=np.max(np.abs(.5*(np.r_[0.,qc[:-1]]+qc)-qf[::2]))
    dq=float(max(exact,mid)/b.T)
    switches=[]
    for tr,dt in ((coarse,h),(fine,h/2)):
        ix=np.flatnonzero(np.diff(np.r_[0,tr['z']]))
        switches.append(tr['t'][ix])
    switch_delta=float(np.max(np.abs(switches[0]-switches[1]),initial=0)) if len(switches[0])==len(switches[1]) else None
    quantities={}
    for key in ('snap_duration_ms','impact_impulse','rebound_velocity'):
        a,c=mc['report_only'][key],mf['report_only'][key]
        scale=.001 if key=='snap_duration_ms' else 1.
        if a is None or c is None:
            quantities[key]={'coarse':a,'fine':c,'delta_si':None,'relative':None,'pass':a is None and c is None}
        else:
            delta=abs(a-c)*scale;denom=abs(c)*scale
            quantities[key]={'coarse':a,'fine':c,'delta_si':delta,'relative':delta/denom if denom else None,'pass':delta<=1e-6 or delta<=.02*denom}
    k1diff=0.
    if mc['K1']['applicable']:
        for label in ('H','L'):
            a,c=mc['K1']['windows'][label]['rms'],mf['K1']['windows'][label]['rms']
            k1diff=max(k1diff,abs(a-c)/b.Fp if a is not None and c is not None else float('inf'))
    return dict(max_dq_over_T=dq,switch_delta_s=switch_delta,dynamics=quantities,K1_rms_delta_over_Fp=k1diff,
                **{'pass':dq<=.002 and switch_delta is not None and switch_delta<=20e-6+1e-12 and all(x['pass'] for x in quantities.values()) and k1diff<=.001})

def write_json(path,obj):
    Path(path).write_text(json.dumps(obj,indent=2))

def point_case(task):
    backend,name,case=task;b=button(name);prev=pm=None;metrics=[];comparisons=[]
    for h in STEPS+[STEPS[-1]/2]:
        tr,meta=simulate(b,case,h,backend)
        m=evaluate(tr,b,case,h,meta)
        path=OUT/backend/f'h{h:.8g}'/name/f'{case}.npz'
        save_trace(path,tr,meta,max(1,round(.0005/h)))
        metrics.append(dict(backend=backend,button=name,case_id=case,h=h,metrics=m,
                            trace=str(path.relative_to(OUT.parent.parent.parent.parent))))
        if prev is not None:
            comparisons.append(dict(backend=backend,button=name,case_id=case,h=2*h,**compare(prev,tr,pm,m,b,2*h)))
        prev={k:tr[k].copy() for k in ('q','z','t')};pm=m
        del tr;gc.collect()
    return task,metrics,comparisons


def finish_probes(accepted,selected):
    for backend in BACKENDS:
        for name in BUTTONS:
            b=button(name)
            for case in PROBE_CASES:
                tr,meta=simulate(b,case,accepted,backend)
                # Full-resolution verification of the corrected moving constraint.
                command=tr['probe_s'];end_command=np.r_[command[1:],command[-1]]
                violation=float(np.max(np.maximum(0.,end_command)-tr['q']))
                bounds=float(max(0.,-np.min(tr['q']),np.max(tr['q'])-b.T))
                if violation>1e-9*b.T or bounds>1e-9*b.T:
                    raise RuntimeError(f'Probe constraint implementation failure: {name} {case}: {violation/b.T}, {bounds/b.T}')
                meta['probe_constraint_validation']=dict(max_violation_over_T=violation/b.T,max_stop_violation_over_T=bounds/b.T)
                m=evaluate(tr,b,case,accepted,meta)
                path=OUT/backend/f'h{accepted:.8g}'/name/f'{case}.npz'
                save_trace(path,tr,meta,max(1,round(.0005/accepted)))
                selected.append(dict(backend=backend,button=name,case_id=case,h=accepted,metrics=m,trace=str(path.relative_to(OUT.parent.parent.parent.parent))))
                print('probe',backend,name,case,flush=True)
    return selected


def main():
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('--refresh-probes',action='store_true');args=ap.parse_args()
    if args.refresh_probes:
        accepted=json.loads((OUT/'convergence_summary.json').read_text())['accepted_h']
        if accepted is None:raise RuntimeError('Critical reference convergence failed')
        selected=[r for r in json.loads((OUT/'accepted_metrics.json').read_text()) if not r['case_id'].startswith('C5')]
        selected=finish_probes(accepted,selected)
        write_json(OUT/'accepted_metrics.json',selected)
        return 0
    from concurrent.futures import ProcessPoolExecutor
    from .reference import kernel
    OUT.mkdir(parents=True,exist_ok=True);kernel()
    convergence=[];all_metrics=[];start=time.perf_counter()
    tasks=[(backend,name,case) for backend in BACKENDS for name in BUTTONS for case in CASES]
    # Two workers bound memory on the 13 GiB shared WSL machine; never >8.
    with ProcessPoolExecutor(max_workers=2) as pool:
        for task,metrics,comparisons in pool.map(point_case,tasks):
            all_metrics.extend(metrics);convergence.extend(comparisons)
            print(*task,'done',round(time.perf_counter()-start,1),flush=True)
            write_json(OUT/'convergence.json',convergence)
            write_json(OUT/'all_point_metrics.json',all_metrics)
    summary=[]
    for h in STEPS:
        rows=[x for x in convergence if abs(x['h']-h)<1e-14]
        dynamics={}
        for key in ('snap_duration_ms','impact_impulse','rebound_velocity'):
            values=[r['dynamics'][key] for r in rows]
            dynamics['max_'+key+'_delta_si']=max((v['delta_si'] for v in values if v['delta_si'] is not None),default=0.)
            dynamics['max_'+key+'_relative']=max((v['relative'] for v in values if v['relative'] is not None),default=0.)
        summary.append(dict(h=h,n_comparisons=len(rows),failed=sum(not r['pass'] for r in rows),max_dq_over_T=max(r['max_dq_over_T'] for r in rows),max_switch_delta_s=max((r['switch_delta_s'] or 0) for r in rows),max_K1_delta_over_Fp=max(r['K1_rms_delta_over_Fp'] for r in rows),**dynamics,**{'pass':all(r['pass'] for r in rows)}))
    accepted=next((r['h'] for r in summary if r['pass']),None)
    write_json(OUT/'convergence_summary.json',dict(accepted_h=accepted,table=summary))
    with (OUT/'convergence_summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=summary[0]);w.writeheader();w.writerows(summary)
    if accepted is None:
        print('CRITICAL: convergence gate failed; stop before MuJoCo/probes',flush=True)
        return 2
    selected=[r for r in all_metrics if abs(r['h']-accepted)<1e-14]
    selected=finish_probes(accepted,selected)
    write_json(OUT/'accepted_metrics.json',selected)
    print('ACCEPTED',accepted,'elapsed',time.perf_counter()-start,flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())
