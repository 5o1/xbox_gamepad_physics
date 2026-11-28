"""Full frozen profiles; CPU TGS only. Diagnostic target loading is report-only."""
import argparse
import gc
import hashlib
import json
import os
from pathlib import Path
import time
import numpy as np
from experiments.common.snap_prototype import protocol, metrics
from .model import Adapter, Model
from .snap_drive import SnapDrive

GROUPS=('main','cfm0','implicit_load','implicit_load_cfm0')
ADDED='added after registration, 2026-11-19, after the B1 finding'


def save_json(path, data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')


def run_case(urdf,adapter,output,group,dt,name,case):
    btn=protocol.button(name,urdf)
    probe=case.startswith('C5')
    if probe and group.startswith('implicit_load'):
        raise ValueError('Implicit-load diagnostic is inapplicable to contact probes')
    profile=protocol.probe_profile(case,btn,dt) if probe else protocol.load_profile(case,btn,dt)
    model=Model(btn,dt,group,urdf,adapter)
    drive=SnapDrive(model,protocol.branch_linear,protocol.Relay(btn))
    if probe:model.create_probe(profile.radius_m)
    keys=('t','P_cmd','P_meas','q','v','z','qf_after','drive_force','limit_impulse','cfm_scale','drive_cap_fraction')
    trace={k:np.empty(profile.n_steps,dtype=np.int8 if k=='z' else float) for k in keys}
    trace['t'][:]=profile.t
    trace['P_cmd'][:]=0.0 if probe else profile.P
    if probe:trace['probe_s']=np.asarray(profile.s).copy()
    started=time.perf_counter()
    for n in range(profile.n_steps):
        result=drive.step(float(trace['P_cmd'][n]),float(profile.s[n]) if probe else None)
        for key,value in result.items():trace[key][n]=value
    elapsed=time.perf_counter()-started
    stem=Path('runs')/group/f'dt{round(dt*1000)}'/name/case
    (output/stem).parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed((output/stem).with_suffix('.npz'),**trace)
    meta=model.metadata()
    meta.update(case_id=case,z0=0,affinity=sorted(os.sched_getaffinity(0)),wall_seconds=elapsed,
                wall_us_per_step_including_logging=elapsed/profile.n_steps*1e6,
                drive_readback_by_state=drive.readback,phases=profile.phases,
                protocol_sha256=hashlib.sha256(Path(protocol.__file__).with_suffix('.json').read_bytes()).hexdigest(),
                diagnostic_registration=ADDED if group.startswith('implicit_load') else 'registered',
                raw_trace=str(stem.with_suffix('.npz')),max_drive_cap_fraction=float(trace['drive_cap_fraction'].max()),
                max_command_readback_error=float(np.max(np.abs(trace['P_cmd']-trace['P_meas']))) if not probe else None)
    if group.startswith('implicit_load'):
        meta['load_application']='qf=0; target=q_z_star+P/k_z; P_meas is equivalent generalized load from read-back stiffness*(read-back target-q_z_star), not an external user load path'
        meta['max_external_qf']=float(np.max(np.abs(trace['qf_after'])))
    if probe:
        meta['load_application']='native kinematic sphere contact; P_cmd=0 (no point force); P_meas=sum native impulses on button / dt projected on press axis or torque about native revolute axis'
        meta['probe_radius_m']=profile.radius_m
        meta['gap0_generalized']=profile.gap0
        meta['probe_contact_samples']=int(np.count_nonzero(trace['P_meas']))
        meta['probe_max_generalized_load']=float(np.max(trace['P_meas']))
        meta['probe_min_generalized_load']=float(np.min(trace['P_meas']))
    score=metrics.evaluate(trace,btn,case,dt,meta)
    meta['metrics']=score
    save_json((output/stem).with_suffix('.json'),meta)
    model.close();del model,trace;gc.collect()
    print(f'{group} {dt:g} {name} {case} pass={score["pass"]} elapsed={elapsed:.2f}s',flush=True)
    return dict(group=group,dt=dt,button=name,case_id=case,raw_trace=str(stem.with_suffix('.npz')),metrics=score)


def benchmark(urdf,adapter,output,steps=12000):
    """Time the update only; each timed update is followed by an untimed physics step.

    Fixed baseline reads q, updates relay, reuses fixed drive params, and applies
    the same load. Therefore their paired difference isolates per-step gain/target
    writes. Both timings exclude trace collection and scene.step().
    """
    result=[]
    for name in protocol.BUTTONS:
        btn=protocol.button(name,urdf)
        for dt in (.001,.004):
            for group in GROUPS:
                data={}
                for fixed in (True,False):
                    m=Model(btn,dt,group,urdf,adapter)
                    d=SnapDrive(m,protocol.branch_linear,protocol.Relay(btn))
                    k,target=protocol.branch_linear(btn,0)
                    load=.6*btn.Fp
                    m.set_drive(k,target+load/k if group.startswith('implicit_load') else target)
                    for _ in range(1000):d.update(load,fixed=fixed);m.scene.step()
                    samples=np.empty(steps)
                    for n in range(steps):
                        t0=time.perf_counter_ns();d.update(load,fixed=fixed);samples[n]=(time.perf_counter_ns()-t0)/1000
                        m.scene.step()
                    label='fixed' if fixed else 'snap'
                    data[label]=dict(median_us=float(np.median(samples)),p10_us=float(np.quantile(samples,.1)),p90_us=float(np.quantile(samples,.9)))
                    dest=output/'benchmark'/group/f'dt{round(dt*1000)}'/name
                    dest.mkdir(parents=True,exist_ok=True);np.save(dest/f'{label}_us.npy',samples)
                    m.close();del m;gc.collect()
                data.update(button=name,dt=dt,group=group,n_steps=steps,warmup_steps=1000,affinity=sorted(os.sched_getaffinity(0)),
                            additional_us=data['snap']['median_us']-data['fixed']['median_us'],clock='perf_counter_ns',excludes='scene.step and logging')
                result.append(data)
                print('benchmark',group,dt,name,data['additional_us'],flush=True)
    save_json(output/'benchmark.json',result)


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',type=Path,required=True);p.add_argument('--library',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--stage',choices=('all','point','probe','benchmark'),default='all')
    p.add_argument('--groups',nargs='+',choices=GROUPS,default=list(GROUPS));p.add_argument('--buttons',nargs='+',choices=protocol.BUTTONS,default=list(protocol.BUTTONS))
    p.add_argument('--dt',nargs='+',type=float,choices=(.001,.004),default=[.001,.004]);p.add_argument('--cases',nargs='+')
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    adapter=Adapter(a.library)
    for stage in ('point','probe'):
        if a.stage not in ('all',stage):continue
        rows=[]
        cases=protocol.CASES if stage=='point' else protocol.PROBE_CASES
        if a.cases:cases=tuple(c for c in cases if c in a.cases)
        for group in a.groups:
            if stage=='probe' and group.startswith('implicit_load'):continue
            for dt in a.dt:
                for name in a.buttons:
                    for case in cases:
                        rows.append(run_case(a.urdf,adapter,a.output,group,dt,name,case))
                        save_json(a.output/f'{stage}_index.json',rows)
        save_json(a.output/f'{stage}_index.json',rows)
    if a.stage in ('all','benchmark'):benchmark(a.urdf,adapter,a.output)

if __name__=='__main__':main()
