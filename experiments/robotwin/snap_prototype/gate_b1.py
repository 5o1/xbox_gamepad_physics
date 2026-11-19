"""B1 expressibility gate, independent of the not-yet-merged shared Python module."""
import argparse
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .model import Adapter, Model, read_inertial
from .snap_drive import SnapDrive
from experiments.common.snap_prototype.protocol import Relay


def save_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def temporary_button(name, urdf):
    """Only for B1. All input scalars and thresholds derive from frozen JSON."""
    path = Path('experiments/common/snap_prototype/protocol.json')
    protocol = json.loads(path.read_text())
    b = protocol['buttons'][name]
    positions = protocol['curves']['placeholder_positions_u']
    btn = SimpleNamespace(name=name, joint=b['joint'].split(' (')[0], kind=b['type'],
                          T=b['T'], damping=b['damping'], Fp=b['Fp'], lever_m=.01 if name=='Dpad_up' else None,
                          q_p=positions['u_p_peak']*b['T'], q_r=positions['u_r_release']*b['T'])
    inertia = read_inertial(urdf, btn)
    btn.inertia = inertia['effective_inertia'] if btn.kind=='revolute' else inertia['mass']
    return btn


def temporary_branch(btn, z):
    if z == 0:
        k = btn.Fp*.70/(.45*btn.T)
        return k, -.30*btn.Fp/k
    k = btn.Fp*(.15/.35)/btn.T
    return k, .65*btn.T-.50*btn.Fp/k


def lifetime_control(btn, dt, adapter, urdf):
    m = Model(btn, dt, 'cfm0', urdf, adapter)
    # No drive, interior position, two untouched steps: distinguish persistent qf
    # from a force buffer cleared by scene.step(), and verify its actual response.
    m.art.set_qpos([.5*btn.T])
    m.joint.set_drive_properties(0,0,force_limit=1e6,mode='force')
    load = .001*btn.Fp
    m.art.set_qf([load])
    values = []
    for _ in range(2):
        before = float(m.art.get_qf()[0])
        m.scene.step()
        values.append(dict(qf_before=before,qf_after=float(m.art.get_qf()[0]),v=float(m.art.get_qvel()[0])))
    result = dict(button=btn.name,dt=dt,load=load,steps=values,
                  expected_delta_v=load*dt/btn.inertia,
                  measured_delta_v=[values[0]['v'],values[1]['v']-values[0]['v']])
    m.close()
    return result


def gate(urdf, library, output):
    output.mkdir(parents=True, exist_ok=True)
    adapter = Adapter(library)
    records, lifetime = [], []
    for name in ('A','Guide','LB','Dpad_up'):
        btn = temporary_button(name, urdf)
        for dt in (.001,.004):
            lifetime.append(lifetime_control(btn,dt,adapter,urdf))
            for group in ('main','cfm0'):
                for branch, factor in ((0,.6),(1,.55)):
                    m = Model(btn,dt,group,urdf,adapter)
                    drive = SnapDrive(m,temporary_branch,Relay(btn))
                    loads = np.r_[np.full(round(1/dt),2*btn.Fp),np.full(round(2/dt),factor*btn.Fp)] if branch else np.full(round(2/dt),factor*btn.Fp)
                    trace = {key:[] for key in ('t','P_cmd','P_meas','q','v','z','qf_after','drive_force','limit_impulse','cfm_scale','drive_cap_fraction')}
                    for n, load in enumerate(loads):
                        r = drive.step(float(load))
                        trace['t'].append(n*dt)
                        trace['P_cmd'].append(load)
                        for key in r:
                            trace[key].append(r[key])
                    trace = {k:np.asarray(v) for k,v in trace.items()}
                    k,target = temporary_branch(btn,branch)
                    expected = target+factor*btn.Fp/k
                    tail = round(.25/dt)
                    max_error = float(np.max(np.abs(trace['q'][-tail:]-expected))/btn.T)
                    state_ok = bool(np.all(trace['z'][-tail:]==branch))
                    stem = Path(f'dt{round(dt*1000)}')/group/name/('H' if branch==0 else 'L')
                    np.savez_compressed(output/stem.with_suffix('.npz') if (output/stem).parent.exists() else _mkdir(output/stem).with_suffix('.npz'), **trace)
                    meta = m.metadata()
                    meta.update(case_id=f'B1_{stem.name}',drive_readback_by_state=drive.readback,
                                affinity=sorted(os.sched_getaffinity(0)),expected_q=expected,
                                expected_q_over_T=expected/btn.T,tail_mean_q_over_T=float(np.mean(trace['q'][-tail:])/btn.T),
                                max_tail_error_percent_T=100*max_error,state_ok=state_ok,
                                max_drive_cap_fraction=float(np.max(trace['drive_cap_fraction'])),
                                pass_gate=bool(max_error<=.01 and state_ok),raw_trace=str(stem.with_suffix('.npz')))
                    save_json((output/stem).with_suffix('.json'),meta)
                    records.append(meta)
                    print(f'{dt:g} {group:4s} {name:7s} {stem.name} expected={expected/btn.T:.7f} measured={meta["tail_mean_q_over_T"]:.7f} error={100*max_error:.5f}%T pass={meta["pass_gate"]}',flush=True)
                    m.close()
    per_group = {g:all(r['pass_gate'] for r in records if r['group']==g) for g in ('main','cfm0')}
    summary = dict(critical_gate_pass=any(per_group.values()),per_group=per_group,records=records,lifetime=lifetime,
                   protocol_sha256=hashlib.sha256(Path('experiments/common/snap_prototype/protocol.json').read_bytes()).hexdigest(),
                   adapter_sha256=hashlib.sha256(Path(library).read_bytes()).hexdigest())
    save_json(output/'summary.json',summary)
    return summary


def _mkdir(path):
    path.parent.mkdir(parents=True,exist_ok=True)
    return path


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--library',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    result=gate(a.urdf,a.library,a.output)
    raise SystemExit(0 if result['critical_gate_pass'] else 2)
