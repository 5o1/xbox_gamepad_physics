"""Ruling B-1 no-limit scheduling map, tabulated against existing B1 traces."""
import argparse
import csv
from pathlib import Path
import numpy as np
from experiments.common.snap_prototype import protocol


def frame(x,btn,z,P,h,N):
    q,v=x;k,star=protocol.branch_linear(btn,z);ds=h/N
    v+=P*h/btn.inertia
    positions=[q]
    for _ in range(N):
        v=(btn.inertia*v-ds*k*(q-star))/(btn.inertia+ds*btn.damping+ds*ds*k)
        q+=v*ds;positions.append(q)
    return np.array([q,v]),positions


def fixed_point(btn,z,P,h,N):
    base,_=frame(np.zeros(2),btn,z,P,h,N)
    matrix=np.column_stack([frame(np.eye(2)[i],btn,z,P,h,N)[0]-base for i in range(2)])
    state=np.linalg.solve(np.eye(2)-matrix,base)
    _,trajectory=frame(state,btn,z,P,h,N)
    return state,trajectory


def main():
    p=argparse.ArgumentParser();p.add_argument('--b1',type=Path,required=True);p.add_argument('--urdf',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    rows=[]
    for dt in (.001,.004):
        for name in protocol.BUTTONS:
            btn=protocol.button(name,a.urdf)
            for z,label,factor in ((0,'H',.6),(1,'L',.55)):
                state,trajectory=fixed_point(btn,z,factor*btn.Fp,dt,10 if dt==.001 else 64)
                for group in ('main','cfm0'):
                    rel=Path(f'dt{round(dt*1000)}')/group/name/f'{label}.npz'
                    tr=np.load(a.b1/rel);tail=round(.25/dt)
                    mean=float(np.mean(tr['q'][-tail:])/btn.T)
                    impulse=float(np.max(np.abs(tr['limit_impulse'][-tail:])))
                    state_ok=bool(np.all(tr['z'][-tail:]==z))
                    within=min(trajectory)>=0 and max(trajectory)<=btn.T
                    applicable=bool(within and impulse==0.0 and state_ok)
                    err=abs(mean-state[0]/btn.T)
                    rows.append(dict(dt_ms=round(dt*1000),button=name,branch=label,group=group,map_q_over_T=state[0]/btn.T,
                                     measured_q_over_T=mean,absolute_delta_over_T=err,map_v=state[1],
                                     map_substep_q_min_over_T=min(trajectory)/btn.T,map_substep_q_max_over_T=max(trajectory)/btn.T,
                                     measured_tail_max_limit_impulse=impulse,measured_state_ok=state_ok,mid_travel_comparison=applicable,
                                     delta_exceeds_1e4=bool(applicable and err>1e-4),raw_trace=str(rel)))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('mid-travel >1e-4 T discrepancies:',sum(r['delta_exceeds_1e4'] for r in rows),flush=True)

if __name__=='__main__':main()
