"""Fine fixed-step reference; classical RK4, bisection-located inelastic stops.

The C kernel is compiled locally with gcc -O3 (no fast-math). Probe constraint:
q >= s(t), lambda >= 0; during sustained constant-speed contact,
lambda = I*s_ddot + c*s_dot + F_m/z(s) - P, with s_ddot=0 between
trajectory corners. Contact impulses I*(s_dot-v_minus) are included in the
step-average measured load. Both memories update only at accepted step starts.
"""
from __future__ import annotations
import ctypes
import json
from pathlib import Path
import subprocess
import numpy as np
from .protocol import load_profile, probe_profile

ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'build/experiments/snap_prototype/reference'
LIB=None

def kernel():
    global LIB
    src=Path(__file__).with_name('reference_kernel.c')
    import hashlib
    fingerprint=hashlib.sha256(src.read_bytes()).hexdigest()[:12]
    if LIB is None or getattr(LIB,'_snap_fingerprint',None)!=fingerprint:
        OUT.mkdir(parents=True,exist_ok=True)
        dest=OUT/f'reference_kernel_{fingerprint}.so'
        if not dest.exists() or dest.stat().st_mtime<src.stat().st_mtime:
            subprocess.run(['gcc','-std=gnu11','-O3','-shared','-fPIC',str(src),'-o',str(dest),'-lm'],check=True)
        LIB=ctypes.CDLL(str(dest))
        LIB._snap_fingerprint=fingerprint
        ptr=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        LIB.simulate.argtypes=[ctypes.c_long]+[ctypes.c_double]*5+[ctypes.c_int,ptr,ptr,ctypes.c_int,ptr]
        LIB.simulate.restype=None
    return LIB

def simulate(btn,case_id,dt,backend='continuous_reference'):
    probe=case_id.startswith('C5')
    p=probe_profile(case_id,btn,dt) if probe else load_profile(case_id,btn,dt)
    P=np.zeros(len(p.t)) if probe else p.P
    if probe:
        # Extra endpoint follows the final constant hold.
        S=np.r_[p.s,p.s[-1]]
    else:S=np.zeros(1)
    out=np.empty((len(p.t),5),dtype=float)
    kernel().simulate(len(p.t),dt,btn.inertia,btn.damping,btn.Fp,btn.T,int(backend=='continuous_reference'),P,S,int(probe),out)
    trace=dict(t=p.t,P_cmd=P,P_meas=out[:,3],q=out[:,0],v=out[:,1],z=out[:,2],limit_impulse=out[:,4])
    if probe:trace['probe_s']=p.s
    meta=dict(backend=backend,group='references',dt=dt,button=btn.name,case_id=case_id,q0=0.,v0=0.,z0=0,
              method='classical RK4 between inelastic events; 42 bisections; accepted-step memory; ZOH point load',
              inertia=btn.inertia,damping=btn.damping,gravity=0.,restitution=0.,armature=0.,
              probe_constraint='q>=s(t); lambda=I*s_ddot+c*s_dot+F(s)-P >=0, plus inelastic contact impulses',
              decimation_stride=1)
    return trace,meta

def save_trace(path,trace,meta,stride=1):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    arrays={k:np.asarray(v)[::stride] for k,v in trace.items()}
    np.savez_compressed(path,**arrays)
    saved_meta=dict(meta,decimation_stride=stride,stored_rate_hz=1/(meta['dt']*stride),full_resolution_rate_hz=1/meta['dt'])
    path.with_suffix('.json').write_text(json.dumps(saved_meta,indent=2))
