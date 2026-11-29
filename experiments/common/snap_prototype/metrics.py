"""K1--K6 on raw post-step states, with explicit applicability.

K3 returns the applicable component for each case; suite K3 is the conjunction
of C1 release and C2a/b/c/d hold components. No single trace can certify a suite.
"""
from __future__ import annotations
import numpy as np
from .protocol import branch_force, branch_potential, ref_potential, load_profile, probe_profile, release_fraction


def _criterion(applicable, reason='', **values):
    return dict(applicable=applicable, reason=reason, **values)

def _longest(mask):
    a = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return int(np.max(a[1::2]-a[::2], initial=0))

def _crossings(q, level):
    # A zero sample is not a sign change. Bridge exact zeros before counting.
    signs = np.sign(np.asarray(q)-level)
    signs = signs[signs != 0]
    return int(np.count_nonzero(signs[1:] != signs[:-1]))

def _first(mask):
    a = np.flatnonzero(mask)
    return int(a[0]) if len(a) else None


def evaluate(trace, btn, case_id, dt, meta=None, protocol_version=2):
    if protocol_version not in (1, 2):
        raise ValueError('protocol_version must be 1 or 2')
    meta = meta or {}
    if meta.get('decimation_stride', 1) != 1:
        raise ValueError('Evaluate full-resolution data; decimated plots cannot certify criteria')
    t, q, v, z, P, Pm = (np.asarray(trace[k]) for k in ('t','q','v','z','P_cmd','P_meas'))
    if not len(q):
        raise ValueError('Empty trace')
    if any(len(np.asarray(trace[k])) != len(q) for k in trace):
        raise ValueError('Trace arrays must have one entry per step')
    probe = case_id.startswith('C5')
    reference = meta.get('backend') in ('continuous_reference', 'reduced_reference') or meta.get('reference', False)
    continuous = meta.get('backend') == 'continuous_reference' or meta.get('continuous_reference', False)
    profile = probe_profile(case_id,btn,dt) if probe else load_profile(case_id,btn,dt)
    phases = profile.phases
    result = {'case_id':case_id,'button':btn.name,'dt':dt,'n_samples':len(q),'scope':'per-trace components; combine applicable components over the registered suite'}
    if case_id == 'C1_ramp' or case_id.startswith('C5r'):
        windows = {}
        for label, phase, state, lo, hi in [('H','loading',0,.05*btn.T,btn.q_p-.05*btn.T), ('L','unloading',1,btn.q_r+.05*btn.T,.95*btn.T)]:
            a,b = phases[phase]
            mask = (t>=a)&(t<b)&(z==state)&(q>=lo)&(q<=hi)
            n = int(mask.sum())
            rms = float(np.sqrt(np.mean((Pm[mask]-branch_force(btn,state,q[mask]))**2))) if n else None
            windows[label] = {'n':n,'rms':rms,'rms_pct_Fp':None if rms is None else 100*rms/btn.Fp,'pass':n>=20 and rms is not None and rms<=.05*btn.Fp}
        result['K1'] = _criterion(True, windows=windows, **{'pass':all(w['pass'] for w in windows.values())})
    else:
        result['K1'] = _criterion(False,'Only C1 and C5r', **{'pass':None})
    k2case = case_id in ('C1_ramp','C2b_hold_1.1_from_released','C4_tap') or case_id.startswith('C3p@')
    t0 = _first(P>btn.Fp)
    cross = _first((np.arange(len(q)) >= (t0 if t0 is not None else len(q))) & (q>=btn.q_v))
    n_cross = None if t0 is None or cross is None else cross-t0
    rest = _longest((P>btn.Fp)&(q>btn.q_p)&(q<btn.q_v))
    if k2case and not reference:
        result['K2'] = _criterion(True,N_cross=n_cross,Rest=rest,**{'pass':n_cross is not None and n_cross<=5 and rest<=2})
    else:
        result['K2'] = _criterion(False,'Fine references use physical snap duration, not step counts' if reference else 'Case outside K2', **{'pass':None})
    switches = np.flatnonzero(np.diff(np.r_[meta.get('z0',0),z]))
    presses = switches[z[switches]==1]
    releases = switches[z[switches]==0]
    if case_id == 'C1_ramp':
        press = int(presses[0]) if len(presses) else None
        if reference:
            # Reference definition uses the first raw q < q_r after the press.
            press = _first(q>=btn.q_p)
            release = _first((np.arange(len(q))>(press if press is not None else len(q)))&(q<btn.q_r))
        else:
            release = next((int(i) for i in releases if press is not None and i>press),None)
        value = None if release is None else float(P[release]/(release_fraction(btn)*btn.Fp))
        result['K3'] = _criterion(True,component='release',release_P_over_Fr=value,release_P_over_Fp=None if release is None else float(P[release]/btn.Fp),press_P_over_Fp=None if press is None else float(P[press]/btn.Fp),**{'pass':value is not None and .95<=value<=1.05})
    elif case_id[:3] in ('C2a','C2b','C2c','C2d'):
        a,b = phases['hold']
        start = a
        if case_id.startswith('C2b') and protocol_version == 1:
            start = (t[t0]+5*dt) if t0 is not None else np.inf
        end = a+2
        mask = (t>=start)&(t<end)
        full = (t>=max(start,a))&(t<b)
        # v4: the stable pressed region is [q_r, T] (protocol_v4.json changes.hold_state).
        state = q<btn.q_p if case_id[:3] in ('C2a','C2c') else (q>=btn.q_r if btn.curve is not None else q>btn.q_v)
        ok = bool(mask.any() and np.all(state[mask]))
        result['K3'] = _criterion(True,component='hold',expected=profile.expected['hold_state'],first_2s=ok,full_10s=bool(full.any() and np.all(state[full])),window_start=start,window_end=end,**{'pass':ok})
    else:
        result['K3'] = _criterion(False,'Probe: hysteresis is defined for point-force C1/C2' if probe else 'No K3 component in this case', **{'pass':None})
    counts = {'switches':len(switches),'crossings':_crossings(q,btn.q_m)}
    if 'disturb' in phases:
        a,b=phases['disturb']; mask=(t>=a)&(t<b)
        counts['disturb_switches']=int(np.count_nonzero((t[switches]>=a)&(t[switches]<b)))
        counts['disturb_crossings']=_crossings(q[mask],btn.q_m)
    if case_id.startswith(('C3p@','C3v1@','C3v0@')):
        expected=profile.expected
        result['K4']=_criterion(True,counts=counts,expected=expected,**{'pass':all(counts[k]==e for k,e in expected.items())})
    else:
        result['K4']=_criterion(False,'C3r is report-only' if case_id.startswith('C3r') else 'Only peak/valley point-force disturbance cases',**{'pass':None})
    over=max(0.,float(np.max(q)-btn.T),float(-np.min(q)))
    active = (np.asarray(trace.get('probe_s', profile.s if probe else np.zeros(len(q)))) >= btn.T-1e-12*btn.T) if probe else P>=1.05*branch_force(btn,1,btn.T)
    # Count bottom->below .97T->bottom cycles within each contiguous qualifying load episode.
    edges=np.flatnonzero(np.diff(np.r_[False,active,False])); rebounds=[]
    for a,b in zip(edges[::2],edges[1::2]):
        segment=q[a:b]
        extreme=segment[(segment>=.99*btn.T)|(segment<.97*btn.T)]>=.99*btn.T
        runs=extreme[np.r_[True,extreme[1:]!=extreme[:-1]]] if len(extreme) else extreme
        rebounds.append(max(0,int(np.count_nonzero(runs))-1))
    max_rebounds=max(rebounds,default=0)
    result['K5']=_criterion(True,overtravel=over,overtravel_pct_T=100*over/btn.T,max_rebounds=max_rebounds,rebounds_per_press=rebounds,**{'pass':over<=.01*btn.T and max_rebounds<=1})
    finite=all(bool(np.all(np.isfinite(np.asarray(val)))) for key,val in trace.items() if np.asarray(val).dtype.kind in 'fci')
    growth=None; growth_ok=True
    if case_id.startswith('C2'):
        a,b=phases['hold']; first=q[(t>=a)&(t<a+1)]; last=q[(t>=b-1)&(t<b)]
        p1=float(np.ptp(first)) if len(first) else None; p2=float(np.ptp(last)) if len(last) else None
        growth_ok=p1 is not None and p2 is not None and p2<=1.1*p1+1e-4*btn.T
        growth={'first_ptp':p1,'last_ptp':p2,'ratio':None if not p1 or p2 is None else p2/p1,'bound':None if p1 is None else 1.1*p1+1e-4*btn.T,'pass':growth_ok}
    # Full-resolution streaming energy accumulation; no curve/state arrays
    # proportional to the entire multi-million-sample trace are allocated.
    cumulative=0.;maxR=0.  # Include the initial R(0)=0 in max_t R(t).
    for a in range(0,len(q),131072):
        b=min(len(q),a+131072)
        qprev=np.r_[meta.get('q0',0.) if a==0 else q[a-1],q[a:b-1]]
        vprev=np.r_[meta.get('v0',0.) if a==0 else v[a-1],v[a:b-1]]
        dq=q[a:b]-qprev
        if continuous:
            m=np.where(z[a:b]==0,'load','unload')
            deltaU=ref_potential(btn,m,q[a:b])-ref_potential(btn,m,qprev)
        elif 'drive_k' in trace:
            # Protocol v4.1: the potential of the drive in effect during each step.
            kd=np.asarray(trace['drive_k'])[a:b];sd=np.asarray(trace['drive_target'])[a:b]
            deltaU=.5*kd*(q[a:b]-qprev)*(q[a:b]+qprev-2*sd)  # factored: plateau targets are distant
        else:
            deltaU=branch_potential(btn,z[a:b],q[a:b])-branch_potential(btn,z[a:b],qprev)
        dke=.5*btn.inertia*(v[a:b]**2-vprev**2)
        residual=cumulative+np.cumsum(dke-Pm[a:b]*dq+deltaU+btn.damping*v[a:b]*dq)
        maxR=max(maxR,float(np.max(residual)));cumulative=float(residual[-1])
    result['K6']=_criterion(True,finite=finite,growth=growth,max_energy_residual=maxR,max_energy_residual_pct_FpT=100*maxR/(btn.Fp*btn.T),**{'pass':finite and growth_ok and maxR<=.02*btn.Fp*btn.T})
    start=_first((np.r_[meta.get('q0',0.),q[:-1]]<btn.q_p)&(q>=btn.q_p))
    arrival=_first((np.arange(len(q))>=(start if start is not None else len(q)))&(q>=.99*btn.T))
    snap=None if start is None or arrival is None else (arrival-start)*dt
    actual_arrival=_first(q>=btn.T)
    impact=None
    if 'limit_impulse' in trace and arrival is not None:
        end=min(len(q),arrival+max(2,int(np.ceil(.002/dt))))
        impulses=np.abs(np.asarray(trace['limit_impulse'])[arrival:end])
        first_impulse=_first(impulses>0)
        impact=float(impulses[first_impulse]) if first_impulse is not None else 0.
    elif actual_arrival is not None:
        impact=btn.inertia*max(0.,float((v[actual_arrival-1] if actual_arrival else meta.get('v0',0.))-v[actual_arrival]))
    rebound=None if arrival is None else float(max(0.,-np.min(v[arrival:min(len(v),arrival+max(1,int(np.ceil(.02/dt))))])))
    # Exact event or full-resolution kernel quantities may refine report-only data.
    dynamics={'snap_duration_ms':None if snap is None else snap*1000,'impact_impulse':impact,'rebound_velocity':rebound,'press_P_over_Fp':None if not len(presses) else float(P[presses[0]]/btn.Fp),'switch_counts':counts}
    dynamics.update(meta.get('exact_dynamics',{}))
    result['report_only']=dynamics
    result['pass']=all(result[f'K{i}']['pass'] is not False for i in range(1,7))
    return result
