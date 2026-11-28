"""Ruling S-2 RC4 contact controls, on the existing a3 CPU environment only."""
import argparse
import gc
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace
import time

import numpy as np
from experiments.common.snap_prototype import metrics, protocol
from ..run_sapien import save_json
from .full_v2 import V2Model
from .run import Native


VARIANTS = {
    'baseline': {},
    'offset1_rest0': {'contact': 1e-6},
    'offset100_rest0': {'contact': 100e-6},
    'offset1_rest05': {'contact': 1e-6, 'rest': .5e-6},
    'offset10_rest05': {'rest': .5e-6},
    'offset100_rest05': {'contact': 100e-6, 'rest': .5e-6},
    'position_boost': {'boost': True},
    'pcm_off': {'scene_options': {'enable_pcm': False}},
    'enhanced_determinism': {'scene_options': {'enable_enhanced_determinism': True}},
}
CONTROL_GRID = ((.001, 10, 1), (.001, 32, 1), (.004, 64, 16),
                (.004, 128, 16), (.00025, 10, 1), (.004, 10, 1))


def contact_readback(m):
    force = 0.0
    points = []
    origin = np.asarray(m.link.entity.pose.p, dtype=float)
    axis = m.link.entity.pose.to_transformation_matrix()[:3, 0]
    for contact in m.scene.get_contacts():
        if contact.bodies[0] is m.link and contact.bodies[1] is m.probe:
            sign = 1
        elif contact.bodies[1] is m.link and contact.bodies[0] is m.probe:
            sign = -1
        else:
            continue
        for p in contact.points:
            impulse = sign*np.asarray(p.impulse, dtype=float)
            generalized = float(impulse @ m.press) if m.btn.kind == 'prismatic' else float(
                np.cross(np.asarray(p.position)-origin, impulse) @ axis)
            force += generalized/m.dt
            points.append((float(p.separation), generalized))
    # Zero is only a sentinel for absent points; contact_count is the validity mask.
    return force, len(points), min((p[0] for p in points), default=0.), max((p[0] for p in points), default=0.)


def geometric_gap(m):
    matrix = m.link.entity.pose.to_transformation_matrix()
    local = matrix[:3,:3].T @ (np.asarray(m.probe.entity.pose.p)-matrix[:3,3])
    center = np.array([.00025,0,0]) if m.btn.kind == 'prismatic' else np.array([0,.01,.00025])
    half = np.array([.00025,.003,.003]) if m.btn.kind == 'prismatic' else np.array([.003,.003,.00025])
    d = np.abs(local-center)-half
    signed_box_distance = np.linalg.norm(np.maximum(d,0))+min(float(np.max(d)),0.)
    return float(signed_box_distance-m.radius)


def configure(btn, dt, cfg, a, adapter, iterations=None):
    policy = (10,1) if dt in (.001,.00025) else (64,16)
    selected = iterations
    if cfg.get('boost') and selected is None:
        selected = (32,1) if dt == .001 else (128,16)
    m = V2Model(btn, dt, 'main', a.urdf, adapter, iterations=selected or policy,
                scene_options=cfg.get('scene_options'))
    return m


def run_trace(a, adapter, name, dt, case, variant, *, control=False,
              iterations=None, replay=None):
    cfg = VARIANTS[variant]
    btn = protocol.button(name, a.urdf)
    k0, star = protocol.branch_linear(btn, 0)
    radius = .004 if case.endswith('r4') else .007
    if control:
        t = np.arange(round(6.5/dt))*dt
        gap = .0001/(btn.lever_m or 1.)
        s = np.interp(t, [0,3,6,6.5], [star-gap,star+.3*btn.T,star-gap,star-gap])
        profile = SimpleNamespace(t=t, s=s, n_steps=len(t), radius_m=radius,
                                  phases={'loading': (0,3), 'unloading': (3,6)})
    else:
        profile = protocol.probe_profile(case, btn, dt)
    m = configure(btn, dt, cfg, a, adapter, iterations)
    q0 = star if control else 0.
    if control:
        m.joint.set_limits([[-10*btn.T, 10*btn.T]])
        m.art.set_qpos([q0])
    if replay is None:
        m.create_probe(radius)
        # Preserve original probe iterations. Refined-dt control uses 10/1.
        probe_policy = (10,1) if dt in (.001,.00025) else (64,16)
        m.probe.set_solver_position_iterations(probe_policy[0])
        m.probe.set_solver_velocity_iterations(probe_policy[1])
        m.move_probe(float(profile.s[0]))
        import sapien
        initial_center = m.arc(float(profile.s[0]))[0] if btn.kind == 'revolute' else m.load_point+m.press*(profile.s[0]-radius)
        m.probe.entity.set_pose(sapien.Pose(initial_center))
        m.contact_offset, m.rest_offset = cfg.get('contact',1e-5), cfg.get('rest',0.)
        for body in (m.link,m.probe):
            for shape in body.get_collision_shapes():
                shape.set_contact_offset(m.contact_offset)
                shape.set_rest_offset(m.rest_offset)
    relay = protocol.Relay(btn)
    fields = ('q','v','z','P_meas','qf_after','drive_force','limit_impulse','cfm_scale',
              'native','contact_count','contact_sep_min_m','contact_sep_max_m',
              'geometric_gap_end_m','momentum_residual_over_Fp_dt')
    arrays = {key: [] for key in fields}
    previous_v = 0.
    started = time.perf_counter()
    for n in range(profile.n_steps):
        z = 0 if control else relay.update(float(m.art.get_qpos()[0]))
        k, target = (k0,star) if control else protocol.branch_linear(btn,z)
        m.set_drive(k,target)
        load = 0. if replay is None else float(replay[n])
        m.art.set_qf([load])
        if replay is None:
            m.move_probe(float(profile.s[n]))
        m.scene.step()
        native = adapter.read(m.link)
        q, v = float(m.art.get_qpos()[0]), float(m.art.get_qvel()[0])
        measured, count, sepmin, sepmax = contact_readback(m) if replay is None else (float(m.art.get_qf()[0]),0,0.,0.)
        limit = float(native[10]+native[11])
        closure = (btn.inertia*(v-previous_v)-native[4]-limit-measured*dt)/(btn.Fp*dt)
        result = dict(q=q,v=v,z=z,P_meas=measured,qf_after=float(m.art.get_qf()[0]),
                      drive_force=float(native[4]/dt),limit_impulse=limit,
                      cfm_scale=float(native[15]),native=native,
                      contact_count=count,contact_sep_min_m=sepmin,contact_sep_max_m=sepmax,
                      geometric_gap_end_m=geometric_gap(m) if replay is None else 0.,
                      momentum_residual_over_Fp_dt=float(closure))
        previous_v = v
        for key, value in result.items():
            arrays[key].append(value)
    tr = {key:np.asarray(value) for key,value in arrays.items()}
    tr.update(t=profile.t.copy(), probe_s=profile.s.copy(),
              P_cmd=np.zeros(profile.n_steps) if replay is None else np.asarray(replay).copy())
    mode = 'control_replay' if control and replay is not None else 'linear_control' if control else 'probe_replay' if replay is not None else 'probe'
    iteration_label = f'p{m.iterations[0]}v{m.iterations[1]}'
    stem = Path(mode)/variant/f'dt{dt:g}_{iteration_label}'/name/case
    dest = a.output/stem
    dest.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(str(dest)+'.npz',**tr)
    meta = m.metadata()
    meta.update(case_id=case,mode=mode,variant=variant,protocol_version=2,q0=q0,v0=0.,z0=0,
                control=control,control_scope='K6 only; no relay and widened limits' if control else None,
                raw_trace=str(stem)+'.npz',affinity=sorted(os.sched_getaffinity(0)),
                actual_iterations=[m.art.get_solver_position_iterations(),m.art.get_solver_velocity_iterations()],
                scene_flags={key:bool(getattr(m.scene.physx_system.config,key)) for key in ('enable_tgs','enable_pcm','enable_enhanced_determinism')},
                probe_iterations=([m.probe.get_solver_position_iterations(),m.probe.get_solver_velocity_iterations()] if replay is None else None),
                contact_validity='separation arrays have contact_count>0 validity mask; absent points use zero sentinel',
                wall_seconds=time.perf_counter()-started,
                load_application='reported probe impulse/dt' if replay is None else 'set_qf replay of reported probe force history',
                radius_m=radius,phases=profile.phases)
    score = metrics.evaluate(tr,btn,case,dt,meta,protocol_version=2)
    meta['metrics'] = score
    meta['max_momentum_residual_over_Fp_dt'] = float(np.max(np.abs(tr['momentum_residual_over_Fp_dt'])))
    meta['max_limit_impulse_over_Fp_dt'] = float(np.max(np.abs(tr['limit_impulse']))/(btn.Fp*dt))
    valid = tr['contact_count']>0
    meta['native_separation_min_m'] = float(np.min(tr['contact_sep_min_m'][valid])) if valid.any() else None
    meta['geometric_gap_min_m'] = float(np.min(tr['geometric_gap_end_m'])) if replay is None else None
    meta['positive_force_with_positive_native_separation_count'] = int(np.sum(valid & (tr['contact_sep_min_m']>0) & (tr['P_meas']>.01*btn.Fp)))
    at_bottom = tr['probe_s']>=btn.T-1e-12*btn.T
    peak = int(np.argmax(tr['q']))
    meta['maximum_q_frame'] = {key:float(tr[key][peak]) for key in ('t','q','probe_s','v','P_meas','limit_impulse','geometric_gap_end_m','contact_sep_min_m','contact_sep_max_m','contact_count')}
    meta['maximum_q_frame']['native'] = tr['native'][peak].tolist()
    trough = int(np.argmin(tr['q']))
    meta['minimum_q_frame'] = {key:float(tr[key][trough]) for key in ('t','q','probe_s','v','P_meas','limit_impulse','geometric_gap_end_m','contact_sep_min_m','contact_sep_max_m','contact_count')}
    meta['minimum_q_frame']['native'] = tr['native'][trough].tolist()
    bottom_valid = at_bottom & valid
    meta['bottom'] = dict(frames=int(at_bottom.sum()),max_q_over_T=float(np.max(tr['q'][at_bottom])/btn.T) if at_bottom.any() else None,
                          min_native_separation_m=float(np.min(tr['contact_sep_min_m'][bottom_valid])) if bottom_valid.any() else None,
                          min_geometric_gap_end_m=float(np.min(tr['geometric_gap_end_m'][at_bottom])) if at_bottom.any() and replay is None else None,
                          max_abs_limit_impulse=float(np.max(np.abs(tr['limit_impulse'][at_bottom]))) if at_bottom.any() else None)
    if replay is not None and control:
        # Candidate start-kick accounting. Interpret it only when the native
        # impulse budget closes (verified for prismatic replays). The D-pad
        # replay budget does not close; its value is not an energy certificate.
        vprev = np.r_[0.,tr['v'][:-1]]
        qprev = np.r_[q0,tr['q'][:-1]]
        kick_work = tr['P_cmd']*dt*vprev+.5*(tr['P_cmd']*dt)**2/btn.inertia
        energy = .5*btn.inertia*tr['v']**2+.5*k0*(tr['q']-star)**2
        dissipation = np.cumsum(btn.damping*tr['v']*(tr['q']-qprev))
        rkick = energy-np.cumsum(kick_work)+dissipation
        meta['kick_accounting_max_residual_percent_FpT'] = float(max(0.,np.max(rkick))*100/(btn.Fp*btn.T))
    save_json(Path(str(dest)+'.json'),meta)
    m.close()
    del m
    gc.collect()
    print(mode,variant,dt,iteration_label,name,case,'K1',score['K1']['pass'],'K6',score['K6']['max_energy_residual_pct_FpT'],flush=True)
    return meta,tr['P_meas'].copy()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--library',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--stage',choices=('probes','controls'),required=True)
    p.add_argument('--variants',nargs='+',choices=VARIANTS,default=list(VARIANTS))
    p.add_argument('--buttons',nargs='+',choices=protocol.BUTTONS,default=protocol.BUTTONS)
    p.add_argument('--cases',nargs='+',choices=protocol.PROBE_CASES,default=protocol.PROBE_CASES)
    p.add_argument('--dt',nargs='+',type=float,choices=(.001,.004),default=(.001,.004))
    a = p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    adapter = Native(a.library)
    if a.stage == 'probes':
        for variant in a.variants:
            rows = []
            for dt in a.dt:
                for name in a.buttons:
                    for case in a.cases:
                        row,load = run_trace(a,adapter,name,dt,case,variant)
                        rows.append(row)
                        if variant == 'baseline':
                            replay,_ = run_trace(a,adapter,name,dt,case,variant,replay=load)
                            rows.append(replay)
                        save_json(a.output/f'{variant}_index.json',rows)
    else:
        rows = []
        for dt,npos,nvel in CONTROL_GRID:
            for name in a.buttons:
                for case in ('C5r@r4','C5r@r7'):
                    row,load = run_trace(a,adapter,name,dt,case,'baseline',control=True,iterations=(npos,nvel))
                    rows.append(row)
                    replay,_ = run_trace(a,adapter,name,dt,case,'baseline',control=True,iterations=(npos,nvel),replay=load)
                    rows.append(replay)
                    save_json(a.output/'controls_index.json',rows)
    sources = [Path(__file__),Path(__file__).with_name('rc4_plan.json'),Path('experiments/robotwin/snap_prototype/model.py'),
               *Path('experiments/common/snap_prototype').glob('*')]
    save_json(a.output/f'{a.stage}_executed_source.json',{str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources if f.is_file()})


if __name__ == '__main__':
    main()
