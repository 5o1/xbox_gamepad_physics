"""RC3 reproduction and bounded L1/L3 search; no production or core changes.

Run with --output build/experiments/snap_phase2/mujoco. All model changes are
made before stepping: two immutable branch models share each run's mjData.
Raw physics steps are retained even when the outer command is held longer.
"""
from __future__ import annotations
import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import os
from pathlib import Path
import platform
import time
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from experiments.common.snap_prototype.protocol import (
    BUTTONS, button, branch_linear, load_profile, probe_profile, dpad_probe_pose)
from experiments.common.snap_prototype.metrics import evaluate
from experiments.common.snap_prototype.reference import save_trace
from experiments.mujoco.snap_prototype.run_mujoco import model_xml, contact_load
from experiments.mujoco.snap_prototype.click_limit import apply

CASES = ('C1_ramp', 'C4_tap', 'C5t@r4', 'C5t@r7')


@dataclass(frozen=True)
class Candidate:
    name: str
    layer: str = 'L1'
    response: str = 'click'
    solref: tuple | None = None
    impedance: float | None = None
    margin_T: float | None = None
    offset_range: bool = False
    physics_dt: float | None = None
    integrator: str = 'discrete'
    refsafe: bool = False
    callback: bool = False
    contact_aware: bool = False


def candidates():
    rows = [Candidate('default', response='default'), Candidate('click')]
    rows += [Candidate('positive_1us_z1', solref=(1e-6, 1)),
             Candidate('positive_1us_z50', solref=(1e-6, 50)),
             Candidate('click_refsafe', refsafe=True)]
    rows += [Candidate('direct_' + str(int(k)), solref=(-k, -2*np.sqrt(k))) for k in (1e6, 1e8, 1e10, 1e12)]
    rows += [Candidate('direct_1e12_imp99', solref=(-1e12, -2e6), impedance=.99)]
    for frac in (.01, .1, .3):
        rows += [Candidate(f'margin_{frac:g}', margin_T=frac),
                 Candidate(f'margin_offset_{frac:g}', margin_T=frac, offset_range=True)]
    rows += [Candidate(f'substep_{h*1e6:g}us', physics_dt=h) for h in (.0005, .00025, .000125)]
    rows += [Candidate('integrator_' + kind, integrator=kind) for kind in ('Euler', 'RK4', 'implicit', 'implicitfast')]
    rows += [Candidate('callback_free_predictor', layer='L3', callback=True),
             Candidate('callback_solved_predictor', layer='L3', contact_aware=True)]
    return rows


def models(b, h, radius, candidate, relay=True):
    xml = model_xml(b, h, radius, candidate.integrator)
    if candidate.response == 'click':
        xml = apply(xml, b, 1e-8/(b.lever_m or 1.))
    root = ET.fromstring(xml)
    root.insert(0, ET.Element('size', nuserdata='5'))
    joint = root.find(".//joint[@name='press']")
    if candidate.solref is not None:
        joint.set('solreflimit', ' '.join(map(str, candidate.solref)))
    if candidate.impedance is not None:
        joint.set('solimplimit', f'{candidate.impedance} {candidate.impedance} .001 .5 2')
    if candidate.margin_T is not None:
        margin = candidate.margin_T*b.T
        joint.set('margin', str(margin))
        if candidate.offset_range:
            joint.set('range', f'{-margin} {b.T+margin}')
    if candidate.refsafe:
        root.find('option/flag').set('refsafe', 'enable')
    out = []
    texts = []
    for z in (0, 1):
        k, s = branch_linear(b, z) if relay else (0., 0.)
        joint.set('stiffness', str(k))
        joint.set('springref', str(s))
        if not relay:
            joint.set('damping', '0')
        text = ET.tostring(root, encoding='unicode')
        out.append(mj.MjModel.from_xml_string(text))
        texts.append(text)
    d = mj.MjData(out[0])
    mj.mj_forward(out[0], d)
    if not np.isclose(d.M[0], b.inertia, rtol=2e-12, atol=1e-16):
        raise RuntimeError('Inertia differs from the Phase 1 fixture')
    m = out[0]
    settings = dict(solref=m.jnt_solref[0].tolist(), solimp=m.jnt_solimp[0].tolist(),
                    margin=float(m.jnt_margin[0]), range=m.jnt_range[0].tolist(),
                    damping=float(m.dof_damping[0]), armature=float(m.dof_armature[0]),
                    inertia=float(d.M[0]), integrator=int(m.opt.integrator),
                    disableflags=int(m.opt.disableflags), enableflags=int(m.opt.enableflags),
                    solver=int(m.opt.solver), iterations=int(m.opt.iterations), tolerance=float(m.opt.tolerance))
    return out, d, texts, settings


def predictive_stop(m, d):
    """Explicit force through mjcb_passive; scalar free-step bound only.

    userdata: T, mass, last added force, relay state. No model mutation,
    qpos projection, velocity reset, added mass, or added damping. Existing
    native contact/limit impulses are NOT predicted by this callback.
    """
    T, mass = d.userdata[:2]
    h = m.opt.timestep
    q, v = float(d.qpos[0]), float(d.qvel[0])
    metric = mass + h*m.dof_damping[0] + h*h*m.jnt_stiffness[0]
    free_v = (mass*v + h*(d.qfrc_applied[0] + d.qfrc_spring[0]))/metric
    bounded_v = np.clip(free_v, -q/h, (T-q)/h)
    force = metric*(bounded_v-free_v)/h
    d.qfrc_passive[0] += force
    d.userdata[2] = force


def solved_predictor(scratch):
    """Return a control callback that predicts the full scalar constrained step.

    Nested mj_forward calls use a private scratch mjData and a recursion marker
    in userdata[4]. The bracketed scalar solve adds an explicit stop force to
    qfrc_applied, including current contact/limit responses in its prediction.
    This is a costly prototype, not a new implicit native constraint row.
    """
    def callback(m, d):
        if d.userdata[4]:
            return
        mj.mj_copyData(scratch, m, d)
        scratch.userdata[4] = 1
        q, v, h = float(d.qpos[0]), float(d.qvel[0]), m.opt.timestep
        base = float(d.qfrc_applied[0])
        def endpoint(force):
            scratch.qfrc_applied[0] = base + force
            scratch.qacc_warmstart[:] = d.qacc_warmstart
            mj.mj_forward(m, scratch)
            return q+h*v+h*h*float(scratch.qacc[0])
        free = endpoint(0.)
        T, mass = d.userdata[:2]
        target = float(np.clip(free, 0., T))
        force = 0.
        if target != free:
            scale = (mass+h*m.dof_damping[0]+h*h*m.jnt_stiffness[0])/h**2
            estimate = scale*(target-free)
            lo, hi = min(0., estimate), max(0., estimate)
            for _ in range(24):
                if endpoint(lo) <= target <= endpoint(hi):
                    break
                lo = 2*lo if lo else -abs(estimate)
                hi = 2*hi if hi else abs(estimate)
            else:
                raise RuntimeError('Predictive force bracket failed')
            for _ in range(32):
                mid = .5*(lo+hi)
                if endpoint(mid) < target:
                    lo = mid
                else:
                    hi = mid
            force = .5*(lo+hi)
        d.qfrc_applied[0] = base+force
        d.userdata[2] = force
    return callback


def limit_readback(m, d, h):
    mask = d.efc_type[:d.nefc] == int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)
    if not np.any(mask):
        return 0., 0
    rows = np.where(mask, d.efc_force[:d.nefc], 0.)
    force = np.zeros(m.nv)
    mj.mj_mulJacTVec(m, d, force, rows)
    return abs(float(force[0]))*h, int(mask.sum())


def run(b, case, outer_dt, candidate, output):
    h = candidate.physics_dt or outer_dt
    nsub = round(outer_dt/h)
    if nsub < 1 or not np.isclose(nsub*h, outer_dt):
        raise ValueError('Physics step must divide outer period')
    probe = case.startswith('C5')
    p = probe_profile(case, b, outer_dt) if probe else load_profile(case, b, outer_dt)
    ms, d, xmls, settings = models(b, h, p.radius_m if probe else None, candidate)
    d.userdata[:2] = [b.T, b.inertia]
    n = p.n_steps*nsub
    tr = {key: np.zeros(n) for key in ('P_cmd', 'P_meas', 'q', 'v', 'z', 'q_start', 'v_start', 'limit_impulse', 'limit_rows', 'stop_force', 'qacc')}
    tr['t'] = np.arange(n)*h
    tr['P_cmd'] = np.zeros(n) if probe else np.repeat(p.P, nsub)
    if probe:
        tr['probe_s'] = np.repeat(p.s, nsub)
        if b.kind == 'revolute':
            centers, _ = dpad_probe_pose(p.s, p.radius_m)
        else:
            centers = np.column_stack((np.zeros(p.n_steps), np.zeros(p.n_steps), p.radius_m-p.s))
    cap = mj.mj_name2id(ms[0], mj.mjtObj.mjOBJ_GEOM, 'cap')
    timings = np.empty(n)
    projection_error = 0.
    signatures = [hashlib.sha256(m.jnt_stiffness.tobytes()+m.qpos_spring.tobytes()+m.jnt_range.tobytes()+m.jnt_margin.tobytes()).hexdigest() for m in ms]
    previous_cb = mj.get_mjcb_passive()
    previous_control = mj.get_mjcb_control()
    if candidate.callback:
        mj.set_mjcb_passive(predictive_stop)
    if candidate.contact_aware:
        mj.set_mjcb_control(solved_predictor(mj.MjData(ms[0])))
    try:
        for i in range(n):
            begin = time.perf_counter_ns()
            q = float(d.qpos[0])
            z = int(d.userdata[3])
            if z == 0 and q >= b.q_p:
                z = 1
            elif z == 1 and q <= b.q_r:
                z = 0
            d.userdata[3] = z
            m = ms[z]
            d.qfrc_applied[0] = tr['P_cmd'][i]
            if probe:
                d.mocap_pos[0] = centers[i//nsub]
            tr['q_start'][i], tr['v_start'][i] = d.qpos[0], d.qvel[0]
            mj.mj_step(m, d)
            timings[i] = (time.perf_counter_ns()-begin)/1000
            tr['q'][i], tr['v'][i], tr['z'][i], tr['qacc'][i] = d.qpos[0], d.qvel[0], z, d.qacc[0]
            tr['stop_force'][i] = d.userdata[2]
            tr['P_meas'][i] = (contact_load(m, d, cap) if probe else
                               d.qfrc_applied[0] - (d.userdata[2] if candidate.contact_aware else 0.))
            tr['limit_impulse'][i], tr['limit_rows'][i] = limit_readback(m, d, h)
            if probe and d.nefc:
                rows = np.where(d.efc_type[:d.nefc] >= int(mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS), d.efc_force[:d.nefc], 0.)
                force = np.zeros(m.nv)
                mj.mj_mulJacTVec(m, d, force, rows)
                projection_error = max(projection_error, abs(force[0]-tr['P_meas'][i]))
    finally:
        mj.set_mjcb_passive(previous_cb)
        mj.set_mjcb_control(previous_control)
    assert signatures == [hashlib.sha256(m.jnt_stiffness.tobytes()+m.qpos_spring.tobytes()+m.jnt_range.tobytes()+m.jnt_margin.tobytes()).hexdigest() for m in ms]
    meta = dict(backend='mujoco', group=candidate.name, candidate=asdict(candidate), dt=h, outer_dt=outer_dt,
                button=b.name, case_id=case, q0=0., v0=0., z0=0, solver_settings=settings,
                protocol_version=2, probe_path='v2 exact arc' if probe else None,
                relay='state in mjData.userdata; host selects two immutable native-spring models before each physics step',
                load_application='outer-period ZOH, including probe center; relay every physics step',
                contact_projection_max_error=projection_error,
                warnings=[dict(number=int(w.number), lastinfo=int(w.lastinfo)) for w in d.warning])
    score = evaluate(tr, b, case, h, meta)
    # Registered outer-clock scores alongside unhidden physics-resolution scores.
    outer = {k: v[nsub-1::nsub] for k, v in tr.items()}
    outer['t'] = p.t
    outer_score = evaluate(outer, b, case, outer_dt, meta)
    path = output/'runs'/candidate.name/f'dt{outer_dt:g}'/b.name/(case+'.npz')
    save_trace(path, tr, meta)
    for z, xml in enumerate(xmls):
        path.with_suffix(f'.branch{z}.xml').write_text(xml)
    crossings = np.flatnonzero((tr['q_start'] < b.T) & (tr['q'] > b.T))
    crossing = None
    if len(crossings):
        i = int(crossings[0])
        crossing = dict(index=i, time=float(tr['t'][i]), q_start_T=float(tr['q_start'][i]/b.T), q_end_T=float(tr['q'][i]/b.T),
                        v_start=float(tr['v_start'][i]), limit_impulse=float(tr['limit_impulse'][i]), limit_rows=int(tr['limit_rows'][i]))
    np.save(path.with_suffix('.timing.npy'), timings)
    return dict(candidate=candidate.name, layer=candidate.layer, button=b.name, outer_dt=outer_dt, physics_dt=h, case=case,
                metrics=score, outer_metrics=outer_score, first_crossing=crossing, settings=settings,
                step_us_median=float(np.median(timings)), step_us_p90=float(np.percentile(timings, 90)),
                outer_cost_us=float(np.median(timings))*nsub, n_steps=n,
                trace=str(path.relative_to(output)), warning_count=sum(int(w.number) for w in d.warning),
                max_stop_force=float(np.max(np.abs(tr['stop_force']))),
                upper_overtravel_pct_T=float(max(0, np.max(tr['q'])/b.T-1)*100),
                lower_overtravel_pct_T=float(max(0, -np.min(tr['q'])/b.T)*100),
                min_q_T=float(np.min(tr['q'])/b.T), max_q_T=float(np.max(tr['q'])/b.T),
                model_mutation=False)


def impact(b, h, candidate, output):
    ms, d, xmls, settings = models(b, h, None, candidate, relay=False)
    m = ms[0]
    d.qpos[0] = .9*b.T
    # Fixed approach speed: 0.2 T per millisecond, for both timesteps.
    d.qvel[0] = .2*b.T/.001
    rows = []
    for i in range(20):
        q0 = float(d.qpos[0])
        mj.mj_step(m, d)
        impulse, nr = limit_readback(m, d, h)
        rows.append(dict(step=i, q_start_T=q0/b.T, q_end_T=float(d.qpos[0]/b.T), velocity=float(d.qvel[0]), limit_impulse=impulse, limit_rows=nr))
    path = output/'impact'/candidate.name/f'{b.name}_{h:g}.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(dict(button=b.name, dt=h, approach_speed=.2*b.T/.001, settings=settings, steps=rows), indent=2))
    path.with_suffix('.xml').write_text(xmls[0])
    return dict(button=b.name, dt=h, candidate=candidate.name, first_step=rows[0], max_overtravel_pct_T=100*max(0, max(r['q_end_T'] for r in rows)-1), evidence=str(path.relative_to(output)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco'))
    ap.add_argument('--candidates', nargs='*')
    ap.add_argument('--impact-only', action='store_true')
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    chosen = [c for c in candidates() if not args.candidates or c.name in args.candidates]
    if args.candidates and set(args.candidates) != {c.name for c in chosen}:
        raise ValueError('Unknown candidate')
    manifest = dict(mujoco=mj.__version__, python=platform.python_version(), numpy=np.__version__,
                    affinity=sorted(os.sched_getaffinity(0)), candidates=[asdict(c) for c in chosen],
                    scripts={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in list(Path('experiments/common/snap_prototype').glob('*.*'))+list(Path('experiments/mujoco/snap_prototype').rglob('*.py')) if p.is_file()})
    (args.output/'manifest.json').write_text(json.dumps(manifest, indent=2))
    impacts = [impact(button(name), dt, c, args.output) for c in chosen if c.name in ('default', 'click') for name in BUTTONS for dt in (.001, .004)]
    if impacts:
        (args.output/'impact_summary.json').write_text(json.dumps(impacts, indent=2))
        assert all(r['first_step']['q_start_T'] < 1 < r['first_step']['q_end_T'] and r['first_step']['limit_rows'] == 0 and r['first_step']['limit_impulse'] == 0 for r in impacts), 'Critical RC3 gate did not reproduce'
    if args.impact_only:
        return
    rows = []
    for c in chosen:
        for name in BUTTONS:
            for dt in (.001, .004):
                for case in CASES:
                    row = run(button(name), case, dt, c, args.output)
                    rows.append(row)
                print(c.name, name, dt, 'max %T', round(max(r['metrics']['K5']['overtravel_pct_T'] for r in rows[-4:]), 5), flush=True)
        (args.output/(c.name+'.json')).write_text(json.dumps([r for r in rows if r['candidate'] == c.name], indent=2))
    (args.output/'results.json').write_text(json.dumps(rows, indent=2))


if __name__ == '__main__':
    main()
