"""Full registered v2 before/after matrix using the per-data affine relay.

The frozen solved_predictor is imported unchanged. Native forward timer counts
instrument its scratch calls without altering its force or bracket algorithm.
"""
import argparse
import hashlib
from importlib.metadata import version
import json
import os
from pathlib import Path
import platform
import time
import numpy as np
import mujoco as mj
from experiments.common.snap_prototype.protocol import (
    BUTTONS, CASES, PROBE_CASES, button, load_profile, probe_profile,
    dpad_probe_pose, resource_root)
from experiments.common.snap_prototype.metrics import evaluate
from experiments.common.snap_prototype.reference import save_trace
from experiments.mujoco.snap_prototype.run_mujoco import contact_load
from .affine import build_affine, update_relay, model_fingerprint
from .ladder import solved_predictor, limit_readback

GROUPS = ('affine_main_v2', 'affine_L3_v2')


def counted_predictor(m):
    scratch = mj.MjData(m)
    frozen = solved_predictor(scratch)
    index = mj.mjtTimer.mjTIMER_FORWARD
    def callback(model, data):
        if data.userdata[4]:
            return
        before = int(data.timer[index].number)
        frozen(model, data)
        # mj_copyData copies the timers. Only scratch mj_forward increments it.
        data.userdata[5] = int(scratch.timer[index].number)-before
    return callback


def run_case(b, case, dt, group, out):
    probe = case.startswith('C5')
    p = probe_profile(case, b, dt) if probe else load_profile(case, b, dt)
    predictor = group == 'affine_L3_v2'
    m, d, xml, settings = build_affine(b, dt, p.radius_m if probe else None, click=predictor)
    signature = model_fingerprint(m)
    n = p.n_steps
    tr = {k:np.zeros(n) for k in ('q','v','z','P_meas','q_start','v_start','drive_force','limit_impulse','limit_rows','stop_force','forward_count','applied_total')}
    tr['t'] = p.t
    tr['P_cmd'] = np.zeros(n) if probe else p.P
    if probe:
        tr['probe_s'] = p.s
        centers = (dpad_probe_pose(p.s, p.radius_m)[0] if b.kind == 'revolute'
                   else np.column_stack((np.zeros(n),np.zeros(n),p.radius_m-p.s)))
    cap = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, 'cap')
    old = mj.get_mjcb_control()
    if predictor:
        mj.set_mjcb_control(counted_predictor(m))
    timings = np.empty(n)
    projection_error = 0.
    try:
        for i in range(n):
            start = time.perf_counter_ns()
            z = update_relay(d, b)
            d.qfrc_applied[0] = tr['P_cmd'][i]
            if probe:
                d.mocap_pos[0] = centers[i]
            q0, v0 = float(d.qpos[0]), float(d.qvel[0])
            mj.mj_step(m, d)
            timings[i] = (time.perf_counter_ns()-start)/1000
            stop = float(d.userdata[2]) if predictor else 0.
            tr['q'][i], tr['v'][i], tr['z'][i] = d.qpos[0], d.qvel[0], z
            tr['q_start'][i], tr['v_start'][i] = q0, v0
            tr['stop_force'][i], tr['forward_count'][i] = stop, d.userdata[5] if predictor else 0
            tr['applied_total'][i] = d.qfrc_applied[0]
            tr['P_meas'][i] = contact_load(m,d,cap) if probe else d.qfrc_applied[0]-stop
            tr['drive_force'][i] = -d.qfrc_actuator[0]
            tr['limit_impulse'][i], tr['limit_rows'][i] = limit_readback(m,d,dt)
            if probe and d.nefc:
                contact_rows = np.where(d.efc_type[:d.nefc] >= int(mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS),d.efc_force[:d.nefc],0.)
                force = np.zeros(m.nv)
                mj.mj_mulJacTVec(m,d,force,contact_rows)
                projection_error = max(projection_error,abs(force[0]-tr['P_meas'][i]))
    finally:
        mj.set_mjcb_control(old)
    assert model_fingerprint(m) == signature
    meta = dict(backend='mujoco',group=group,button=b.name,case_id=case,dt=dt,q0=0.,v0=0.,z0=0,
                protocol_version=2,solver_settings=settings,
                relay='single immutable model, native affine general actuator; ctrl=z at accepted step start',
                load_application='qfrc_applied generalized point load' if not probe else 'mocap sphere; shared v2 exact D-pad arc; native contact projection',
                predictor='frozen rc.ladder.solved_predictor, unchanged' if predictor else None,
                forward_counter='native scratch forward timer minus real-data forward timer at callback entry',
                model_fingerprint_before=signature,model_fingerprint_after=model_fingerprint(m),
                contact_projection_max_error=projection_error,
                warnings=[dict(number=int(w.number),lastinfo=int(w.lastinfo)) for w in d.warning])
    score = evaluate(tr,b,case,dt,meta,protocol_version=2)
    meta['metrics'] = score
    path=out/'runs'/group/f'dt{dt:g}'/b.name/(case+'.npz')
    save_trace(path,tr,meta)
    path.with_suffix('.xml').write_text(xml)
    np.save(path.with_suffix('.timing.npy'),timings)
    return dict(group=group,button=b.name,dt=dt,case=case,n_steps=n,
                trace=str(path.relative_to(out)),metrics=score,
                step_us_mean=float(np.mean(timings)),step_us_median=float(np.median(timings)),step_us_p90=float(np.percentile(timings,90)),
                forward_count_mean=float(np.mean(tr['forward_count'])),forward_count_median=float(np.median(tr['forward_count'])),forward_count_p90=float(np.percentile(tr['forward_count'],90)),forward_count_max=int(np.max(tr['forward_count'])),
                warning_count=sum(int(w.number) for w in d.warning),
                stop_work=float(np.sum(tr['stop_force']*(tr['q']-tr['q_start']))),
                max_stop_force=float(np.max(np.abs(tr['stop_force']))))


def built_forward_cost(out, steps=12000):
    path = resource_root()/'mujoco/full_controls/scene_fixed.xml'
    m = mj.MjModel.from_xml_path(str(path))
    d = mj.MjData(m)
    # Fixed neutral state, no stepping: report-only cost of full forward, not
    # a claim to have installed the scalar predictor on this many-DOF model.
    samples=np.empty(steps)
    for i in range(steps+1000):
        start=time.perf_counter_ns()
        mj.mj_forward(m,d)
        elapsed=(time.perf_counter_ns()-start)/1000
        if i>=1000:samples[i-1000]=elapsed
    np.save(out/'built_forward_us.npy',samples)
    result=dict(scene='mujoco/full_controls/scene_fixed.xml',scene_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                nq=m.nq,nv=m.nv,nbody=m.nbody,ngeom=m.ngeom,nu=m.nu,ncon=int(d.ncon),nefc=int(d.nefc),
                samples=steps,warmup=1000,core=next(iter(os.sched_getaffinity(0))),
                mean_us=float(np.mean(samples)),median_us=float(np.median(samples)),p90_us=float(np.percentile(samples,90)),
                state='fixed built-model neutral state; repeated full mj_forward; no physics advance, no L3 callback installed',
                warnings=[int(w.number) for w in d.warning])
    (out/'built_forward_cost.json').write_text(json.dumps(result,indent=2))
    return result


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',type=Path,default=Path('build/experiments/snap_phase2/mujoco/m5'))
    ap.add_argument('--groups',nargs='+',choices=GROUPS,default=list(GROUPS))
    ap.add_argument('--cost-only',action='store_true')
    args=ap.parse_args()
    if len(os.sched_getaffinity(0))!=1:raise RuntimeError('Pin this experiment to one CPU')
    args.output.mkdir(parents=True,exist_ok=True)
    if args.cost_only:
        print(json.dumps(built_forward_cost(args.output)));return
    frozen=args.output.parent/'REVIEW_CONFIG.json'
    manifest=dict(mujoco=mj.__version__,distribution_version=version('mujoco'),python=platform.python_version(),numpy=np.__version__,
                  platform=platform.platform(),machine=platform.machine(),affinity=sorted(os.sched_getaffinity(0)),
                  groups=args.groups,point_cases=list(CASES),probe_cases=list(PROBE_CASES),
                  frozen_review_config_sha256=hashlib.sha256(frozen.read_bytes()).hexdigest(),
                  sources={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for folder in ('experiments/common/snap_prototype','experiments/mujoco/snap_prototype') for p in Path(folder).rglob('*') if p.is_file() and p.suffix in ('.py','.json','.c')})
    (args.output/'manifest.json').write_text(json.dumps(manifest,indent=2))
    rows=[]
    for cases in (CASES,PROBE_CASES):
        for group in args.groups:
            for name in BUTTONS:
                for dt in (.001,.004):
                    for case in cases:
                        row=run_case(button(name),case,dt,group,args.output)
                        rows.append(row)
                        (args.output/'results.json').write_text(json.dumps(rows,indent=2))
                    failed=sum(not r['metrics']['pass'] for r in rows if r['group']==group and r['button']==name and r['dt']==dt)
                    print(group,name,dt,'cases',len(cases),'failed so far',failed,flush=True)
    print(json.dumps(dict(runs=len(rows),failures=sum(not r['metrics']['pass'] for r in rows))))


if __name__=='__main__':
    main()
