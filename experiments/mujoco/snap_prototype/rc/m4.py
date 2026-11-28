"""M4 executable branch and trajectory verification; stop if implicit gate fails."""
import argparse
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from experiments.common.snap_prototype.protocol import BUTTONS, button, branch_linear, branch_force, load_profile
from experiments.common.snap_prototype.reference import save_trace
from experiments.mujoco.snap_prototype.run_mujoco import build, set_branch
from .affine import build_affine, update_relay, model_fingerprint


def residual_control(out):
    """Separate the metric PCG residual floor from Newton tolerance effects."""
    b = button('Dpad_up')
    h = .004
    k, star = branch_linear(b, 0)
    rows = []
    for residual in (1e-9, 1e-8, 3e-8, 4e-8, 1e-7):
        values = {}
        for name, builder in (('affine', build_affine), ('spring', build)):
            m, d, _, _ = builder(b, h)
            d.qpos[0] = .4*b.T
            d.qfrc_applied[0] = k*(d.qpos[0]-star)+residual
            mj.mj_step(m, d)
            values[name] = dict(qacc=float(d.qacc[0]), qacc_smooth=float(d.qacc_smooth[0]), residual=float(d.qfrc_smooth[0]))
        rows.append(dict(added_generalized_force=residual, expected_qacc=residual/(b.inertia+h*b.damping+h*h*k), **values))
    (out/'residual_threshold_control.json').write_text(json.dumps(rows, indent=2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco/m4'))
    ap.add_argument('--trajectory-tolerance', type=float)
    args = ap.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    gates, comparisons, shared_data = [], [], []
    for name in BUTTONS:
        b = button(name)
        branches = [branch_linear(b, z) for z in (0, 1)]
        for dt in (.001, .004):
            m, d, _, settings = build_affine(b, dt)
            signature = model_fingerprint(m)
            assert m.opt.solver == mj.mjtSolver.mjSOL_NEWTON
            assert not m.actuator_forcelimited[0]
            assert m.jnt_stiffness[0] == 0 and m.dof_damping[0] == b.damping
            # Native derivative must be in this very step, not only at equilibrium.
            for z in (0, 1):
                mj.mj_resetData(m, d)
                d.qpos[0], d.ctrl[0] = .4*b.T, z
                k, star = branches[z]
                load = k*(d.qpos[0]-star)+.01*b.Fp
                expected = dt*.01*b.Fp/(b.inertia+dt*b.damping+dt*dt*k)
                d.qfrc_applied[0] = load
                q0 = float(d.qpos[0])
                mj.mj_step(m, d)
                err = abs(float(d.qvel[0])-expected)
                force_error = abs(float(d.qfrc_actuator[0])+branch_force(b, z, q0))
                row = dict(button=name, dt=dt, z=z, expected_v=expected, measured_v=float(d.qvel[0]),
                           implicit_velocity_error=err, force_error=force_error,
                           effective_metric=float(d.qH[0]), expected_metric=b.inertia+dt*b.damping+dt*dt*k,
                           settings=settings)
                assert err < 1e-11 and force_error < 1e-12*b.Fp, row
                assert abs(d.qH[0]-row['expected_metric']) < 1e-12*row['expected_metric']
                gates.append(row)
            # Same model, two independent mjData, interleaved H/L equilibria.
            ds = [mj.MjData(m), mj.MjData(m)]
            ds[1].qpos[0], ds[1].ctrl[0] = b.T, 1
            loads = [.6*b.Fp, .55*b.Fp]
            tr = [dict(t=np.arange(round(2/dt))*dt, q=[], v=[], z=[], P_cmd=[], P_meas=[]) for _ in ds]
            for _ in range(round(2/dt)):
                for j, data in enumerate(ds):
                    z = update_relay(data, b)
                    data.qfrc_applied[0] = loads[j]
                    mj.mj_step(m, data)
                    for key, value in dict(q=data.qpos[0], v=data.qvel[0], z=z, P_cmd=loads[j], P_meas=data.qfrc_applied[0]).items():
                        tr[j][key].append(value)
            for z in (0, 1):
                k, star = branches[z]
                target = star+loads[z]/k
                error = abs(float(ds[z].qpos[0])-target)/b.T
                row = dict(button=name, dt=dt, z=z, target=target, final_q=float(ds[z].qpos[0]), error_over_T=error, final_z=int(ds[z].ctrl[0]))
                assert error < .01 and row['final_z'] == z, row
                shared_data.append(row)
                save_trace(out/'equilibria'/f'{name}_{dt:g}_{z}.npz', tr[z], dict(backend='mujoco', dt=dt, button=name, z0=z, q0=b.T if z else 0, v0=0))
            assert model_fingerprint(m) == signature
            # Authorized control reproduces Phase 1 per-step joint-spring writes.
            for click in (False, True):
                for case in ('C1_ramp', 'C4_tap'):
                    am, ad, axml, _ = build_affine(b, dt, click=click)
                    sm, sd, sxml, _ = build(b, dt, group='click_limit' if click else 'MuJoCo_main', dpad_margin_rad=1e-6)
                    if args.trajectory_tolerance is not None:
                        am.opt.tolerance = sm.opt.tolerance = args.trajectory_tolerance
                    p = load_profile(case, b, dt)
                    traces = [dict(t=p.t, P_cmd=p.P, P_meas=p.P.copy(), q=np.zeros(p.n_steps), v=np.zeros(p.n_steps), z=np.zeros(p.n_steps, dtype=int)) for _ in (0, 1)]
                    z_spring = 0
                    for i in range(p.n_steps):
                        z_affine = update_relay(ad, b)
                        if z_spring == 0 and sd.qpos[0] >= b.q_p:
                            z_spring = 1
                        elif z_spring == 1 and sd.qpos[0] <= b.q_r:
                            z_spring = 0
                        set_branch(sm, branches, z_spring)
                        for model, data, trace, z in ((am, ad, traces[0], z_affine), (sm, sd, traces[1], z_spring)):
                            data.qfrc_applied[0] = p.P[i]
                            mj.mj_step(model, data)
                            trace['q'][i], trace['v'][i], trace['z'][i] = data.qpos[0], data.qvel[0], z
                    dq = float(np.max(np.abs(traces[0]['q']-traces[1]['q']))/b.T)
                    dz = int(np.max(np.abs(traces[0]['z']-traces[1]['z'])))
                    row = dict(button=name, dt=dt, case=case, response='click' if click else 'default', max_dq_over_T=dq, max_dz=dz,
                               max_dv=float(np.max(np.abs(traces[0]['v']-traces[1]['v']))))
                    comparisons.append(row)
                    for kind, trace, xml in zip(('affine', 'spring'), traces, (axml, sxml)):
                        path = out/'trajectories'/row['response']/name/f'dt{dt:g}'/(case+'_'+kind+'.npz')
                        save_trace(path, trace, dict(backend='mujoco', dt=dt, button=name, q0=0, v0=0, z0=0))
                        path.with_suffix('.xml').write_text(xml)
                    assert np.isfinite(dq) and dz == 0, row
                    assert not any(w.number for w in ad.warning)
    result = dict(pass_gate=True, trajectory_tolerance=args.trajectory_tolerance, implicit_checks=gates, A3_equilibria=shared_data, trajectory_comparisons=comparisons,
                  max_dq_over_T=max(r['max_dq_over_T'] for r in comparisons), max_dz=max(r['max_dz'] for r in comparisons),
                  max_equilibrium_error_over_T=max(r['error_over_T'] for r in shared_data),
                  interpretation='Actuator and joint stiffness use different native assembly paths; compare tight-tolerance control before attributing differences. No changed relay events.')
    (out/'verification.json').write_text(json.dumps(result, indent=2))
    residual_control(out)
    print(json.dumps({k:result[k] for k in ('pass_gate','max_dq_over_T','max_dz','max_equilibrium_error_over_T')}))


if __name__ == '__main__':
    main()
