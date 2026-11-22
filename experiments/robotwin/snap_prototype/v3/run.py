"""Execute registered V0/V1/V2/V3 gates around the existing v2 case runner."""
import argparse
from contextlib import ExitStack
import gc
import hashlib
import json
import os
from pathlib import Path
import time
from unittest.mock import patch

import numpy as np
import sapien

from experiments.common.snap_prototype import protocol
from ..rc.full_v2 import V2Model, case_run
from ..rc.rc4 import contact_readback
from ..rc.run import Native
from ..rc4b.matrix import ExperimentModel
from ..run_sapien import save_json
from .presser import CriticalGate, Fingertip, FingertipModel, ControlModel, configuration_readback, policy


def launch_receipt():
    return dict(affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
                loadavg=list(os.getloadavg()), CUDA_VISIBLE_DEVICES=os.environ.get('CUDA_VISIBLE_DEVICES'),
                time_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()))


def run_v0(a, adapter):
    rows = []
    for dt in a.dt:
        for name in a.buttons:
            for radius in (.004, .007):
                btn = protocol.button(name, a.urdf)
                m = V2Model(btn, dt, 'main', a.urdf, adapter,
                    scene_options={'enable_external_forces_every_iteration': True})
                initial = -.0001/(btn.lever_m or 1.)
                finger = Fingertip(m, radius, initial)
                finger.geometry_check(initial)
                row = dict(button=name, dt=dt, radius_m=radius,
                           readback=configuration_readback(m, finger))
                rows.append(row)
                save_json(a.output/'readbacks.json', rows)
                m.close()
                if not row['readback']['pass_gate']:
                    raise CriticalGate(f'V0 {name} {dt} radius {radius}: {row["readback"]["failures"]}')
                del m, finger
                gc.collect()
    save_json(a.output/'summary.json', dict(gate='V0', pass_gate=True, cells=len(rows)))


def run_v1(a, adapter):
    old = json.loads((a.reference/'revision1/r1/fingertip_index.json').read_text())
    rows = []
    for dt in a.dt:
        for name in a.buttons:
            btn = protocol.button(name, a.urdf)
            k, star = protocol.branch_linear(btn, 0)
            e, target = .3*btn.T, star+.3*btn.T
            m = V2Model(btn, dt, 'main', a.urdf, adapter,
                scene_options={'enable_external_forces_every_iteration': True})
            m.joint.set_limits([[-10*btn.T, 10*btn.T]])
            m.art.set_qpos([target])
            m.art.set_qvel([0.])
            m.set_drive(0., star)
            m.joint.set_drive_properties(0., 0., force_limit=1e6, mode='force')
            m.scene.step()
            mass = adapter.mass(m.link)
            m.art.set_qpos([target])
            m.art.set_qvel([0.])
            m.set_drive(k, star)
            finger = Fingertip(m, .004, target)
            readback = configuration_readback(m, finger)
            if not readback['pass_gate']:
                save_json(a.output/'failed_readback.json', readback)
                raise CriticalGate(f'V1 configuration: {readback["failures"]}')
            arrays = {key: [] for key in ('q','v','F','contact_count','drive_force','finger_q',
                                          'finger_drive_force','sphere_center_error_m')}
            for _ in range(round(.5/dt)):
                m.art.set_qf([0.])
                finger.command_position(target)
                m.scene.step()
                force, count, _, _ = contact_readback(m)
                values = [float(m.art.get_qpos()[0]), float(m.art.get_qvel()[0]), force, count,
                    float(adapter.read(m.link)[4]/dt), float(finger.art.get_qpos()[0]),
                    float(adapter.read(finger.link)[4]/dt),
                    float(np.linalg.norm(np.asarray(finger.link.entity.pose.p)-finger.center(target)))]
                for key, value in zip(arrays, values):
                    arrays[key].append(value)
            tr = {key: np.asarray(value) for key, value in arrays.items()}
            tr['t'] = (np.arange(round(.5/dt))+1)*dt
            tail = tr['t'] > .4+1e-12
            F, q = float(np.mean(tr['F'][tail])), float(np.mean(tr['q'][tail]))
            ratio_q = F/(k*(q-star))
            reference = next(r for r in old if r['button'] == name and r['dt'] == dt and
                r['actual_iterations'] == list(policy(dt)) and r['depth_over_T'] == .3)
            row = dict(button=name, dt=dt, iterations=list(policy(dt)), depth_over_T=.3,
                branch='H', relay=False, H_reference=star, k=k, target_q=target,
                limits=[-10*btn.T,10*btn.T], hold_s=.5, tail_s=[.4,.5], tail_samples=int(tail.sum()),
                F_steady=F, mean_q=q, ratio_q=ratio_q, ratio_command=F/(k*e),
                depth_error_percent_T=(q-target)/btn.T*100,
                pass_gate=bool(abs(ratio_q-1) <= .002), free_mass=mass,
                readback=readback, reference_ratio_q=reference['ratio_q'],
                delta_ratio_q=ratio_q-reference['ratio_q'],
                delta_F=F-reference['F_steady'],
                delta_depth_error_percent_T=(q-target)/btn.T*100-reference['q_error_percent_T'],
                reference_comparability='Same prismatic path parameters, different coordinate origin' if btn.kind == 'prismatic' else 'New revolute path; historical fingertip was prismatic')
            dest = a.output/f'dt{round(dt*1000)}'/name
            dest.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(str(dest)+'.npz', **tr)
            save_json(Path(str(dest)+'.json'), row)
            rows.append(row)
            save_json(a.output/'index.json', rows)
            print('V1', name, dt, ratio_q, row['pass_gate'], flush=True)
            m.close()
            if not row['pass_gate']:
                raise CriticalGate(f'V1 {name} {dt}: ratio_q={ratio_q}')
            del m, finger
            gc.collect()
    save_json(a.output/'summary.json', dict(gate='V1', pass_gate=True, cells=len(rows), verdict='absent'))


def differences(new, old, path='metrics'):
    """Compare registered criterion trees, including all K1/K5/K6 quantities."""
    result = []
    if isinstance(old, dict):
        for key, value in old.items():
            if key not in new:
                result.append(dict(path=f'{path}.{key}', old=value, new='MISSING'))
            else:
                result.extend(differences(new[key], value, f'{path}.{key}'))
    elif isinstance(old, list):
        if len(new) != len(old):
            result.append(dict(path=path, old=old, new=new))
        else:
            for i, (n, o) in enumerate(zip(new, old)):
                result.extend(differences(n, o, f'{path}[{i}]'))
    elif isinstance(old, (int,float)) and not isinstance(old, bool):
        if not np.isclose(new, old, rtol=1e-9, atol=1e-12, equal_nan=True):
            result.append(dict(path=path, old=old, new=new))
    elif new != old:
        result.append(dict(path=path, old=old, new=new))
    return result


def run_matrix(a, adapter):
    reference = json.loads((a.reference/'revision1/matrix/baseline_index.json').read_text())
    references = {(r['button'],r['dt'],r['case_id']):r for r in reference}
    held, rows, comparisons = {}, [], []
    def factory(btn, dt, candidate, args, native):
        cls = FingertipModel if a.stage == 'v3' else ControlModel
        held['model'] = cls(btn, dt, 'baseline', args.urdf, native)
        return held['model']
    cases = a.cases or (protocol.CASES if a.stage == 'v2-point' else protocol.PROBE_CASES)
    # The frozen loop's final metadata calls actor-style getters. These two
    # temporary methods only forward link readback to its articulation.
    with ExitStack() as context:
        linktype = sapien.physx.PhysxArticulationLinkComponent
        for suffix in ('position', 'velocity'):
            name = f'get_solver_{suffix}_iterations'
            def getter(link, method=name):
                return getattr(link.articulation, method)()
            context.enter_context(patch.object(linktype, name, getter, create=True))
        for dt in a.dt:
            for name in a.buttons:
                for case in cases:
                    row = case_run(a, adapter, 'baseline', name, dt, case, model_factory=factory)
                    m = held.pop('model')
                    row['v3_stage'] = a.stage
                    row['registered_protocol_id'] = 'snap-prototype-20261122-v3'
                    row['metric_semantics_version'] = 2
                    row['configuration_readback'] = row.get('v0_readback', dict(
                        wheel=row['versions']['sapien'], flag=row['external_force_flag_readback'],
                        gamepad_iterations=row['actual_iterations'], gamepad_cfm=row['cfm_scale'],
                        compensation=m.factors['compensate'], presser_type='retired kinematic' if case.startswith('C5') else None))
                    dest = a.output/row['raw_trace']
                    timing = np.asarray(m.step_times)
                    np.savez_compressed(str(dest.with_suffix(''))+'.controller.npz',
                                        gains=np.asarray(m.gains), timing_ns=timing)
                    if a.stage == 'v3':
                        samples = np.asarray(m.finger_samples)
                        tr = np.load(dest)
                        loading = (tr['t'] >= row['phases']['loading'][0]) & (tr['t'] < row['phases']['loading'][1])
                        inside = (tr['probe_s'] >= 0) & (tr['probe_s'] <= m.btn.T)
                        tracking = samples[:,2]
                        row['fingertip_report_only'] = dict(
                            max_error_m=float(np.max(tracking)), rms_error_m=float(np.sqrt(np.mean(tracking**2))),
                            loading_max_error_m=float(np.max(tracking[loading])),
                            loading_rms_error_m=float(np.sqrt(np.mean(tracking[loading]**2))),
                            contact_count_inside_min=int(np.min(samples[inside,3])),
                            contact_count_inside_max=int(np.max(samples[inside,3])),
                            max_abs_drive_force=float(np.max(np.abs(samples[:,4]))),
                            min_q_over_T=float(np.min(tr['q'])/m.btn.T),
                            sample_fields=['command','finger_q','center_error_m','contact_count','drive_force','target_readback','velocity_target_readback'])
                        np.savez_compressed(str(dest.with_suffix(''))+'.fingertip.npz', samples=samples)
                        row['frozen_loop_load_application_label'] = row['load_application']
                        row['load_application'] = 'Articulation-link sphere contact; frozen generalized impulse/dt measurement'
                    else:
                        old = references[(name,dt,case)]
                        diff = differences(row['metrics'], old['metrics'])
                        comparisons.append(dict(button=name,dt=dt,case_id=case,differences=diff,
                            reference_raw_trace=old['raw_trace'], new_raw_trace=row['raw_trace']))
                        save_json(a.output/'reproduction.json', comparisons)
                    save_json(Path(str(dest.with_suffix(''))+'.json'), row)
                    rows.append(row)
                    save_json(a.output/'index.json', rows)
                    if a.stage != 'v3' and diff:
                        save_json(a.output/'critical_failure.json', dict(button=name,dt=dt,case_id=case,differences=diff))
                        raise CriticalGate(f'{a.stage}: {name} {dt} {case}: {diff[0]}')
                    del m
                    gc.collect()
    save_json(a.output/'summary.json', dict(stage=a.stage, cells=len(rows),
        passed=sum(r['metrics']['pass'] for r in rows), reproduction_gate=True if a.stage != 'v3' else None))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--stage', choices=('v0','v1','v2-point','v2-kinematic','v3'), required=True)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--reference', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--buttons', nargs='+', default=protocol.BUTTONS, choices=protocol.BUTTONS)
    p.add_argument('--dt', nargs='+', type=float, default=(.001,.004), choices=(.001,.004))
    p.add_argument('--cases', nargs='+', choices=protocol.CASES+protocol.PROBE_CASES)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    save_json(a.output/'launch.json', launch_receipt())
    sources = {str(f):hashlib.sha256(f.read_bytes()).hexdigest()
        for top in ('experiments/common/snap_prototype','experiments/robotwin/snap_prototype','src','tests/acceptance')
        for f in Path(top).rglob('*') if f.is_file() and f.suffix in ('.py','.json','.cpp')}
    save_json(a.output/'sources.json', sources)
    adapter = Native(a.library)
    try:
        if a.stage == 'v0':
            run_v0(a, adapter)
        elif a.stage == 'v1':
            run_v1(a, adapter)
        else:
            run_matrix(a, adapter)
    except Exception as exc:
        save_json(a.output/'stop.json', dict(type=type(exc).__name__,message=str(exc),stage=a.stage))
        raise


if __name__ == '__main__':
    main()
