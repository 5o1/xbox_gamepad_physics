"""Minimal RC1/RC2 interventions; original frozen metrics for C1 and C4 only.

No renderer, engine changes, environment installs, or physical parameter tuning.
All native array samples are frame-end reads, never claimed as substep samples.
"""
import argparse
import ctypes
import gc
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
from experiments.common.snap_prototype import metrics, protocol
from ..model import Adapter, Model
from ..reproduce_map import fixed_point
from ..run_sapien import save_json


CANDIDATES = {
    'baseline': {},
    'cfm0': {'cfm': 0.0},
    'pgs': {'tgs': False},
    'tgs_1_1': {'iterations': (1, 1)},
    'tgs_64_16': {'iterations': (64, 16)},
    'tgs_255_64': {'iterations': (255, 64)},
    'acceleration_matched': {'mode': 'acceleration'},
    'implicit_target_control': {'implicit': True},
    'cfm001': {'cfm': .001},
    'cfm005': {'cfm': .005},
    'ext_iter_attempt': {'ext': True},
    'point_api': {'path': 'point'},
    'wrench_api': {'path': 'wrench'},
    'pgs_point': {'tgs': False, 'path': 'point'},
    'tgs_1_1_point': {'iterations': (1, 1), 'path': 'point'},
}


class Native(Adapter):
    def __init__(self, path):
        super().__init__(path)
        self.lib.rc_scene_flags.argtypes = [ctypes.c_size_t, ctypes.c_int]
        self.lib.rc_scene_flags.restype = ctypes.c_uint
        self.lib.rc_mass.argtypes = [ctypes.c_size_t]
        self.lib.rc_mass.restype = ctypes.c_double

    def flags(self, link, enable=-1):
        return self.lib.rc_scene_flags(link._physx_pointer, enable)

    def mass(self, link):
        return self.lib.rc_mass(link._physx_pointer)


def create(btn, dt, candidate, urdf, adapter):
    cfg = CANDIDATES[candidate]
    m = Model(btn, dt, 'main', urdf, adapter,
              enable_tgs=cfg.get('tgs', True), iterations=cfg.get('iterations'))
    if 'cfm' in cfg:
        adapter.set_cfm(m.link, cfg['cfm'])
    if cfg.get('ext'):
        adapter.flags(m.link, 1)
    return m


def step(m, cfg, z, load, path):
    k, target = protocol.branch_linear(m.btn, z)
    mode = cfg.get('mode', 'force')
    scale = m.btn.inertia if mode == 'acceleration' else 1.0
    m.joint.set_drive_properties(k / scale, m.btn.damping / scale,
                                 force_limit=1e6, mode=mode)
    m.joint.set_drive_target(target + load / k if cfg.get('implicit') else target)
    m.joint.set_drive_velocity_target(0)
    m.art.set_qf([0])
    if cfg.get('implicit'):
        measured = k * (float(m.joint.get_drive_target()[0]) - target)
    elif path == 'qf':
        m.art.set_qf([load])
        measured = float(m.art.get_qf()[0])
    else:
        transform = m.link.entity.pose.to_transformation_matrix()
        rotation, origin = transform[:3, :3], transform[:3, 3]
        if m.btn.kind == 'prismatic':
            force, point = rotation[:, 0] * load, origin
            measured = float(force @ rotation[:, 0])
        else:
            point = origin + rotation @ m.load_point
            force = rotation @ m.press * (load / m.btn.lever_m)
            measured = float(np.cross(point - origin, force) @ rotation[:, 0])
        if path == 'point':
            m.link.add_force_at_point(force, point)
        elif path == 'wrench':
            com = origin + rotation @ m.inertial['com']
            m.link.add_force_torque(force, np.cross(point - com, force))
        else:
            raise ValueError(path)
    started = time.perf_counter_ns()
    m.scene.step()
    elapsed_us = (time.perf_counter_ns() - started) / 1000
    native = m.adapter.read(m.link)
    return dict(q=float(m.art.get_qpos()[0]), v=float(m.art.get_qvel()[0]),
                P_meas=measured, z=z, drive_force=float(native[4] / m.dt),
                limit_impulse=float(native[10] + native[11]), native=native,
                scene_step_us=elapsed_us)


def run_one(a, adapter, candidate, name, dt, case, path='qf'):
    cfg = CANDIDATES[candidate]
    btn = protocol.button(name, a.urdf)
    m = create(btn, dt, candidate, a.urdf, adapter)
    is_eq = case.startswith('RC1')
    if is_eq:
        z = int(case.endswith('L'))
        loads = np.full(round(2.0 / dt), (.55 if z else .6) * btn.Fp)
    elif case.startswith('RC2'):
        z = 1
        factor = 2.0 if case.endswith('tap') else 1.5 * protocol.branch_force(btn, 1, btn.T) / btn.Fp
        loads = np.full(round(.3 / dt), factor * btn.Fp)
    else:
        profile = protocol.load_profile(case, btn, dt)
        loads, z = profile.P, 0
    q0 = btn.T if (is_eq and z == 1) or case.startswith('RC2') else 0.0
    m.art.set_qpos([q0])
    relay = protocol.Relay(btn)
    arrays = {key: [] for key in ('q', 'v', 'P_meas', 'z', 'drive_force',
                                  'limit_impulse', 'native', 'scene_step_us')}
    for load in loads:
        if case.startswith('C'):
            z = relay.update(float(m.art.get_qpos()[0]))
        result = step(m, cfg, z, float(load), path)
        for key, value in result.items():
            arrays[key].append(value)
    tr = {key: np.asarray(value) for key, value in arrays.items()}
    tr.update(t=np.arange(len(loads)) * dt, P_cmd=loads)
    stem = Path(candidate) / f'dt{round(1000*dt)}' / name / f'{case}_{path}'
    (a.output / stem).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed((a.output / stem).with_suffix('.npz'), **tr)
    meta = m.metadata()
    meta.update(candidate=candidate, case_id=case, path=path, q0=q0,
                affinity=sorted(os.sched_getaffinity(0)),
                scene_flags=adapter.flags(m.link),
                load_application=('drive target control, qf=0; not an independent external load'
                                  if cfg.get('implicit') else path),
                raw_trace=str(stem.with_suffix('.npz')),
                scene_step_median_us=float(np.median(tr['scene_step_us'])),
                max_command_readback_error_over_Fp=float(np.max(np.abs(loads-tr['P_meas'])) / btn.Fp),
                friction=float(m.joint.get_friction()),
                friction_params=[float(x) for x in m.joint.get_friction_params()],
                native_fields=['link', 'constraint', 'limit', 'dof', 'driveImpulse',
                               'driveMaxImpulse', 'response', 'recipResponse', 'linkCfm',
                               'parentCfm', 'lowImpulse', 'highImpulse', 'solverQ',
                               'solverV', 'solverNewV', 'cfmScale'])
    tail = round(.25 / dt) if is_eq else min(round(.1 / dt), len(loads))
    meta.update(q_tail_mean_over_T=float(np.mean(tr['q'][-tail:]) / btn.T),
                q_tail_min_over_T=float(np.min(tr['q'][-tail:]) / btn.T),
                q_tail_max_over_T=float(np.max(tr['q'][-tail:]) / btn.T),
                q_min_over_T=float(np.min(tr['q']) / btn.T),
                max_tail_limit_impulse=float(np.max(np.abs(tr['limit_impulse'][-tail:]))),
                tail_native_mean=np.mean(tr['native'][-tail:], axis=0).tolist())
    if is_eq:
        k, target = protocol.branch_linear(btn, z)
        expected = target + float(loads[0]) / k
        state, trajectory = fixed_point(btn, z, float(loads[0]), dt, m.iterations[0])
        meta.update(expected_q_over_T=expected / btn.T,
                    error_over_T=float(np.max(np.abs(tr['q'][-tail:] - expected)) / btn.T),
                    map_q_over_T=float(state[0] / btn.T),
                    map_delta_over_T=float(abs(np.mean(tr['q'][-tail:]) - state[0]) / btn.T),
                    map_substep_min_over_T=float(min(trajectory) / btn.T),
                    map_substep_max_over_T=float(max(trajectory) / btn.T),
                    map_applicable=bool(cfg.get('tgs', True) and not cfg.get('implicit')
                                        and min(trajectory) >= 0 and max(trajectory) <= btn.T
                                        and meta['max_tail_limit_impulse'] == 0),
                    pass_gate=bool(np.max(np.abs(tr['q'][-tail:] - expected)) <= .01 * btn.T))
    elif case.startswith('RC2'):
        meta.update(pass_frame_end=bool(np.all(tr['q'] >= .99 * btn.T)),
                    in_frame_observation='unavailable: final solver arrays only, no iteration hook')
    else:
        meta.update(phases=profile.phases, metrics=metrics.evaluate(tr, btn, case, dt, meta))
    save_json((a.output / stem).with_suffix('.json'), meta)
    m.close()
    del m, tr
    gc.collect()
    return meta


def capabilities(a, adapter):
    from ..inspect_api import inspect_api
    evidence = inspect_api()
    btn = protocol.button('A', a.urdf)
    m = create(btn, .001, 'baseline', a.urdf, adapter)
    before = adapter.flags(m.link)
    after = adapter.flags(m.link, 1)
    evidence.update(flags_before=before, flags_after_set_true=after,
                    ext_bit=1 << 16, ext_readback=bool(after & (1 << 16)),
                    mutability='excluded from exact 5.6.1 eMUTABLE_FLAGS; release setter effect must be measured')
    m.close()
    save_json(a.output / 'capabilities.json', evidence)
    print('capabilities', before, after, flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--stage', choices=('capabilities', 's1', 'ladder'), required=True)
    p.add_argument('--candidates', nargs='+', choices=CANDIDATES)
    p.add_argument('--index-name', default=None)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    adapter = Native(a.library)
    if a.stage == 'capabilities':
        capabilities(a, adapter)
        return
    candidates = a.candidates or (['baseline', 'cfm0'] if a.stage == 's1' else list(CANDIDATES))
    index_name = a.index_name or a.stage
    rows = []
    for candidate in candidates:
        for dt in (.001, .004):
            for name in protocol.BUTTONS:
                paths = ['qf', 'point'] if a.stage == 's1' else [CANDIDATES[candidate].get('path', 'qf')]
                for path in paths:
                    for case in ('RC1_H', 'RC1_L', 'RC2_bottom', 'RC2_tap'):
                        rows.append(run_one(a, adapter, candidate, name, dt, case, path))
                if a.stage == 'ladder':
                    for case in ('C1_ramp', 'C4_tap'):
                        rows.append(run_one(a, adapter, candidate, name, dt, case, paths[0]))
                save_json(a.output / f'{index_name}_index.json', rows)
                subset = rows[-(8 if a.stage == 's1' else 6):]
                print(candidate, dt, name,
                      [(r['case_id'], round(r['q_tail_mean_over_T'], 6)) for r in subset], flush=True)
    sources = [*Path('experiments/robotwin/snap_prototype').rglob('*.py'),
               *Path('experiments/robotwin/snap_prototype').rglob('*.cpp'),
               *Path('experiments/common/snap_prototype').glob('*')]
    save_json(a.output / f'{index_name}_executed_source.json',
              {str(f): hashlib.sha256(f.read_bytes()).hexdigest() for f in sources if f.is_file()})


if __name__ == '__main__':
    main()
