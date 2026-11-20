"""Registered static-hold mechanism check; no production or engine changes.

The kinematic prerequisite is intentionally a separate stage. A failed registered
judgment stops Task R before constructing other presser paths or testing fixes.
"""
import argparse
import gc
import hashlib
import importlib.metadata
import os
from pathlib import Path
import time

import numpy as np
import sapien

from experiments.common.snap_prototype import protocol
from ..rc.full_v2 import V2Model
from ..rc.rc4 import contact_readback
from ..rc.run import Native
from ..run_sapien import save_json


GRID = ((.001, 10, 1), (.001, 32, 1), (.004, 64, 16), (.004, 128, 16))
DEPTHS = (.1, .3, .6)


def judgment(ratio, x):
    confirmed = abs(ratio-x) <= .25*(1-x)+.002
    absent = abs(ratio-1) <= .002
    return dict(confirmed=confirmed, absent=absent,
                judgment='confirmed' if confirmed else 'absent' if absent else 'mixed',
                confirmation_tolerance=.25*(1-x)+.002,
                confirmation_margin=.25*(1-x)+.002-abs(ratio-x))


def run_cell(a, adapter, name, dt, pos, vel, depth, path):
    btn = protocol.button(name, a.urdf)
    k, star = protocol.branch_linear(btn, 0)
    e, target = depth*btn.T, star+depth*btn.T
    m = V2Model(btn, dt, 'main', a.urdf, adapter, iterations=(pos, vel),
                scene_options={'enable_external_forces_every_iteration': True})
    m.joint.set_limits([[-10*btn.T, 10*btn.T]])
    m.art.set_qpos([target])
    m.art.set_qvel([0.])
    m.set_drive(0., star)
    # Initialize PhysX's articulation data with no drive, damping or loads.
    m.joint.set_drive_properties(0., 0., force_limit=1e6, mode='force')
    m.scene.step()
    mass = adapter.mass(m.link)  # PxArticulation::computeMassMatrix: 1 x 1.
    r = 1./mass
    h = dt/pos
    ar = h*(h*k+btn.damping)*r
    x = 1./(1.+ar)
    m.art.set_qpos([target])
    m.art.set_qvel([0.])
    m.set_drive(k, star)
    if path == 'kinematic':
        m.create_probe(.004)
        center = m.arc(target)[0] if btn.kind == 'revolute' else m.load_point+m.press*(target-m.radius)
        m.probe.entity.set_pose(sapien.Pose(center))
        m.move_probe(target)
    fields = ('q', 'v', 'F', 'contact_count', 'separation_min', 'separation_max',
              'drive_force', 'native_response', 'limit_impulse', 'wall_ns', 'cpu_ns')
    arrays = {key: [] for key in fields}
    steps = round(.5/dt)
    for _ in range(steps):
        m.art.set_qf([k*e if path == 'qf' else 0.])
        if path == 'kinematic':
            m.move_probe(target)
        wall, cpu = time.perf_counter_ns(), time.process_time_ns()
        m.scene.step()
        wall, cpu = time.perf_counter_ns()-wall, time.process_time_ns()-cpu
        native = adapter.read(m.link)
        force, count, sepmin, sepmax = contact_readback(m) if path == 'kinematic' else (k*e, 0, 0., 0.)
        values = (float(m.art.get_qpos()[0]), float(m.art.get_qvel()[0]), force,
                  count, sepmin, sepmax, float(native[4]/dt), float(native[6]),
                  float(native[10]+native[11]), wall, cpu)
        for key, value in zip(fields, values):
            arrays[key].append(value)
    tr = {key: np.asarray(value) for key, value in arrays.items()}
    tr['t'] = (np.arange(steps)+1)*dt
    tail = tr['t'] > .4+1e-12
    ratio = float(np.mean(tr['F'][tail])/(k*e))
    stem = Path(path)/f'dt{dt:g}_p{pos}v{vel}'/name/f'e{depth:g}'
    dest = a.output/stem
    dest.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(str(dest)+'.npz', **tr)
    row = m.metadata()
    row.update(path=path, depth_over_T=depth, branch='H', relay=False,
               q0=target, v0=0., hold_seconds=.5, limits=[-10*btn.T, 10*btn.T],
               sphere_radius_m=.004 if path == 'kinematic' else None,
               target_q=target, branch_reference=star, e=e, nominal_k=k,
               free_mass_matrix=[[mass]], free_inverse_mass_matrix=[[r]],
               mass_matrix_method='Existing read-only rc_mass: createCache, commonInit, computeMassMatrix; fixed base, one DOF; invert scalar M[0,0]. No inertia substitution.',
               h=h, ar=ar, x_pred=x, ratio=ratio,
               F_steady=float(np.mean(tr['F'][tail])), F_steady_std=float(np.std(tr['F'][tail])),
               tail_start_s=.4, tail_end_s=.5, tail_samples=int(tail.sum()),
               q_error_percent_T=float(np.mean(tr['q'][tail]-target)/btn.T*100),
               max_abs_q_error_percent_T=float(np.max(np.abs(tr['q'][tail]-target))/btn.T*100),
               tail_velocity_max=float(np.max(np.abs(tr['v'][tail]))),
               tail_contact_count_min=int(np.min(tr['contact_count'][tail])),
               native_response_steady=float(np.mean(tr['native_response'][tail])),
               limit_impulse_max=float(np.max(np.abs(tr['limit_impulse']))),
               actual_iterations=[m.art.get_solver_position_iterations(), m.art.get_solver_velocity_iterations()],
               island_effective_max=[pos, vel],
               island_effective_max_basis='Only dynamic member is this articulation; a kinematic body does not contribute iteration counts. No other scene bodies.',
               external_force_flag_readback=bool(m.scene.physx_system.get_enable_external_forces_every_iteration()),
               affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
               steps=steps, wall_us_per_step=float(np.mean(tr['wall_ns'])/1000),
               cpu_us_per_step=float(np.mean(tr['cpu_ns'])/1000),
               raw_trace=str(stem)+'.npz',
               hold_method='Fixed kinematic target at the requested sphere center, every step; initialize sphere at that center.' if path == 'kinematic' else 'No presser; constant external generalized force qf=k*e, initialize at requested equilibrium.',
               **judgment(ratio, x))
    save_json(Path(str(dest)+'.json'), row)
    print(path, name, dt, pos, vel, depth, 'ratio', ratio, 'x', x,
          'qerr%T', row['q_error_percent_T'], row['judgment'], flush=True)
    m.close()
    del m
    gc.collect()
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--path', choices=('kinematic', 'qf'), required=True)
    p.add_argument('--buttons', nargs='+', choices=protocol.BUTTONS, default=protocol.BUTTONS)
    p.add_argument('--grid', nargs='+', type=int, choices=range(4), default=range(4))
    p.add_argument('--depths', nargs='+', type=float, choices=DEPTHS, default=DEPTHS)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    adapter = Native(a.library)
    rows = []
    for name in a.buttons:
        for index in a.grid:
            for depth in a.depths:
                rows.append(run_cell(a, adapter, name, *GRID[index], depth, a.path))
                save_json(a.output/f'{a.path}_index.json', rows)
    summary = dict(path=a.path, cells=len(rows),
                   verdict='confirmed' if all(r['confirmed'] for r in rows) else 'absent' if all(r['absent'] for r in rows) else 'mixed',
                   confirmed_cells=sum(r['confirmed'] for r in rows), absent_cells=sum(r['absent'] for r in rows),
                   max_abs_equilibrium_error_percent_T=max(r['max_abs_q_error_percent_T'] for r in rows),
                   installed_sapien=importlib.metadata.version('sapien'),
                   sources={str(f): hashlib.sha256(f.read_bytes()).hexdigest()
                            for top in ('experiments/common/snap_prototype', 'experiments/robotwin/snap_prototype')
                            for f in Path(top).rglob('*') if f.is_file() and f.suffix in ('.py', '.json', '.cpp')},
                   adapter_sha256=hashlib.sha256(a.library.read_bytes()).hexdigest())
    save_json(a.output/f'{a.path}_summary.json', summary)
    print('SUMMARY', {k:v for k,v in summary.items() if k != 'sources'}, flush=True)


if __name__ == '__main__':
    main()
