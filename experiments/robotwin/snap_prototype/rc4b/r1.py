"""Static holds with original and R-1 post-hoc drive-mechanism judgments."""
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
from ..model import pose_rotation
from ..run_sapien import save_json


GRID = ((.001, 10, 1), (.001, 32, 1), (.004, 64, 16), (.004, 128, 16))
DEPTHS = (.1, .3, .6)


def create_presser(m, target, path):
    """Identical commanded sphere centers; distinct contact solver paths."""
    m.radius = .004
    center = m.arc(target)[0] if m.btn.kind == 'revolute' else m.load_point+m.press*(target-m.radius)
    policy = (10, 1) if m.dt == .001 else (64, 16)
    if path == 'kinematic':
        m.create_probe(m.radius)
        m.probe.entity.set_pose(sapien.Pose(center))
        m.move_probe(target)
        return dict(method='Kinematic target at fixed commanded center every step.', mass_kg=None)
    mass = .2 if path == 'dynamic' else .02
    inertia = np.full(3, .4*mass*m.radius**2)  # Uniform solid diagnostic sphere.
    if path == 'dynamic':
        builder = m.scene.create_actor_builder()
        builder.add_sphere_collision(radius=m.radius, material=m.material)
        builder.set_mass_and_inertia(mass, sapien.Pose(), inertia)
        builder.set_initial_pose(sapien.Pose(center))
        entity = builder.build(name='dynamic_sphere')
        m.probe = entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
        # Independent world-to-sphere translation pin; no joint to the pad.
        m.world_pin = m.scene.create_drive(None, sapien.Pose(center), m.probe, sapien.Pose())
        m.world_pin.set_limit_x(0., 0.)
        m.world_pin.set_limit_y(0., 0.)
        m.world_pin.set_limit_z(0., 0.)
        controller = dict(method='World D6 joint locks all three translations at the requested center; rotations remain free for the frictionless sphere. No attachment to the gamepad.',
                          world_pin_translation_limits=[m.world_pin.get_limit_x(), m.world_pin.get_limit_y(), m.world_pin.get_limit_z()])
    else:
        inward = m.arc(target)[1] @ m.press if m.btn.kind == 'revolute' else m.press
        helper = np.eye(3)[np.argmin(np.abs(inward))]
        ey = helper-inward*(helper@inward)
        ey /= np.linalg.norm(ey)
        basis = np.column_stack([inward, ey, np.cross(inward, ey)])
        builder = m.scene.create_articulation_builder()
        root = builder.create_link_builder()
        root.set_name('fingertip_fixed_root')
        child = builder.create_link_builder(root)
        child.set_name('fingertip')
        child.set_joint_name('fingertip_prismatic')
        child.set_joint_properties('prismatic', [[-1., 1.]], pose_rotation(basis, center), sapien.Pose(), friction=0., damping=0.)
        child.set_mass_and_inertia(mass, sapien.Pose(), inertia)
        child.add_sphere_collision(radius=m.radius, material=m.material)
        m.finger_art = builder.build(fix_root_link=True)
        m.probe = m.finger_art.get_links()[1]
        finger_joint = m.finger_art.get_active_joints()[0]
        finger_joint.set_armature([0.])
        finger_joint.set_friction(0.)
        finger_joint.set_friction_params(0., 0., 0.)
        # Critical damping of the presser servo, not of the gamepad button.
        stiffness = 1e7
        damping = 2*np.sqrt(stiffness*mass)
        finger_joint.set_drive_properties(stiffness, damping, force_limit=1e6, mode='force')
        finger_joint.set_drive_target(0.)
        finger_joint.set_drive_velocity_target(0.)
        m.finger_art.set_qpos([0.])
        m.finger_art.set_qvel([0.])
        m.finger_art.set_solver_position_iterations(policy[0])
        m.finger_art.set_solver_velocity_iterations(policy[1])
        controller = dict(method='Separate fixed-root one-link prismatic articulation, axis along inward sphere normal; force position servo holds joint coordinate zero at the requested center.',
                          stiffness_N_m=stiffness, damping_Ns_m=float(damping), force_limit_N=1e6, target_m=0.)
    m.probe.set_disable_gravity(True)
    m.probe.set_linear_damping(0.)
    m.probe.set_angular_damping(0.)
    if path == 'dynamic':
        m.probe.set_solver_position_iterations(policy[0])
        m.probe.set_solver_velocity_iterations(policy[1])
    for shape in m.probe.get_collision_shapes():
        shape.set_contact_offset(m.contact_offset)
        shape.set_rest_offset(m.rest_offset)
    iteration_owner = m.probe if path == 'dynamic' else m.finger_art
    return dict(mass_kg=mass, mass_readback_kg=float(m.probe.mass),
                inertia_kg_m2=inertia.tolist(), requested_center_m=np.asarray(center).tolist(),
                iterations=list(policy),
                iterations_readback=[iteration_owner.get_solver_position_iterations(), iteration_owner.get_solver_velocity_iterations()],
                **controller)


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
    if getattr(a, 'cfm_zero', False):
        m.link.set_cfm_scale(0.)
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
    presser = create_presser(m, target, path) if path != 'qf' else None
    fields = ('q', 'v', 'F', 'contact_count', 'separation_min', 'separation_max',
              'drive_force', 'native_response', 'limit_impulse', 'wall_ns', 'cpu_ns', 'sphere_center_error_m')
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
        force, count, sepmin, sepmax = contact_readback(m) if path != 'qf' else (k*e, 0, 0., 0.)
        commanded_center = m.arc(target)[0] if btn.kind == 'revolute' and path != 'qf' else m.load_point+m.press*(target-.004)
        center_error = np.linalg.norm(np.asarray(m.probe.entity.pose.p)-commanded_center) if path != 'qf' else 0.
        values = (float(m.art.get_qpos()[0]), float(m.art.get_qvel()[0]), force,
                  count, sepmin, sepmax, float(native[4]/dt), float(native[6]),
                  float(native[10]+native[11]), wall, cpu, float(center_error))
        for key, value in zip(fields, values):
            arrays[key].append(value)
    tr = {key: np.asarray(value) for key, value in arrays.items()}
    tr['t'] = (np.arange(steps)+1)*dt
    tail = tr['t'] > .4+1e-12
    ratio = float(np.mean(tr['F'][tail])/(k*e))
    ratio_q = float(np.mean(tr['F'][tail])/(k*(np.mean(tr['q'][tail])-star)))
    stem = Path(path)/f'dt{dt:g}_p{pos}v{vel}'/name/f'e{depth:g}'
    dest = a.output/stem
    dest.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(str(dest)+'.npz', **tr)
    row = m.metadata()
    row.update(path=path, depth_over_T=depth, branch='H', relay=False,
               q0=target, v0=0., hold_seconds=.5, limits=[-10*btn.T, 10*btn.T],
               sphere_radius_m=.004 if path != 'qf' else None,
               target_q=target, branch_reference=star, e=e, nominal_k=k,
               free_mass_matrix=[[mass]], free_inverse_mass_matrix=[[r]],
               mass_matrix_method='Existing read-only rc_mass: createCache, commonInit, computeMassMatrix; fixed base, one DOF; invert scalar M[0,0]. No inertia substitution.',
               h=h, ar=ar, x_pred=x, ratio=ratio, ratio_q=ratio_q,
               revised_gate=judgment(ratio_q, x), revised_gate_label='R-1 post-hoc revision after seeing kinematic data; original commanded-depth judgment retained separately',
               presser=presser, cfm_zero_control=bool(getattr(a, 'cfm_zero', False)),
               sphere_center_tail_max_error_m=float(np.max(tr['sphere_center_error_m'][tail])),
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
               island_effective_max_basis='Maximum of gamepad and presser readback counts; no other dynamic members. Kinematic actor contributes no count. Source-derived maximum, no native island-count binding.',
               external_force_flag_readback=bool(m.scene.physx_system.get_enable_external_forces_every_iteration()),
               affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
               steps=steps, wall_us_per_step=float(np.mean(tr['wall_ns'])/1000),
               cpu_us_per_step=float(np.mean(tr['cpu_ns'])/1000),
               raw_trace=str(stem)+'.npz',
               hold_method=presser['method'] if presser else 'No presser; constant external generalized force qf=k*e, initialize at requested equilibrium.',
               **judgment(ratio, x))
    save_json(Path(str(dest)+'.json'), row)
    print(path, name, dt, pos, vel, depth, 'ratio', ratio, 'ratio_q', ratio_q, 'x', x,
          'qerr%T', row['q_error_percent_T'], row['revised_gate']['judgment'], flush=True)
    m.close()
    del m
    gc.collect()
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--path', choices=('kinematic', 'dynamic', 'fingertip', 'qf'), required=True)
    p.add_argument('--cfm-zero', action='store_true', help='R-1 report-only hold diagnostic')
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
                   revised_verdict='confirmed' if all(r['revised_gate']['confirmed'] for r in rows) else 'absent' if all(r['revised_gate']['absent'] for r in rows) else 'mixed',
                   revised_confirmed_cells=sum(r['revised_gate']['confirmed'] for r in rows),
                   revised_absent_cells=sum(r['revised_gate']['absent'] for r in rows),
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
