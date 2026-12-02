"""Minimal SAPIEN/PhysX TGS reproductions for the button/stick-click stop studies (diagnostic only).

One fixed-base 1-DOF "key" (prismatic, press direction = world -z, q >= 0 downward) with a hard
joint limit [0, travel], an implicit force-mode drive (K, D, target, force cap) and optionally a
persistent generalized preload qf, pressed by one of:
  drive      fixed-root 1-DOF probe articulation (sphere r=4 mm), implicit prismatic drive along -z
             (K_p=3000 N/m, D_p=12 N s/m); --probe-force F sets the drive cap to F and the target far
             below, i.e. a constant implicit push F (or --probe-spring-mm for a spring offset)
  kinematic  kinematic sphere placed so that the key is held exactly at its stop
  force      constant external force on the key link (add_force_at_point every step)
Optional --stop contact replaces the joint upper limit by a static box under the key.
Every single factor is a CLI option; all solver/scene settings are read back into the output.

Usage: python minimal_stop.py --preset click|guide --presser drive --pos 64 --vel 16 --ext 0 --out f.json
       [--vel-sweep STEP]  run to STEP, then step once with velocity iterations 0..16 (fresh scene each)
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
import sapien

PRESETS = {  # values read back from the built full_controls resources (main e72e26b)
    'click': dict(mass=4.8723e-3, travel=4e-4, K=1000., D=2.8, target=0., cap=10.4, qf=-7.4),
    'guide': dict(mass=2e-4, travel=7.2517860294299614e-4, K=2391.135, D=1.4566, target=-1.087767886929214e-4,
                  cap=3.14, qf=0.),
}
R_DOWN = sapien.Pose(q=[math.cos(math.pi/4), 0., math.sin(math.pi/4), 0.])  # joint +x -> world -z
RADIUS, PROBE_MASS = 4e-3, 0.05
KEY_HALF = (5e-3, 5e-3, 1e-3)  # key box half sizes (world aligned), top at z = +1 mm when q = 0


def build(a):
    config = sapien.physx.get_scene_config()
    previous = sapien.physx.get_scene_config()
    config.gravity = [0., 0., 0.]
    config.enable_tgs = True
    config.enable_external_forces_every_iteration = bool(a.ext)
    sapien.physx.set_scene_config(config)
    try:
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    finally:
        sapien.physx.set_scene_config(previous)
    scene.set_timestep(a.dt)
    p = PRESETS[a.preset]
    mass = p['mass'] * a.key_mass_scale
    key_mat = scene.create_physical_material(.5, .4, a.key_restitution)
    probe_mat = scene.create_physical_material(.8, .6, 0.)

    def shapes(link_or_actor):
        body = link_or_actor
        if not hasattr(body, 'get_collision_shapes'):  # an Entity built by an ActorBuilder
            body = body.find_component_by_type(sapien.physx.PhysxRigidBaseComponent)
        for s in body.get_collision_shapes():
            s.set_contact_offset(2e-4)
            s.set_rest_offset(0.)

    b = scene.create_articulation_builder()
    base = b.create_link_builder()
    base.set_name('base')
    base.set_mass_and_inertia(1., sapien.Pose(), [1e-4]*3)
    key = b.create_link_builder(base)
    key.set_name('key')
    key.set_joint_name('key_joint')
    upper = p['travel'] if a.stop == 'limit' else 1e-2
    key.set_joint_properties('prismatic', [[0., upper]], R_DOWN, R_DOWN, friction=0., damping=0.)
    key.add_box_collision(half_size=KEY_HALF, material=key_mat)
    key.set_mass_and_inertia(mass, sapien.Pose(), [2e-8]*3)
    b.set_initial_pose(sapien.Pose())
    pad = b.build(fix_root_link=True)
    joint = pad.get_active_joints()[0]
    joint.set_drive_properties(p['K'], p['D'], force_limit=p['cap'], mode='force')
    joint.set_drive_target(p['target'])
    if p['qf'] and not a.no_qf:
        pad.set_qf(np.array([p['qf']]))
    pad.set_solver_position_iterations(a.pos)
    pad.set_solver_velocity_iterations(a.vel)
    key_link = pad.get_links()[1]
    shapes(key_link)
    stop = None
    if a.stop == 'contact':
        sb = scene.create_actor_builder()
        sb.add_box_collision(sapien.Pose([0., 0., -1e-3 - p['travel'] - 1e-3]), half_size=(5e-3, 5e-3, 1e-3), material=key_mat)
        stop = sb.build_static(name='stop')
        shapes(stop)
    probe = probe_joint = ball = None
    contact_z = KEY_HALF[2] + RADIUS  # sphere centre height touching the key at q = 0
    if a.presser == 'drive':
        b = scene.create_articulation_builder()
        anchor = b.create_link_builder()
        anchor.set_name('anchor')
        anchor.set_mass_and_inertia(1e-5, sapien.Pose(), [1e-12]*3)
        ball_b = b.create_link_builder(anchor)
        ball_b.set_name('ball')
        ball_b.set_joint_name('ball_joint')
        ball_b.set_joint_properties('prismatic', [[-np.inf, np.inf]], R_DOWN, R_DOWN, friction=0., damping=0.)
        ball_b.add_sphere_collision(radius=RADIUS, material=probe_mat)
        ball_b.set_mass_and_inertia(PROBE_MASS * a.probe_mass_scale, sapien.Pose(), [2*PROBE_MASS*a.probe_mass_scale*RADIUS**2/5]*3)
        b.set_initial_pose(sapien.Pose([0., 0., contact_z + a.gap]))
        probe = b.build(fix_root_link=True)
        probe_joint = probe.get_active_joints()[0]
        if a.probe_spring_mm is not None:
            probe_joint.set_drive_properties(3000., 12., force_limit=16., mode='force')
            target = a.gap + p['travel'] + a.probe_spring_mm * 1e-3
        else:
            probe_joint.set_drive_properties(3000., 12., force_limit=a.probe_force, mode='force')
            target = 1.  # far below: the cap makes the drive a constant push
        probe_joint.set_drive_target(target)
        probe.set_solver_position_iterations(a.pos)
        probe.set_solver_velocity_iterations(a.vel)
        ball = probe.get_links()[1]
        ball.set_disable_gravity(True)
        ball.set_linear_damping(0.)
        ball.set_angular_damping(.05)
        shapes(ball)
    elif a.presser == 'kinematic':
        kb = scene.create_actor_builder()
        kb.add_sphere_collision(radius=RADIUS, material=probe_mat)
        kb.set_physx_body_type('kinematic')
        ball = kb.build(name='kinematic_ball')
        ball.set_pose(sapien.Pose([0., 0., contact_z - p['travel']]))
        shapes(ball)
    return scene, pad, joint, key_link, probe, probe_joint, ball, stop


def contact_rows(scene, dt):
    rows = []
    for c in scene.get_contacts():
        names = sorted(b.entity.name for b in c.bodies)
        imp = sum(float(np.linalg.norm(pt.impulse)) for pt in c.points)
        sep = min((float(pt.separation) for pt in c.points), default=None)
        rows.append({'pair': names, 'force_n': imp / dt, 'min_separation_m': sep, 'points': len(c.points)})
    return rows


def run(a, steps, sweep_step=None, sweep_vel=None):
    scene, pad, joint, key_link, probe, probe_joint, ball, stop = build(a)
    rows = []
    for step in range(steps):
        if sweep_step is not None and step == sweep_step:
            pad.set_solver_velocity_iterations(sweep_vel)
            if probe is not None:
                probe.set_solver_velocity_iterations(sweep_vel)
        if a.presser == 'force':
            key_link.add_force_at_point([0., 0., -a.key_force], key_link.pose.p)
        scene.step()
        row = {'step': step, 'q': float(pad.get_qpos()[0]), 'qd': float(pad.get_qvel()[0]),
               'qf': float(pad.get_qf()[0])}
        if probe is not None:
            row['probe_q'] = float(probe.get_qpos()[0])
            row['probe_qd'] = float(probe.get_qvel()[0])
        row['contacts'] = contact_rows(scene, a.dt)
        rows.append(row)
        if sweep_step is not None and step == sweep_step:
            break
    readback = {'external_forces_every_iteration': bool(scene.physx_system.get_enable_external_forces_every_iteration()),
                'pad_iterations': [pad.get_solver_position_iterations(), pad.get_solver_velocity_iterations()],
                'probe_iterations': None if probe is None else [probe.get_solver_position_iterations(), probe.get_solver_velocity_iterations()],
                'key_mass': float(key_link.mass), 'drive': [joint.stiffness, joint.damping, joint.force_limit],
                'target': joint.get_drive_target().tolist(), 'limits': joint.get_limits().tolist(), 'dt': scene.get_timestep(),
                'max_velocity': float(joint.get_max_velocity())}
    return rows, readback


def summary(rows, a, hold):
    q = np.array([r['q'] for r in rows[-hold:]])
    out = {'q_min_mm': q.min()*1e3, 'q_max_mm': q.max()*1e3, 'q_ptp_mm': (q.max()-q.min())*1e3, 'q_mean_mm': q.mean()*1e3}
    pen = [min((c['min_separation_m'] for c in r['contacts'] if 'ball' in ''.join(c['pair']) and 'key' in c['pair']), default=None) for r in rows[-hold:]]
    pen = [x for x in pen if x is not None]
    if pen:
        out['ball_key_separation_mm_mean'] = float(np.mean(pen))*1e3
        out['ball_key_separation_mm_min'] = float(np.min(pen))*1e3
    f = [sum(c['force_n'] for c in r['contacts'] if 'key' in c['pair'] and 'stop' not in c['pair']) for r in rows[-hold:]]
    out['presser_key_force_n_mean'] = float(np.mean(f))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--preset', choices=sorted(PRESETS), required=True)
    p.add_argument('--presser', choices=['drive', 'kinematic', 'force'], default='drive')
    p.add_argument('--stop', choices=['limit', 'contact'], default='limit')
    p.add_argument('--pos', type=int, default=64)
    p.add_argument('--vel', type=int, default=16)
    p.add_argument('--ext', type=int, choices=[0, 1], default=0)
    p.add_argument('--dt', type=float, default=.004)
    p.add_argument('--seconds', type=float, default=1.5)
    p.add_argument('--hold-seconds', type=float, default=.5)
    p.add_argument('--gap', type=float, default=0., help='initial sphere clearance above the key (m)')
    p.add_argument('--probe-force', type=float, default=9.)
    p.add_argument('--probe-spring-mm', type=float, default=None)
    p.add_argument('--probe-mass-scale', type=float, default=1.)
    p.add_argument('--key-mass-scale', type=float, default=1.)
    p.add_argument('--key-force', type=float, default=9.)
    p.add_argument('--key-restitution', type=float, default=.05)
    p.add_argument('--no-qf', action='store_true')
    p.add_argument('--vel-sweep', type=int, default=None)
    p.add_argument('--trace', action='store_true')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    steps = int(round(a.seconds / a.dt))
    hold = int(round(a.hold_seconds / a.dt))
    result = {'args': vars(a) | {'out': str(a.out)}, 'preset': PRESETS[a.preset], 'sapien': sapien.__version__}
    if a.vel_sweep is None:
        rows, readback = run(a, steps)
        result.update(readback=readback, summary=summary(rows, a, hold))
        result['series'] = {k: [r.get(k) for r in rows] for k in ('q', 'qd', 'probe_q', 'probe_qd')}
        if a.trace:
            result['rows'] = rows
    else:
        sweep = []
        for k in range(0, 17):
            rows, readback = run(a, steps, sweep_step=a.vel_sweep, sweep_vel=k)
            last = rows[-1]
            sweep.append({'vel_iterations_last_step': k, 'q': last['q'], 'qd': last['qd'], 'probe_q': last.get('probe_q'),
                          'probe_qd': last.get('probe_qd'), 'contacts': last['contacts'], 'readback': readback})
        result['sweep'] = sweep
        result['pre_sweep_rows'] = rows[-6:-1]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(result, indent=1, default=float) + '\n')
    print(json.dumps({'out': str(a.out), **result.get('summary', {}), **result.get('readback', {})}, default=float))


if __name__ == '__main__':
    main()
