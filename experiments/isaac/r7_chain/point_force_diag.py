"""Diagnostic point force on a stick link along the T3P application path; not scored.

Setup is the one of `tests.acceptance.isaac.stick_click --test T3P`: build_usd with the
suite's contact offsets, SimulationCfg dt/gravity from the T3P-v2 protocol,
make_articulation_cfg at the suite root pose, cfg.class_type, sim.reset, bind_articulation.
The force goes through the same call: root_physx_view.apply_forces_and_torques_at_position
on <side>_stick at body_link_pos_w + rotate(body_link_quat_w, point_local), every tick
before sim.step. The vertical force is along the shell vertical axis; the optional
horizontal force is along the T3P side axis; both follow the T3P-v2 schedule gains
(settle/load/hold/unload/observe). There is no probe body.

Per tick: click q/travel, shaft angle and diag_common.joint_state. result.json reports
the first tick with click q > 0.2 mm (travel 0.5) and the applied force there.
--disable-cone authors physics:jointEnabled=False on the shaft-limit spherical joints in
this run's USD copy and bypasses verify_native_cones in this process only.
"""
import argparse
import json
import math
from pathlib import Path


def main():
    from isaaclab.app import AppLauncher
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--protocol', type=Path, required=True, help='stick_click_t3_point_v2.json')
    p.add_argument('--side', choices=['left', 'right'], required=True)
    p.add_argument('--point-local-mm', required=True, help='x,y,z in the stick link frame (mm)')
    p.add_argument('--vertical-force', type=float, required=True)
    p.add_argument('--horizontal-force', type=float, default=0.)
    p.add_argument('--disable-cone', action='store_true')
    p.add_argument('--click-max-velocity', type=float, help='runtime native max joint velocity for both click joints (m/s)')
    p.add_argument('--hold-tilt', action='store_true', help='T1 tilt fixture: x/y stiffness 100, damping 1, effort 10, target 0')
    AppLauncher.add_app_launcher_args(p)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    P = json.loads(a.protocol.read_text())
    dt = P['dt_s']
    result = {'status': 'starting', 'side': a.side, 'point_local_mm': [float(x) for x in a.point_local_mm.split(',')],
              'vertical_force_n': a.vertical_force, 'horizontal_force_n': a.horizontal_force,
              'cone_disabled': a.disable_cone, 'dt_s': dt, 'schedule_s': P['timing_s']}
    out = a.output / 'result.json'
    out.write_text(json.dumps(result, indent=1) + '\n')
    app = AppLauncher(a).app
    try:
        import torch
        import xbox_gamepad_physics
        from isaaclab.sim import SimulationCfg, SimulationContext
        from xbox_gamepad_physics.motion import motion_from_dict
        from xbox_gamepad_physics.backends.common.appearance import load_appearance, bind_appearance_to_motion
        from xbox_gamepad_physics.backends.common.physical import load_physical
        from xbox_gamepad_physics.backends.common.collision import load_collision_sources
        from xbox_gamepad_physics.backends.common.model import Evidence, Parameter
        from xbox_gamepad_physics.isaac import build_usd, make_articulation_cfg, bind_articulation
        from xbox_gamepad_physics.isaac.shaft_limits import _rotate
        from tests.acceptance.cases import load_suite
        from tests.acceptance.isaac.t3_point import force_schedule
        import diag_common
        result['package_file'] = str(Path(xbox_gamepad_physics.__file__).resolve())
        suite = load_suite()
        root_pose = suite.cases[0].root_pose
        c = a.resources / 'common/xbox_one_s'
        motion = motion_from_dict(json.loads((c / 'motion/full_controls.json').read_text()))
        physical = load_physical(resource_directory=c / 'physical')
        appearance = bind_appearance_to_motion(load_appearance(directory=c / 'visual'),
                                               json.loads((a.resources / 'kinematics/xbox_one_s.json').read_text()), motion)
        collisions = load_collision_sources(directory=c / 'collision')
        proof = Evidence('tests/acceptance/data/ruling20_sdf303_v1.json', 'fixture.sapien_mapping',
                         'Frozen contact/rest offsets mapped to native PhysX.', 'Identical SI length values.', category='fixture_definition')
        offsets = {k: Parameter(suite.fixture['sapien_mapping'][k], 'm', (proof,)) for k in ['contact_offset_m', 'rest_offset_m']}
        artifact = build_usd(a.output / 'controller.usda', motion=motion, physical=physical, appearance=appearance,
                             collision_sources=collisions, visual_directory=c / 'visual', root_mode='fixed', contact_offsets=offsets)
        if a.disable_cone:
            import xbox_gamepad_physics.isaac.articulation as articulation
            import xbox_gamepad_physics.isaac.constraints as constraints
            result['cone_prims_disabled_in_usd_copy'] = diag_common.disable_cones(artifact.usd_path)
            articulation.verify_native_cones = lambda *x, **k: None
            constraints.verify_native_cones = lambda *x, **k: None
        sim = SimulationContext(SimulationCfg(dt=dt, device=a.device, gravity=tuple(P['gravity_m_s2']), log_dir=str(a.output / 'lab_logs')))
        cfg = make_articulation_cfg(artifact.usd_path, motion=motion, physical=physical, root_pose=root_pose, activate_contact_sensors=False)
        art = cfg.class_type(cfg)
        sim.reset()
        art.update(dt)
        pad = bind_articulation(art, motion=motion, physical=physical)
        side = a.side
        result['hold_tilt'] = a.hold_tilt
        if a.click_max_velocity is not None:
            view = art.root_physx_view
            values = view.get_dof_max_velocities().clone()
            for s_ in ('left', 'right'):
                values[:, art.joint_names.index(s_ + '_stick_click')] = a.click_max_velocity
            view.set_dof_max_velocities(values, torch.arange(values.shape[0], dtype=torch.int32, device=values.device))
            result['click_max_velocity_readback'] = {s_: float(view.get_dof_max_velocities()[0, art.joint_names.index(s_ + '_stick_click')]) for s_ in ('left', 'right')}
        if a.hold_tilt:
            # Same numerical tilt fixture as tests/acceptance/isaac/stick_click.py T1/T2 (protocol T1 fixture values).
            tilt_ids = [art.joint_names.index(side + '_stick_' + x) for x in ['x', 'y']]
            art.write_joint_stiffness_to_sim(torch.tensor([[100., 100.]], device=art.device), joint_ids=tilt_ids)
            art.write_joint_damping_to_sim(torch.tensor([[1., 1.]], device=art.device), joint_ids=tilt_ids)
            art.write_joint_effort_limit_to_sim(torch.tensor([[10., 10.]], device=art.device), joint_ids=tilt_ids)
            art.set_joint_position_target(torch.tensor([[0., 0.]], device=art.device), joint_ids=tilt_ids)
        diag_common.dump(a.output / 'diag_static.json', diag_common.static_record(art))
        cap = art.body_names.index(side + '_stick')
        shell = art.body_names.index('controller_body')
        click = art.joint_names.index(side + '_stick_click')
        env_ids = torch.tensor([0], device=art.device, dtype=torch.int32)
        x_axis = torch.tensor([P['sides'][side]['shell_horizontal_axis']], device=art.device, dtype=torch.float32)
        z_axis = torch.tensor([P['shell_vertical_axis']], device=art.device, dtype=torch.float32)
        point_local = torch.tensor([[v / 1000 for v in result['point_local_mm']]], device=art.device, dtype=torch.float32)
        rows = []
        with (a.output / 'trace.jsonl').open('w') as sink:
            for spec in force_schedule(P):
                shell_q = art.data.body_link_quat_w[:, shell]
                horizontal = _rotate(shell_q, x_axis)[0] * a.horizontal_force * spec['gain']
                vertical = _rotate(shell_q, z_axis)[0] * a.vertical_force * spec['gain']
                application = art.data.body_link_pos_w[:, cap] + _rotate(art.data.body_link_quat_w[:, cap], point_local)
                forces = torch.zeros((1, art.num_bodies, 3), device=art.device)
                torques = torch.zeros_like(forces)
                positions = art.data.body_link_pos_w.clone()
                forces[:, cap] = horizontal + vertical
                positions[:, cap] = application
                art.write_data_to_sim()
                art.root_physx_view.apply_forces_and_torques_at_position(forces, torques, positions, env_ids, True)
                sim.step(render=False)
                art.update(dt)
                shaft = _rotate(art.data.body_link_quat_w[:, cap], z_axis)[0]
                inward = _rotate(art.data.body_link_quat_w[:, shell], z_axis)[0]
                cosine = float(torch.dot(shaft, inward).clamp(-1., 1.))
                q = float(art.data.joint_pos[0, click])
                row = {**spec, 'applied_vertical_n': a.vertical_force * spec['gain'], 'applied_horizontal_n': a.horizontal_force * spec['gain'],
                       'q_m': q, 'travel': pad.travel()[side + '_stick'], 'shaft_angle_deg': math.degrees(math.acos(cosine)),
                       'application_point_world_m': application[0].cpu().tolist(), **diag_common.joint_state(art)}
                rows.append(row)
                sink.write(json.dumps(row) + '\n')
        first = next((r for r in rows if r['q_m'] > .0002), None)
        hold = [r for r in rows if r['phase'] == 'hold']
        result.update(status='completed',
                      break_first_q_over_0p2mm=None if first is None else {k: first[k] for k in ('time_s', 'phase', 'applied_vertical_n', 'applied_horizontal_n', 'q_m', 'shaft_angle_deg')},
                      max_q_m=max(r['q_m'] for r in rows), hold_q_min_m=min(r['q_m'] for r in hold), hold_q_max_m=max(r['q_m'] for r in hold),
                      hold_shaft_angle_max_deg=max(r['shaft_angle_deg'] for r in hold), rows=len(rows),
                      physics=diag_common.physics_record(sim))
        out.write_text(json.dumps(result, indent=1) + '\n')
        print('POINT_DIAG ' + json.dumps({k: result.get(k) for k in ('side', 'point_local_mm', 'vertical_force_n', 'horizontal_force_n', 'cone_disabled', 'hold_tilt', 'click_max_velocity_readback', 'break_first_q_over_0p2mm', 'max_q_m')}), flush=True)
    except BaseException as error:
        import traceback
        result.update(status='execution_error', error=type(error).__name__ + ': ' + str(error))
        out.write_text(json.dumps(result, indent=1) + '\n')
        (a.output / 'failure.txt').write_text(traceback.format_exc())
        raise
    finally:
        app.close(skip_cleanup=True)


if __name__ == '__main__':
    raise SystemExit(main())
