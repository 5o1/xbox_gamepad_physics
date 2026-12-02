"""Minimal stick-into-cone repro on the real Isaac asset: no probe, no contact, no press runner.

The left (or right) stick's tilt hinge is pushed into the native cone by either
  --mode torque: a constant external torque on the stick link about the hinge axis (tensor API, every step), or
  --mode drive:  the hinge's implicit drive, target cone+0.05 rad, stiffness load/0.05 (no external force).
Records per step q, qd, shaft angle; summary over the last half second: stop angle, gap to the native
cone (0.998 * max), reported outward velocity, chatter. Variants: --scene-config, --dt, --iters p,v,
--no-cone, device via the launcher. Writes <output>/stop_angle.json.
"""
import argparse
import json
import math
import statistics
from pathlib import Path


def main():
    from isaaclab.app import AppLauncher
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--dt', type=float, default=.004)
    p.add_argument('--scene-config', choices=['production', 'physx_default'], default='production')
    p.add_argument('--iters')
    p.add_argument('--mode', choices=['torque', 'drive'], default='torque')
    p.add_argument('--load', type=float, default=.015, help='N m about the hinge (torque) or at the cone (drive)')
    p.add_argument('--seconds', type=float, default=1.5)
    p.add_argument('--side', choices=['left', 'right'], default='left')
    p.add_argument('--axis', choices=['x', 'y'], default='y')
    p.add_argument('--sign', type=int, choices=[1, -1], default=1)
    p.add_argument('--no-cone', action='store_true')
    p.add_argument('--no-click-preload', action='store_true', help='zero both click-slide preload efforts after binding')
    p.add_argument('--no-gravity', action='store_true')
    p.add_argument('--partitions', type=int, help='PhysxCfg.gpu_max_num_partitions')
    AppLauncher.add_app_launcher_args(p)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    app = AppLauncher(a).app
    try:
        import torch
        import omni.usd
        from pxr import Usd, UsdPhysics, PhysxSchema
        from isaaclab.sim import SimulationCfg, SimulationContext
        from xbox_gamepad_physics.motion import motion_from_dict
        from xbox_gamepad_physics.backends.common.appearance import load_appearance, bind_appearance_to_motion
        from xbox_gamepad_physics.backends.common.physical import load_physical
        from xbox_gamepad_physics.backends.common.collision import load_collision_sources
        from xbox_gamepad_physics.backends.common.model import Evidence, Parameter, Pose
        import xbox_gamepad_physics.isaac.articulation as art_mod
        from xbox_gamepad_physics.isaac import build_usd, make_articulation_cfg
        from xbox_gamepad_physics.isaac.shaft_limits import _rotate
        c = a.resources / 'common/xbox_one_s'
        motion = motion_from_dict(json.loads((c / 'motion/full_controls.json').read_text()))
        physical = load_physical(resource_directory=c / 'physical')
        appearance = bind_appearance_to_motion(load_appearance(directory=c / 'visual'),
                                               json.loads((a.resources / 'kinematics/xbox_one_s.json').read_text()), motion)
        collisions = load_collision_sources(directory=c / 'collision')
        proof = Evidence('tests/acceptance/data/ruling20_sdf303_v1.json', 'fixture.sapien_mapping',
                         'Frozen contact/rest offsets mapped to native PhysX.', 'Identical SI length values.', category='fixture_definition')
        offsets = {'contact_offset_m': Parameter(.0002, 'm', (proof,)), 'rest_offset_m': Parameter(0., 'm', (proof,))}
        artifact = build_usd(a.output / 'controller.usda', motion=motion, physical=physical, appearance=appearance,
                             collision_sources=collisions, visual_directory=c / 'visual', root_mode='fixed', contact_offsets=offsets)
        cfg_sim = SimulationCfg(dt=a.dt, device=a.device, gravity=(0., 0., 0. if a.no_gravity else -9.81), log_dir=str(a.output / 'lab_logs'))
        cfg_sim.physx.enable_external_forces_every_iteration = a.scene_config == 'production'
        if a.partitions:
            cfg_sim.physx.gpu_max_num_partitions = a.partitions
        sim = SimulationContext(cfg_sim)
        cfg = make_articulation_cfg(artifact.usd_path, motion=motion, physical=physical,
                                    root_pose=Pose((0., 0., 0.03035474591349888), (1., 0., 0., 0.)))
        art = cfg.class_type(cfg)
        stage = omni.usd.get_context().get_stage()
        if a.iters:
            pi, vi = (int(x) for x in a.iters.split(','))
            api = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath('/World/Gamepad'))
            api.GetSolverPositionIterationCountAttr().Set(pi); api.GetSolverVelocityIterationCountAttr().Set(vi)
        if a.no_cone:
            for prim in Usd.PrimRange(stage.GetPrimAtPath('/World/Gamepad/ShaftLimits')):
                if prim.IsA(UsdPhysics.Joint):
                    UsdPhysics.Joint(prim).GetJointEnabledAttr().Set(False)
            art_mod.verify_native_cones = lambda articulation, motion: None
        sim.reset(); art.update(a.dt)
        pad = art_mod.bind_articulation(art, motion=motion, physical=physical)
        if a.no_click_preload:
            clicks = [art.joint_names.index(f'{side}_stick_click') for side in ('left', 'right')]
            art.set_joint_effort_target(torch.zeros((1, 2), device=art.device), joint_ids=clicks)
        api = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath('/World/Gamepad'))
        iterations = [api.GetSolverPositionIterationCountAttr().Get(), api.GetSolverVelocityIterationCountAttr().Get()]
        hinge = f'{a.side}_stick_{a.axis}'
        ids = [art.joint_names.index(f'{a.side}_stick_x'), art.joint_names.index(f'{a.side}_stick_y')]
        k = 0 if a.axis == 'x' else 1
        stick = art.body_names.index(f'{a.side}_stick')
        frame = art.body_names.index(f'{a.side}_stick_{a.axis}_frame')
        joint = motion.joint_by_name[hinge]
        local_axis = torch.tensor([joint.axis], device=art.device, dtype=torch.float32)
        limit_index = 0 if a.side == 'left' else 1
        native = .998 * float(pad._shaft_limits.maximum[limit_index])
        if a.mode == 'drive':
            stiffness = a.load / .05
            art.write_joint_stiffness_to_sim(torch.tensor([[stiffness]], device=art.device), joint_ids=[ids[k]])
            art.write_joint_effort_limit_to_sim(torch.tensor([[10 * a.load]], device=art.device), joint_ids=[ids[k]])
            art.set_joint_position_target(torch.tensor([[a.sign * (native + .05)]], device=art.device), joint_ids=[ids[k]])
        env = torch.tensor([0], device=art.device, dtype=torch.int32)
        rows = []
        for step in range(round(a.seconds / a.dt)):
            if a.mode == 'torque':
                axis_world = _rotate(art.data.body_link_quat_w[:, frame], local_axis)[0]
                forces = torch.zeros((1, art.num_bodies, 3), device=art.device); torques = torch.zeros_like(forces)
                torques[:, stick] = a.sign * a.load * axis_world
                art.write_data_to_sim()
                art.root_physx_view.apply_forces_and_torques_at_position(forces, torques, art.data.body_link_pos_w.clone(), env, True)
            else:
                art.write_data_to_sim()
            sim.step(render=False); art.update(a.dt)
            angle, _ = pad._shaft_limits.geometry(art.data.joint_pos)
            q = art.data.joint_pos[0, ids].cpu().tolist(); qd = art.data.joint_vel[0, ids].cpu().tolist()
            rows.append({'t': (step + 1) * a.dt, 'q': q, 'qd': qd, 'cone': float(angle[0, limit_index])})
        tail = rows[-round(.5 / a.dt):]
        cone = [r['cone'] for r in tail]
        summary = {'device': a.device, 'dt_s': a.dt, 'scene_config': a.scene_config, 'iterations': iterations,
                   'mode': a.mode, 'load_n_m': a.load, 'hinge': hinge, 'sign': a.sign, 'cone_enabled': not a.no_cone,
                   'click_preload': not a.no_click_preload, 'gravity': not a.no_gravity, 'gpu_max_num_partitions': a.partitions,
                   'click_effort_target_n': art.data.joint_effort_target[0, [art.joint_names.index('left_stick_click'), art.joint_names.index('right_stick_click')]].cpu().tolist(),
                   'native_cone_rad': native, 'stop_angle_rad': statistics.median(cone),
                   'gap_to_native_rad': native - statistics.median(cone), 'max_angle_rad': max(r['cone'] for r in rows),
                   'tail_angle_range_rad': max(cone) - min(cone),
                   'reported_outward_qd_median': statistics.median(a.sign * r['qd'][k] for r in tail),
                   'reported_qd_abs_max': max(abs(r['qd'][k]) for r in tail),
                   'pushed_q_median': statistics.median(a.sign * r['q'][k] for r in tail)}
        (a.output / 'stop_angle.json').write_text(json.dumps({'summary': summary, 'rows': rows}))
        print('STOP_ANGLE ' + json.dumps(summary), flush=True)
    finally:
        app.close(skip_cleanup=True)


if __name__ == '__main__':
    raise SystemExit(main())
