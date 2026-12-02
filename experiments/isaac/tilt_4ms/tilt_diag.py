"""Isaac stick-tilt diagnostic: the frozen T4 path of tests.acceptance.isaac.stick_click with per-step
solver state and single-factor variants (checkout-only experiment; package code is not modified).

Run exactly like stick_click (same arguments); all variants default to off:
  XGP_TILT_ITERS=p,v          gamepad articulation solver position/velocity iterations (USD, before reset)
  XGP_TILT_PROBE_ITERS=p,v    v1 free-sphere probe solver iterations (USD, before reset)
  XGP_TILT_CONE=0             disable the native spherical cone loop joints (and skip their bind check)
  XGP_TILT_DAMPING_SCALE=s    scale the tilt hinge drive damping of both sticks after binding
Writes <output>/diag.jsonl: one row per physics step of the case, joined to trace.jsonl by 'step'.
"""
from __future__ import annotations

import json
import math
import os
import sys

ITERS = os.environ.get('XGP_TILT_ITERS')
PROBE_ITERS = os.environ.get('XGP_TILT_PROBE_ITERS')
CONE = os.environ.get('XGP_TILT_CONE', '1') != '0'
DAMPING_SCALE = float(os.environ.get('XGP_TILT_DAMPING_SCALE', '1'))
PARTITIONS = os.environ.get('XGP_TILT_PARTITIONS')
NO_CLICK_PRELOAD = os.environ.get('XGP_TILT_NO_CLICK_PRELOAD') == '1'
STATE = {'handle': None, 'force': None, 'sink': None, 'variant': None}


def _output_dir():
    return sys.argv[sys.argv.index('--output') + 1]


def _case_side():
    case = sys.argv[sys.argv.index('--case-id') + 1]
    return 'right' if case.startswith('right') or case == 'R3' else 'left'


def install():
    """Patches that need the running Kit app (Isaac Lab sim modules import only after launch)."""
    import torch
    import isaaclab.sim as su
    from pxr import Usd, UsdPhysics, PhysxSchema
    import xbox_gamepad_physics.isaac as isaac_pkg
    import xbox_gamepad_physics.isaac.articulation as art_mod
    from tests.acceptance.isaac.executor import IsaacPressExecutor

    variant = {'iters': ITERS, 'probe_iters': PROBE_ITERS, 'cone_enabled': CONE, 'tilt_damping_scale': DAMPING_SCALE,
               'gpu_max_num_partitions': PARTITIONS, 'click_preload': not NO_CLICK_PRELOAD, 'stage_edits': []}
    STATE['variant'] = variant
    original_reset = su.SimulationContext.reset
    original_init = su.SimulationContext.__init__

    def init(self, cfg=None, *args, **kwargs):
        if PARTITIONS and cfg is not None:
            cfg.physx.gpu_max_num_partitions = int(PARTITIONS)
        return original_init(self, cfg, *args, **kwargs)
    su.SimulationContext.__init__ = init

    def reset(self, *args, **kwargs):
        if not getattr(self, '_tilt_diag_edited', False):
            self._tilt_diag_edited = True
            import omni.usd
            stage = omni.usd.get_context().get_stage()
            if ITERS:
                p, v = (int(x) for x in ITERS.split(','))
                api = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath('/World/Gamepad'))
                api.GetSolverPositionIterationCountAttr().Set(p)
                api.GetSolverVelocityIterationCountAttr().Set(v)
                variant['stage_edits'].append(f'/World/Gamepad articulation iterations {p}/{v}')
            if PROBE_ITERS:
                p, v = (int(x) for x in PROBE_ITERS.split(','))
                prim = stage.GetPrimAtPath('/World/Probe')
                api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                api.CreateSolverPositionIterationCountAttr().Set(p)
                api.CreateSolverVelocityIterationCountAttr().Set(v)
                variant['stage_edits'].append(f'/World/Probe rigid-body iterations {p}/{v}')
            if not CONE:
                for prim in Usd.PrimRange(stage.GetPrimAtPath('/World/Gamepad/ShaftLimits')):
                    if prim.IsA(UsdPhysics.Joint):
                        UsdPhysics.Joint(prim).GetJointEnabledAttr().Set(False)
                        variant['stage_edits'].append(f'{prim.GetPath()} jointEnabled=False')
        return original_reset(self, *args, **kwargs)
    su.SimulationContext.reset = reset

    if not CONE:
        art_mod.verify_native_cones = lambda articulation, motion: None
    if NO_CLICK_PRELOAD:
        original_restore = art_mod.IsaacGamepadHandle.restore_passive_targets

        def restore_passive_targets(self):
            original_restore(self)
            art = self.articulation
            clicks = [art.joint_names.index(f'{s}_stick_click') for s in ('left', 'right')]
            art.set_joint_effort_target(torch.zeros((1, 2), device=art.device), joint_ids=clicks)
            variant['click_effort_after_restore'] = art.data.joint_effort_target[0, clicks].cpu().tolist()
        art_mod.IsaacGamepadHandle.restore_passive_targets = restore_passive_targets
    original_bind = isaac_pkg.bind_articulation

    def bind(articulation, *, motion, physical):
        handle = original_bind(articulation, motion=motion, physical=physical)
        if DAMPING_SCALE != 1.:
            names = [f'{s}_stick_{a}' for s in ('left', 'right') for a in ('x', 'y')]
            ids = [articulation.joint_names.index(n) for n in names]
            damping = articulation.data.joint_damping[:, ids].clone() * DAMPING_SCALE
            articulation.write_joint_damping_to_sim(damping, joint_ids=ids)
            variant['tilt_damping_written'] = dict(zip(names, damping[0].cpu().tolist()))
        STATE['handle'] = handle
        return handle
    isaac_pkg.bind_articulation = bind

    original_force = IsaacPressExecutor.apply_ball_force

    def apply_ball_force(self, force_n):
        STATE['force'] = list(force_n)
        return original_force(self, force_n)
    IsaacPressExecutor.apply_ball_force = apply_ball_force
    original_step = IsaacPressExecutor.step
    side = _case_side()

    def step(self, dt_s):
        original_step(self, dt_s)
        _log(self, dt_s, side, torch)
    IsaacPressExecutor.step = step


def _log(executor, dt, side, torch):
    handle = STATE['handle']
    art = handle.articulation
    if STATE['sink'] is None:
        os.makedirs(_output_dir(), exist_ok=True)
        STATE['sink'] = open(os.path.join(_output_dir(), 'diag.jsonl'), 'w')
        STATE['sink'].write(json.dumps({'variant': STATE['variant']}) + '\n')
    names = [f'{side}_stick_x', f'{side}_stick_y', f'{side}_stick_click']
    ids = [art.joint_names.index(n) for n in names]
    body = art.body_names.index(f'{side}_stick')
    q = art.data.joint_pos[0, ids]
    qd = art.data.joint_vel[0, ids]
    k = art.data.joint_stiffness[0, ids]
    c = art.data.joint_damping[0, ids]
    target = art.data.joint_pos_target[0, ids]
    drive = -k * (q - target) - c * qd
    view = art.root_physx_view
    projected = view.get_dof_projected_joint_forces()[0, ids]
    incoming = view.get_link_incoming_joint_force()[0, body]
    pos = art.data.body_com_pos_w[0, body]
    quat = art.data.body_link_quat_w[0, body]
    lin = art.data.body_com_lin_vel_w[0, body]
    ang = art.data.body_com_ang_vel_w[0, body]
    mass = float(art.data.default_mass[0, body])
    inertia = art.data.default_inertia[0, body].reshape(3, 3).to(ang.device)
    from xbox_gamepad_physics.isaac.shaft_limits import _rotate
    inverse = quat.clone(); inverse[1:] *= -1
    w_body = _rotate(inverse[None], ang[None])[0]
    kinetic = .5 * mass * float(lin.dot(lin)) + .5 * float(w_body.dot(inertia @ w_body))
    potential = float((.5 * k[:2] * (q[:2] - target[:2]) ** 2).sum())
    angles, _ = handle._shaft_limits.geometry(art.data.joint_pos)
    row = {'step': executor._step_count, 'q': q.cpu().tolist(), 'qd': qd.cpu().tolist(), 'target': target.cpu().tolist(),
           'stiffness': k.cpu().tolist(), 'damping': c.cpu().tolist(), 'drive_estimate': drive.cpu().tolist(),
           'projected_joint_force': projected.cpu().tolist(), 'incoming_joint_force_stick': incoming.cpu().tolist(),
           'stick_com_m': pos.cpu().tolist(), 'stick_quat_wxyz': quat.cpu().tolist(),
           'stick_lin_vel': lin.cpu().tolist(), 'stick_ang_vel': ang.cpu().tolist(),
           'stick_mass_kg': mass, 'stick_kinetic_j': kinetic, 'tilt_spring_potential_j': potential,
           'cone_angle_rad': angles[0].cpu().tolist(), 'cone_max_rad': handle._shaft_limits.maximum.cpu().tolist(),
           'probe_force_n': STATE['force'], 'click_effort_target_n': float(art.data.joint_effort_target[0, ids[2]])}
    if executor.probe_rig is None:
        probe = executor.probe
        row['probe_pos'] = probe.data.root_pos_w[0].cpu().tolist()
        row['probe_vel'] = probe.data.root_lin_vel_w[0].cpu().tolist()
        row['probe_ang_vel'] = probe.data.root_ang_vel_w[0].cpu().tolist()
    else:
        row['probe_pos'] = executor.probe_rig.pose_wxyz()[:3]
        row['probe_vel'] = executor.probe_rig.velocity()
    contacts = {}
    for link, sensor in executor.sensors.items():
        if link not in (f'{side}_stick', 'controller_body'):
            continue
        magnitudes, points, normals, separations, counts, starts = sensor.contact_physx_view.get_contact_data(dt=dt)
        count = int(counts.reshape(-1)[0]); start = int(starts.reshape(-1)[0])
        contacts[link] = [{'force_n': float(magnitudes[j].reshape(-1)[0]), 'point': points[j].cpu().tolist(),
                           'normal': normals[j].cpu().tolist(), 'separation': float(separations[j].reshape(-1)[0])}
                          for j in range(start, start + count)]
        frictions, friction_points, friction_counts, friction_starts = sensor.contact_physx_view.get_friction_data(dt=dt)
        fc = int(friction_counts.reshape(-1)[0]); fs = int(friction_starts.reshape(-1)[0])
        contacts[link + '_friction'] = [frictions[j].cpu().tolist() for j in range(fs, fs + fc)]
    row['contacts'] = contacts
    STATE['sink'].write(json.dumps(row) + '\n')
    STATE['sink'].flush()


def main():
    import isaaclab.app as app_module
    original = app_module.AppLauncher

    class DiagnosticAppLauncher(original):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            install()
    app_module.AppLauncher = DiagnosticAppLauncher
    from tests.acceptance.isaac import stick_click
    return stick_click.main()


if __name__ == '__main__':
    raise SystemExit(main())
