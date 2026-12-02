"""Isaac Sim 5.1 (PhysX 107.3) 1-DOF light-key repro: physxScene:solveArticulationContactLast off vs on.

A fixed-base articulation with one prismatic key (default 0.2 g, Guide drive: K 2391.135 N/m,
D 1.4566 N s/m, cap 3.14 N, preload target 0.1088 mm into the rest stop, travel 0.725 mm) is pressed
by a second fixed-base articulation: a prismatic 50 g sphere (r 4 mm) whose drive (K 3000, D 12)
is capped at F with a far target, i.e. a constant implicit push F. Gravity 0, contact offset 0.2 mm,
rest offset 0, TGS. Records key travel and probe-key penetration from link poses.
Diagnostic only; launch with --headless and --device cpu|cuda:0 (AppLauncher arguments).
"""
import argparse
import json
from pathlib import Path


def main():
    from isaaclab.app import AppLauncher
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--contact-last', type=int, choices=[0, 1], required=True)
    p.add_argument('--pos', type=int, default=10)
    p.add_argument('--vel', type=int, default=1)
    p.add_argument('--force', type=float, default=.2)
    p.add_argument('--key-mass', type=float, default=2e-4)
    p.add_argument('--dt', type=float, default=.004)
    p.add_argument('--seconds', type=float, default=1.5)
    p.add_argument('--hold-seconds', type=float, default=.5)
    p.add_argument('--out', type=Path, required=True)
    AppLauncher.add_app_launcher_args(p)
    a = p.parse_args()
    app = AppLauncher(a).app
    result = {'args': {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(a).items()}}
    try:
        import numpy as np
        import omni.physics.tensors as tensors
        import omni.usd
        import isaaclab.sim as su
        from isaaclab.sim import PhysxCfg, SimulationCfg, SimulationContext
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
        K, D, CAP, PRELOAD, TRAVEL = 2391.135, 1.4566, 3.14, 1.087767886929214e-4, 7.2517860294299614e-4
        R, PROBE_MASS, HALF = 4e-3, .05, 1e-3
        sim = SimulationContext(SimulationCfg(dt=a.dt, device=a.device, gravity=(0., 0., 0.),
                                              physx=PhysxCfg(solve_articulation_contact_last=bool(a.contact_last))))
        stage = omni.usd.get_context().get_stage()

        def root(path, n_pos, n_vel):
            x = UsdGeom.Xform.Define(stage, path)
            UsdPhysics.ArticulationRootAPI.Apply(x.GetPrim())
            api = PhysxSchema.PhysxArticulationAPI.Apply(x.GetPrim())
            api.CreateEnabledSelfCollisionsAttr(False)
            api.CreateSolverPositionIterationCountAttr(n_pos)
            api.CreateSolverVelocityIterationCountAttr(n_vel)

        def carrier(path, z):
            x = UsdGeom.Xform.Define(stage, path)
            x.AddTranslateOp().Set(Gf.Vec3d(0., 0., z))
            prim = x.GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            m = UsdPhysics.MassAPI.Apply(prim)
            m.CreateMassAttr(1e-3)
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-9, 1e-9, 1e-9))
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)

        def fixed(path, body, z):
            j = UsdPhysics.FixedJoint.Define(stage, path)
            j.CreateBody1Rel().SetTargets([body])
            j.CreateLocalPos0Attr(Gf.Vec3f(0., 0., z))
            j.CreateLocalRot0Attr(Gf.Quatf(1.))
            j.CreateLocalPos1Attr(Gf.Vec3f(0.))
            j.CreateLocalRot1Attr(Gf.Quatf(1.))

        def prismatic(path, b0, b1, lower, upper, k, d, cap, target):
            j = UsdPhysics.PrismaticJoint.Define(stage, path)
            j.CreateAxisAttr('Z')
            j.CreateBody0Rel().SetTargets([b0])
            j.CreateBody1Rel().SetTargets([b1])
            for attr in (j.CreateLocalPos0Attr, j.CreateLocalPos1Attr):
                attr(Gf.Vec3f(0.))
            for attr in (j.CreateLocalRot0Attr, j.CreateLocalRot1Attr):
                attr(Gf.Quatf(1.))
            if lower is not None:
                j.CreateLowerLimitAttr(lower)
                j.CreateUpperLimitAttr(upper)
            drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), 'linear')
            drive.CreateTypeAttr('force')
            drive.CreateStiffnessAttr(k)
            drive.CreateDampingAttr(d)
            drive.CreateMaxForceAttr(cap)
            drive.CreateTargetPositionAttr(target)
            drive.CreateTargetVelocityAttr(0.)

        # key: q along +Z, rest stop at q = 0 (upper), pressed towards q = -TRAVEL; preload target +PRELOAD
        root('/World/Key', a.pos, a.vel)
        carrier('/World/Key/base', 0.)
        key_cfg = su.CuboidCfg(size=(.01, .01, 2*HALF), mass_props=su.MassPropertiesCfg(mass=a.key_mass),
                               rigid_props=su.RigidBodyPropertiesCfg(disable_gravity=True),
                               collision_props=su.CollisionPropertiesCfg(contact_offset=2e-4, rest_offset=0.),
                               physics_material=su.RigidBodyMaterialCfg(static_friction=.5, dynamic_friction=.4, restitution=.05))
        key_cfg.func('/World/Key/key', key_cfg)
        fixed('/World/Key/world_fixed', '/World/Key/base', 0.)
        prismatic('/World/Key/key_joint', '/World/Key/base', '/World/Key/key', -TRAVEL, 0., K, D, CAP, PRELOAD)
        # probe: q along +Z from the touching height; drive capped at F towards a far target below
        z0 = HALF + R + 1e-6
        root('/World/Probe', a.pos, a.vel)
        carrier('/World/Probe/anchor', z0)
        ball_cfg = su.SphereCfg(radius=R, mass_props=su.MassPropertiesCfg(mass=PROBE_MASS),
                                rigid_props=su.RigidBodyPropertiesCfg(disable_gravity=True),
                                collision_props=su.CollisionPropertiesCfg(contact_offset=2e-4, rest_offset=0.),
                                physics_material=su.RigidBodyMaterialCfg(static_friction=.8, dynamic_friction=.6, restitution=0.))
        ball_cfg.func('/World/Probe/ball', ball_cfg, translation=(0., 0., z0))
        fixed('/World/Probe/world_fixed', '/World/Probe/anchor', z0)
        prismatic('/World/Probe/ball_joint', '/World/Probe/anchor', '/World/Probe/ball', None, None, 3000., 12., a.force, -1.)
        sim.reset()
        scene_prim = stage.GetPrimAtPath(sim.cfg.physics_prim_path)
        attr = scene_prim.GetAttribute('physxScene:solveArticulationContactLast')
        result['readback'] = {'solveArticulationContactLast': attr.Get() if attr else None,
                              'solver_type': scene_prim.GetAttribute('physxScene:solverType').Get(),
                              'device': str(sim.device)}
        view = tensors.create_simulation_view('torch')
        view.set_subspace_roots('/')
        key = view.create_articulation_view('/World/Key')
        probe = view.create_articulation_view('/World/Probe')
        key_link = list(key.shared_metatype.link_names).index('key')
        ball_link = list(probe.shared_metatype.link_names).index('ball')
        result['readback'].update(key_masses=key.get_masses()[0].tolist(), probe_masses=probe.get_masses()[0].tolist(),
                                  key_max_forces=key.get_dof_max_forces()[0].tolist(), probe_max_forces=probe.get_dof_max_forces()[0].tolist(),
                                  key_limits=key.get_dof_limits()[0].tolist())
        rows = []
        steps = int(round(a.seconds / a.dt))
        for _ in range(steps):
            sim.step(render=False)
            q = float(key.get_dof_positions()[0, 0])
            kz = float(key.get_link_transforms()[0, key_link, 2])
            bz = float(probe.get_link_transforms()[0, ball_link, 2])
            rows.append({'q': q, 'key_top_z': kz + HALF, 'ball_bottom_z': bz - R})
        hold = rows[-int(round(a.hold_seconds / a.dt)):]
        pen = np.array([r['key_top_z'] - r['ball_bottom_z'] for r in hold])
        q = np.array([-r['q'] for r in hold])
        result['summary'] = {'press_travel_mm_mean': float(q.mean()*1e3), 'press_travel_mm_ptp': float(np.ptp(q)*1e3),
                             'penetration_mm_mean': float(pen.mean()*1e3), 'penetration_mm_ptp': float(np.ptp(pen)*1e3),
                             'k_eff_n_per_m': float(a.force / pen.mean()) if pen.mean() > 0 else None,
                             'static_travel_prediction_mm': max(0., (a.force/K - PRELOAD)*1e3)}
        result['series'] = rows[::5]
        result['status'] = 'ok'
    except Exception as error:
        import traceback
        result['status'] = 'error'
        result['error'] = traceback.format_exc()
    finally:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(result, indent=1) + '\n')
        print(json.dumps({'status': result.get('status'), **result.get('summary', {}), **result.get('readback', {})}), flush=True)
        app.close()


if __name__ == '__main__':
    main()
