"""ruling20 v2 probe for Isaac: a fixed-root PhysX articulation with solver drives.

Author it in the caller's stage after AppLauncher and before ``sim.reset``; bind
the native view after the reset. The sphere link uses Isaac Lab's sphere
spawner with the v1 mass, collision offsets and material (gravity disabled);
carrier links and joints are authored with pxr. During a case only drive
position targets are written, through the native articulation view.
"""
from __future__ import annotations

ROOT = '/World/ProbeRig'
SPHERE = ROOT+'/Probe'
CARRIERS = ('anchor', 'slide_1', 'slide_2', 'slide_3', 'turn_1', 'turn_2')
DRIVEN = ('slide_1', 'slide_2', 'slide_3')
JOINTS = (('slide_1', 'anchor', 'slide_1', 'prismatic', 'X'), ('slide_2', 'slide_1', 'slide_2', 'prismatic', 'Y'),
          ('slide_3', 'slide_2', 'slide_3', 'prismatic', 'Z'), ('turn_1', 'slide_3', 'turn_1', 'revolute', 'X'),
          ('turn_2', 'turn_1', 'turn_2', 'revolute', 'Y'), ('turn_3', 'turn_2', 'Probe', 'revolute', 'Z'))


def rigid_body_defaults(stage):
    """Schema fallbacks of PhysxRigidBodyAPI: what the v1 probe (no authored values) used."""
    from pxr import PhysxSchema, UsdGeom
    prim = UsdGeom.Xform.Define(stage, '/World/_probe_rig_schema_defaults').GetPrim()
    api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    values = {'solver_position_iterations': api.GetSolverPositionIterationCountAttr().Get(),
              'solver_velocity_iterations': api.GetSolverVelocityIterationCountAttr().Get(),
              'linear_damping': api.GetLinearDampingAttr().Get(),
              'angular_damping': api.GetAngularDampingAttr().Get()}
    stage.RemovePrim(prim.GetPath())
    return values


def author(stage, suite, case):
    """Author the probe articulation; return the readback record of authored values."""
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
    import isaaclab.sim as sim_utils
    from tests.acceptance.probe_drive import for_case, frame_quaternion_wxyz
    spec = suite.probe_actuation
    if spec is None:
        raise ValueError('ruling20 v1 uses the free probe sphere')
    drive_spec, carrier = spec['drive'], spec['carrier_links']
    drive = for_case(suite, case)
    defaults = rigid_body_defaults(stage)
    w, *xyz = frame_quaternion_wxyz(drive.frame)
    rig = UsdGeom.Xform.Define(stage, ROOT)
    rig.AddTranslateOp().Set(Gf.Vec3d(*drive.anchor))
    rig.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(*xyz)))
    UsdPhysics.ArticulationRootAPI.Apply(rig.GetPrim())
    articulation = PhysxSchema.PhysxArticulationAPI.Apply(rig.GetPrim())
    articulation.CreateEnabledSelfCollisionsAttr(False)
    articulation.CreateSolverPositionIterationCountAttr(defaults['solver_position_iterations'])
    articulation.CreateSolverVelocityIterationCountAttr(defaults['solver_velocity_iterations'])

    def body_settings(prim):
        api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        api.CreateDisableGravityAttr(True)
        api.CreateLinearDampingAttr(defaults['linear_damping'])
        api.CreateAngularDampingAttr(defaults['angular_damping'])

    for name in CARRIERS:
        prim = UsdGeom.Xform.Define(stage, ROOT+'/'+name).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(carrier['mass_kg'])
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*[carrier['principal_inertia_kg_m2']]*3))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(0.))
        body_settings(prim)
    material = suite.fixture['sphere_material']
    sphere = sim_utils.SphereCfg(
        radius=suite.settings['radius_m'], mass_props=sim_utils.MassPropertiesCfg(mass=suite.settings['mass_kg']),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
        collision_props=sim_utils.CollisionPropertiesCfg(contact_offset=.0002, rest_offset=0.),
        physics_material=sim_utils.RigidBodyMaterialCfg(**material))
    sphere.func(SPHERE, sphere)
    body_settings(stage.GetPrimAtPath(SPHERE))
    fixed = UsdPhysics.FixedJoint.Define(stage, ROOT+'/Joints/world_fixed')
    fixed.CreateBody1Rel().SetTargets([ROOT+'/anchor'])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(*drive.anchor))
    fixed.CreateLocalRot0Attr(Gf.Quatf(w, Gf.Vec3f(*xyz)))
    fixed.CreateLocalPos1Attr(Gf.Vec3f(0.))
    fixed.CreateLocalRot1Attr(Gf.Quatf(1.))
    for name, parent, child, kind, axis in JOINTS:
        joint = (UsdPhysics.PrismaticJoint if kind == 'prismatic' else UsdPhysics.RevoluteJoint).Define(
            stage, ROOT+'/Joints/'+name)
        joint.CreateAxisAttr(axis)
        joint.CreateBody0Rel().SetTargets([ROOT+'/'+parent])
        joint.CreateBody1Rel().SetTargets([ROOT+'/'+child])
        for attr in (joint.CreateLocalPos0Attr, joint.CreateLocalPos1Attr):
            attr(Gf.Vec3f(0.))
        for attr in (joint.CreateLocalRot0Attr, joint.CreateLocalRot1Attr):
            attr(Gf.Quatf(1.))
        if kind == 'prismatic':
            api = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'linear')
            api.CreateTypeAttr('force')
            api.CreateStiffnessAttr(drive_spec['stiffness_n_per_m'])
            api.CreateDampingAttr(drive_spec['damping_n_s_per_m'])
            api.CreateMaxForceAttr(drive_spec['force_limit_n'])
            api.CreateTargetPositionAttr(0.)
            api.CreateTargetVelocityAttr(drive_spec['velocity_target_m_per_s'])
    return {'root': ROOT, 'sphere': SPHERE, 'anchor_m': list(drive.anchor), 'frame': [list(a) for a in drive.frame],
            'rigid_body_schema_defaults': defaults, 'carrier_links': dict(carrier), 'drive': dict(drive_spec),
            'joints': [list(j) for j in JOINTS]}


class IsaacProbeRig:
    """Native view of the authored probe; writes drive position targets only."""

    def __init__(self, suite, case, device):
        import omni.physics.tensors as tensors
        import torch
        from tests.acceptance.probe_drive import for_case
        self.torch = torch
        self.drive = for_case(suite, case)
        self.simulation_view = tensors.create_simulation_view('torch')
        self.simulation_view.set_subspace_roots('/')
        self.view = self.simulation_view.create_articulation_view(ROOT)
        if self.view.count != 1:
            raise RuntimeError('probe articulation view must match exactly one articulation')
        dofs = list(self.view.shared_metatype.dof_names)
        links = list(self.view.shared_metatype.link_names)
        self.dofs = [dofs.index(name) for name in DRIVEN]
        self.sphere = links.index('Probe')
        self.indices = torch.tensor([0], dtype=torch.int32, device=device)
        self.device = device

    def readback(self):
        v = self.view
        return {'dof_names': list(v.shared_metatype.dof_names), 'link_names': list(v.shared_metatype.link_names),
                'stiffness': v.get_dof_stiffnesses()[0].tolist(), 'damping': v.get_dof_dampings()[0].tolist(),
                'max_force': v.get_dof_max_forces()[0].tolist(), 'masses': v.get_masses()[0].tolist(),
                'limits': v.get_dof_limits()[0].tolist(), 'dof_types': v.get_dof_types()[0].tolist()}

    def reset(self):
        zeros = self.torch.zeros((1, self.view.max_dofs), device=self.device)
        self.view.set_dof_positions(zeros, self.indices)
        self.view.set_dof_velocities(zeros, self.indices)
        self.view.set_dof_position_targets(zeros, self.indices)

    def command(self, target_m):
        targets = self.view.get_dof_position_targets().clone()
        targets[0, self.dofs] = self.torch.tensor(self.drive.axis_targets(target_m), device=self.device, dtype=targets.dtype)
        self.view.set_dof_position_targets(targets, self.indices)

    def pose_wxyz(self):
        x, y, z, qx, qy, qz, qw = self.view.get_link_transforms()[0, self.sphere].tolist()
        return [x, y, z, qw, qx, qy, qz]

    def velocity(self):
        return self.view.get_link_velocities()[0, self.sphere, :3].tolist()
