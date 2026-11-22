"""Protocol-v3 articulation presser. All physical choices come from protocol_v3.

Joint frames use SAPIEN's local +X motion axis. The D-pad child joint frame
is translated by -center(0), giving link pose Rx(u) * Translation(center(0)).
"""
import importlib.metadata

import numpy as np
import sapien

from ..model import pose_rotation
from ..rc.full_v2 import V2Model
from ..rc4b.matrix import ExperimentModel

WHEEL = '3.0.3+concon.physx5.6.1.a3.l2dev1'


def policy(dt):
    return (10, 1) if dt == .001 else (64, 16)


def scalar_close(observed, specified):
    """Ruling V3-1: SI-unit tolerance against the specified scalar values."""
    observed, specified = np.asarray(observed), np.asarray(specified)
    return bool(np.all(np.isfinite(observed) &
                       (np.abs(observed-specified) <= 1e-6*np.abs(specified)+1e-12)))


class CriticalGate(RuntimeError):
    pass


class Fingertip:
    def __init__(self, model, radius, initial):
        self.m, self.radius = model, radius
        self.previous = self.command = float(initial)
        model.radius = radius
        mass = .02
        inertia = np.full(3, .4*mass*radius**2)
        builder = model.scene.create_articulation_builder()
        root = builder.create_link_builder()
        root.set_name('v3_fingertip_fixed_root')
        child = builder.create_link_builder(root)
        child.set_name('v3_fingertip_sphere')
        child.set_joint_name('v3_fingertip_joint')
        if model.btn.kind == 'revolute':
            center0, _ = model.arc(0.)
            self.R = float(np.linalg.norm(np.cross([1., 0., 0.], center0)))
            parent_pose = sapien.Pose()
            child_pose = sapien.Pose(-center0)
            limits = [[-np.pi, np.pi]]
            scale = self.R**2
        else:
            inward = model.press
            helper = np.eye(3)[np.argmin(np.abs(inward))]
            ey = helper-inward*(helper@inward)
            ey /= np.linalg.norm(ey)
            basis = np.column_stack([inward, ey, np.cross(inward, ey)])
            parent_pose = pose_rotation(basis, model.load_point-inward*radius)
            child_pose = sapien.Pose()
            limits = [[-1., 1.]]
            self.R, scale = None, 1.
        child.set_joint_properties(model.btn.kind, limits, parent_pose, child_pose,
                                   friction=0., damping=0.)
        child.set_mass_and_inertia(mass, sapien.Pose(), inertia)
        child.add_sphere_collision(radius=radius, material=model.material)
        self.art = builder.build(fix_root_link=True)
        self.link = self.art.get_links()[1]
        self.joint = self.art.get_active_joints()[0]
        self.k, self.c = 1e7*scale, 2*np.sqrt(1e7*mass)*scale
        self.joint.set_armature([0.])
        self.joint.set_friction(0.)
        self.joint.set_friction_params(0., 0., 0.)
        self.joint.set_drive_properties(self.k, self.c, force_limit=1e6, mode='force')
        self.joint.set_drive_target(initial)
        self.joint.set_drive_velocity_target(0.)
        self.art.set_qpos([initial])
        self.art.set_qvel([0.])
        self.art.set_qf([0.])
        self.art.set_solver_position_iterations(policy(model.dt)[0])
        self.art.set_solver_velocity_iterations(policy(model.dt)[1])
        for link in self.art.get_links():
            link.set_disable_gravity(True)
            link.set_linear_damping(0.)
            link.set_angular_damping(0.)
        for shape in self.link.get_collision_shapes():
            shape.set_contact_offset(model.contact_offset)
            shape.set_rest_offset(model.rest_offset)
        model.probe = self.link
        self.geometry_readbacks = []

    def center(self, u):
        m = self.m
        return (m.arc(u)[0] if m.btn.kind == 'revolute' else
                m.load_point+m.press*(u-self.radius))

    def command_position(self, u):
        self.command = float(u)
        self.joint.set_drive_target(u)
        self.joint.set_drive_velocity_target((u-self.previous)/self.m.dt)
        self.previous = float(u)

    def geometry_check(self, initial):
        if self.m.btn.kind != 'revolute':
            return []
        for u in (initial, self.m.btn.T/2, self.m.btn.T):
            self.art.set_qpos([u])
            observed = np.asarray(self.link.entity.pose.p, dtype=float)
            expected = self.center(u)
            error = float(np.linalg.norm(observed-expected))
            self.geometry_readbacks.append(dict(u=float(u), observed_m=observed.tolist(),
                expected_m=expected.tolist(), error_m=error, pass_gate=error <= 1e-7))
        self.art.set_qpos([initial])
        self.art.set_qvel([0.])
        return self.geometry_readbacks

    def readback(self):
        m, j, link = self.m, self.joint, self.link
        shapes = link.get_collision_shapes()
        return dict(type=type(link).__name__,
            articulation_link=isinstance(link, sapien.physx.PhysxArticulationLinkComponent),
            rigid_dynamic_actor=isinstance(link, sapien.physx.PhysxRigidDynamicComponent),
            kinematic_flag=False,
            kinematic_flag_basis='Articulation link type has no kinematic-actor mode',
            separate_articulation=self.art is not m.art,
            fixed_root=bool(self.art.get_root().joint.type == 'fixed'),
            root_collision_shapes=len(self.art.get_links()[0].get_collision_shapes()),
            link_count=len(self.art.get_links()), active_joint_count=len(self.art.get_active_joints()),
            joint_type=j.type, mass_kg=float(link.mass), inertia_kg_m2=link.inertia.tolist(),
            cmass_local_p=link.cmass_local_pose.p.tolist(),
            iterations=[self.art.get_solver_position_iterations(), self.art.get_solver_velocity_iterations()],
            stiffness=float(j.stiffness), damping=float(j.damping), force_limit=float(j.force_limit),
            mode=j.get_drive_mode(), drive_target=float(j.get_drive_target()[0]),
            velocity_target=float(j.get_drive_velocity_target()[0]),
            gravity_disabled=bool(link.disable_gravity), linear_damping=float(link.linear_damping),
            angular_damping=float(link.angular_damping), friction=float(j.get_friction()),
            friction_params=[float(v) for v in j.get_friction_params()], armature=j.get_armature().tolist(),
            cfm_scale=float(link.get_cfm_scale()), R_m=self.R,
            contact_offsets_m=[float(s.get_contact_offset()) for s in shapes],
            rest_offsets_m=[float(s.get_rest_offset()) for s in shapes],
            material=dict(static_friction=float(m.material.static_friction),
                          dynamic_friction=float(m.material.dynamic_friction), restitution=float(m.material.restitution)),
            geometry=self.geometry_readbacks)


def configuration_readback(m, finger=None):
    result = dict(wheel=importlib.metadata.version('sapien'),
        flag=bool(m.scene.physx_system.get_enable_external_forces_every_iteration()),
        gamepad_iterations=[m.art.get_solver_position_iterations(), m.art.get_solver_velocity_iterations()],
        gamepad_cfm=float(m.link.get_cfm_scale()), compensation=bool(getattr(m, 'factors', {}).get('compensate', False)),
        gamepad_armature=m.joint.get_armature().tolist(),
        gamepad_linear_damping=float(m.link.linear_damping),
        gamepad_angular_damping=float(m.link.angular_damping),
        presser=finger.readback() if finger else None)
    failures = []
    def check(name, condition):
        if not condition:
            failures.append(name)
    check('wheel', result['wheel'] == WHEEL)
    check('no_compensation', not result['compensation'])
    check('flag', result['flag'] is True)
    check('gamepad_iterations', result['gamepad_iterations'] == list(policy(m.dt)))
    check('default_gamepad_cfm', scalar_close(result['gamepad_cfm'], .025))
    check('gamepad_unmasked', scalar_close(result['gamepad_armature'], [0.]) and
          scalar_close(result['gamepad_linear_damping'], 0.) and scalar_close(result['gamepad_angular_damping'], 0.))
    if finger:
        f = result['presser']
        check('presser_structure', f['articulation_link'] and not f['rigid_dynamic_actor'] and not f['kinematic_flag'] and
              f['separate_articulation'] and f['fixed_root'] and f['root_collision_shapes'] == 0 and
              f['link_count'] == 2 and f['active_joint_count'] == 1 and f['joint_type'] == m.btn.kind)
        check('presser_iterations', f['iterations'] == list(policy(m.dt)))
        check('presser_mass', scalar_close(f['mass_kg'], .02))
        check('presser_drive', scalar_close(f['stiffness'], finger.k) and scalar_close(f['damping'], finger.c)
              and scalar_close(f['force_limit'], 1e6) and f['mode'] == 'force')
        check('presser_inertial', scalar_close(f['inertia_kg_m2'], np.full(3, .4*.02*finger.radius**2))
              and scalar_close(f['cmass_local_p'], [0., 0., 0.]))
        check('presser_unmasked', f['gravity_disabled'] and scalar_close(f['linear_damping'], 0.) and
              scalar_close(f['angular_damping'], 0.) and scalar_close(f['friction'], 0.) and
              scalar_close(f['friction_params'], [0., 0., 0.]) and scalar_close(f['armature'], [0.]))
        check('default_presser_cfm', scalar_close(f['cfm_scale'], .025))
        check('contact', scalar_close(f['contact_offsets_m'], [1e-5]) and scalar_close(f['rest_offsets_m'], [0.])
              and scalar_close(list(f['material'].values()), [0., 0., 0.]))
        check('dpad_geometry', all(r['pass_gate'] for r in f['geometry']))
    result.update(pass_gate=not failures, failures=failures,
                  scalar_comparison='Ruling V3-1: abs(readback-specified) <= 1e-6*abs(specified)+1e-12 SI; D-pad center error <= 1e-7 m; discrete checks exact.')
    return result


class FingertipModel(ExperimentModel):
    """Keep Task R initialization and nominal gains; replace only the presser."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.finger = None
        self.finger_samples = []

    def create_probe(self, radius):
        initial = -.0001/(self.btn.lever_m or 1.)
        self.finger = Fingertip(self, radius, initial)
        self.finger.geometry_check(initial)
        readback = configuration_readback(self, self.finger)
        if not readback['pass_gate']:
            raise CriticalGate(str(readback))
        original_step = self.scene.step
        def sampled_step():
            result = original_step()
            finger = self.finger
            observed = np.asarray(finger.link.entity.pose.p, dtype=float)
            count = sum(len(c.points) for c in self.scene.get_contacts()
                if ((c.bodies[0] is self.link and c.bodies[1] is self.probe) or
                    (c.bodies[1] is self.link and c.bodies[0] is self.probe)))
            force = float(self.adapter.read(finger.link)[4]/self.dt)
            self.finger_samples.append([finger.command, float(finger.art.get_qpos()[0]),
                float(np.linalg.norm(observed-finger.center(finger.command))), count, force,
                float(finger.joint.get_drive_target()[0]),
                float(finger.joint.get_drive_velocity_target()[0])])
            return result
        self.scene.step = sampled_step

    def move_probe(self, s):
        self.finger.command_position(s)

    def metadata(self):
        result = super().metadata()
        result['v0_readback'] = configuration_readback(self, self.finger)
        if not result['v0_readback']['pass_gate']:
            raise CriticalGate(str(result['v0_readback']))
        return result


class ControlModel(ExperimentModel):
    """Unchanged Task R control dynamics with mandatory configuration receipts."""
    def metadata(self):
        result = super().metadata()
        result['v0_readback'] = configuration_readback(self)
        if self.probe is not None:
            result['v0_readback']['retired_kinematic_probe'] = dict(
                type=type(self.probe).__name__, kinematic=bool(self.probe.kinematic),
                iterations=[self.probe.get_solver_position_iterations(),
                            self.probe.get_solver_velocity_iterations()])
        if not result['v0_readback']['pass_gate']:
            raise CriticalGate(str(result['v0_readback']))
        return result
