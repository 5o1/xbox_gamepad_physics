"""CPU-only one-DOF reduction; inertials come from the supplied built URDF."""
import ctypes
import hashlib
import importlib.metadata
from pathlib import Path
import platform
import xml.etree.ElementTree as ET

import numpy as np
import sapien


class Adapter:
    def __init__(self, path):
        self.lib = ctypes.CDLL(str(Path(path).resolve()))
        self.lib.bottom_solver_readback.argtypes = [ctypes.c_size_t, ctypes.POINTER(ctypes.c_float)]
        self.lib.bottom_solver_readback.restype = ctypes.c_int
        self.lib.bottom_set_cfm_scale.argtypes = [ctypes.c_size_t, ctypes.c_float]
        self.lib.bottom_set_cfm_scale.restype = ctypes.c_int

    def set_cfm(self, link, value):
        if self.lib.bottom_set_cfm_scale(link._physx_pointer, value) != 1:
            raise RuntimeError('Native CFM setter/readback failed')

    def read(self, link):
        out = (ctypes.c_float * 16)()
        status = self.lib.bottom_solver_readback(link._physx_pointer, out)
        if status != 1:
            raise RuntimeError(f'Native solver readback failed: {status}')
        return np.array(out, dtype=float)


def rotation_rpy(rpy):
    r, p, y = rpy
    rx = np.array([[1,0,0],[0,np.cos(r),-np.sin(r)],[0,np.sin(r),np.cos(r)]])
    ry = np.array([[np.cos(p),0,np.sin(p)],[0,1,0],[-np.sin(p),0,np.cos(p)]])
    rz = np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]])
    return rz @ ry @ rx


def pose_rotation(matrix, position=None):
    m = np.eye(4)
    m[:3,:3] = matrix
    if position is not None:
        m[:3,3] = position
    return sapien.Pose(m)


def read_inertial(urdf, btn):
    root = ET.parse(urdf).getroot()
    joint_name = 'dpad_vertical' if btn.name == 'Dpad_up' else btn.joint
    joint = root.find(f"joint[@name='{joint_name}']")
    link = root.find(f"link[@name='{joint.find('child').get('link')}']")
    inertial = link.find('inertial')
    origin = inertial.find('origin')
    com = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    r = rotation_rpy(np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
    i = inertial.find('inertia').attrib
    inertia = np.array([[float(i['ixx']),float(i['ixy']),float(i['ixz'])],
                        [float(i['ixy']),float(i['iyy']),float(i['iyz'])],
                        [float(i['ixz']),float(i['iyz']),float(i['izz'])]])
    inertia = r @ inertia @ r.T
    mass = float(inertial.find('mass').get('value'))
    axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
    axis /= np.linalg.norm(axis)
    if btn.name == 'Dpad_up':
        axis *= -1  # Original negative vertical coordinate is the up press.
    # Express the complete link inertial in a frame whose +x is the press axis.
    helper = np.eye(3)[np.argmin(np.abs(axis))]
    ey = helper - axis * (helper @ axis)
    ey /= np.linalg.norm(ey)
    ez = np.cross(axis, ey)
    basis = np.column_stack([axis, ey, ez])
    com_new = basis.T @ com
    tensor_new = basis.T @ inertia @ basis
    principal, orient = np.linalg.eigh(tensor_new)
    if np.linalg.det(orient) < 0:
        orient[:,0] *= -1
    effective = float(axis @ inertia @ axis + mass * (com @ com - (com @ axis)**2))
    return dict(mass=mass, com=com_new, principal=principal, orient=orient,
                tensor=tensor_new, effective_inertia=effective,
                urdf_damping=float(joint.find('dynamics').get('damping')),
                source_axis=axis.tolist(), source_link=link.get('name'))


class Model:
    def __init__(self, btn, dt, group, urdf, adapter, force_limit=1e6,
                 enable_tgs=True, iterations=None, scene_options=None):
        self.btn, self.dt, self.group, self.adapter = btn, dt, group, adapter
        self.urdf_path = urdf
        self.force_limit = force_limit  # N or N*m, deliberately unbounded for this study.
        self.inertial = read_inertial(urdf, btn)
        self.enable_tgs = enable_tgs
        sapien.physx.set_scene_config(cpu_workers=0, enable_tgs=enable_tgs, gravity=[0,0,0],
                                     **(scene_options or {}))
        self.scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        self.scene.set_timestep(dt)
        builder = self.scene.create_articulation_builder()
        root = builder.create_link_builder()
        root.set_name('fixed_root')
        child = builder.create_link_builder(root)
        child.set_name(btn.name)
        child.set_joint_name(btn.joint)
        child.set_joint_properties(btn.kind, [[0,btn.T]], sapien.Pose(), sapien.Pose(), friction=0, damping=0)
        ii = self.inertial
        child.set_mass_and_inertia(ii['mass'], pose_rotation(ii['orient'], ii['com']), ii['principal'])
        # Generic cap geometry is solely a probe fixture, not a 1708 geometry claim.
        self.material = self.scene.create_physical_material(0,0,0)
        if btn.kind == 'prismatic':
            cap_pose = sapien.Pose([0.00025,0,0])
            cap_half = [0.00025,0.003,0.003]
            self.press = np.array([1.,0,0])
            self.load_point = np.zeros(3)
        else:
            cap_pose = sapien.Pose([0,0.01,0.00025])
            cap_half = [0.003,0.003,0.00025]
            self.press = np.array([0.,0,1])
            self.load_point = np.array([0.,0.01,0])
        child.add_box_collision(pose=cap_pose, half_size=cap_half, material=self.material)
        self.art = builder.build(fix_root_link=True)
        self.link = self.art.get_links()[1]
        self.joint = self.art.get_active_joints()[0]
        self.iterations = iterations or ((10,1) if dt == .001 else (64,16))
        self.art.set_solver_position_iterations(self.iterations[0])
        self.art.set_solver_velocity_iterations(self.iterations[1])
        self.joint.set_armature([0])
        self.joint.set_friction(0)
        self.joint.set_friction_params(0,0,0)
        self.joint.set_max_velocity(1e6)
        for link in self.art.get_links():
            link.set_disable_gravity(True)
            link.set_linear_damping(0)
            link.set_angular_damping(0)
        # Default contact offset is too large for a mm-travel fixture; explicit numeric choice.
        self.contact_offset, self.rest_offset = 1e-5, 0.0
        for shape in self.link.get_collision_shapes():
            shape.set_contact_offset(self.contact_offset)
            shape.set_rest_offset(self.rest_offset)
        if group.endswith('cfm0'):
            adapter.set_cfm(self.link, 0.0)
        self.art.set_qpos([0])
        self.art.set_qvel([0])
        self.art.set_qf([0])
        self.probe = None

    def set_drive(self, k, target):
        self.joint.set_drive_properties(k, self.btn.damping, force_limit=self.force_limit, mode='force')
        self.joint.set_drive_target(target)
        self.joint.set_drive_velocity_target(0)

    def drive_readback(self):
        return dict(stiffness=float(self.joint.stiffness), damping=float(self.joint.damping),
                    target=float(self.joint.get_drive_target()[0]),
                    velocity_target=float(self.joint.get_drive_velocity_target()[0]),
                    mode=self.joint.get_drive_mode(), force_limit=float(self.joint.force_limit))

    def create_probe(self, radius):
        b = self.scene.create_actor_builder()
        b.add_sphere_collision(radius=radius, material=self.material)
        b.set_initial_pose(sapien.Pose(self.load_point-self.press*(radius+.0001)))
        entity = b.build_kinematic(name='probe')
        self.probe = entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
        self.probe.set_solver_position_iterations(self.iterations[0])
        self.probe.set_solver_velocity_iterations(self.iterations[1])
        for shape in self.probe.get_collision_shapes():
            shape.set_contact_offset(self.contact_offset)
            shape.set_rest_offset(self.rest_offset)
        self.radius = radius

    def move_probe(self, s):
        depth = s if self.btn.kind == 'prismatic' else self.btn.lever_m*s
        self.probe.set_kinematic_target(sapien.Pose(self.load_point+self.press*(depth-self.radius)))

    def probe_generalized_load(self):
        total = 0.0
        origin = np.asarray(self.link.entity.pose.p)
        axis = np.asarray(self.link.entity.pose.to_transformation_matrix()[:3,0])
        for contact in self.scene.get_contacts():
            if contact.bodies[0] is self.link and contact.bodies[1] is self.probe:
                sign = 1
            elif contact.bodies[1] is self.link and contact.bodies[0] is self.probe:
                sign = -1
            else:
                continue
            for point in contact.points:
                force = sign*np.asarray(point.impulse)/self.dt
                if self.btn.kind == 'prismatic':
                    total += float(force @ self.press)
                else:
                    total += float(np.cross(np.asarray(point.position)-origin, force) @ axis)
        return total

    def metadata(self):
        ii = self.inertial
        return dict(backend='sapien', group=self.group, button=self.btn.name, dt=self.dt,
                    versions=dict(sapien=importlib.metadata.version('sapien'), numpy=np.__version__, python=platform.python_version(), physx='5.6.1'),
                    urdf_sha256=hashlib.sha256(Path(self.urdf_path).read_bytes()).hexdigest() if hasattr(self,'urdf_path') else None,
                    q0=0.0, v0=0.0, cpu_workers=0, solver_settings=dict(tgs=self.enable_tgs, iterations=self.iterations),
                    mass_kg=ii['mass'], com_m=ii['com'].tolist(), com_inertia_tensor_kg_m2=ii['tensor'].tolist(),
                    inertia_about_axis_kg_m2=ii['effective_inertia'] if self.btn.kind=='revolute' else None,
                    damping=self.btn.damping, urdf_damping=ii['urdf_damping'], armature=self.joint.get_armature().tolist(),
                    link_linear_damping=float(self.link.linear_damping), link_angular_damping=float(self.link.angular_damping),
                    max_velocity=float(self.joint.get_max_velocity()), drive=self.drive_readback(),
                    load_application='set_qf, equivalent single-DOF generalized force; read get_qf before and after step',
                    cap_half_size_m=([.00025,.003,.003] if self.btn.kind=='prismatic' else [.003,.003,.00025]),
                    contact=dict(static_friction=0, dynamic_friction=0, restitution=0, contact_offset_m=self.contact_offset, rest_offset_m=self.rest_offset),
                    cfm_scale=float(self.adapter.read(self.link)[15]))

    def close(self):
        self.scene.clear()
