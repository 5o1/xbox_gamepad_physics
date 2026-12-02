"""Shared read-only observation helpers for the phase-3 stick-click diagnostics.

Nothing here writes simulation state. disable_cones() edits only a diagnostic
copy of an authored USD file (the per-run output), never src/ or resources.
"""
import json

STICKS = ('left', 'right')
CHAIN = ('controller_body',) + tuple(s + suffix for s in STICKS for suffix in ('_stick_x_frame', '_stick_y_frame', '_stick'))
JOINTS = tuple(s + '_stick_' + x for s in STICKS for x in ('click', 'x', 'y'))


def disable_cones(usd_path):
    """Set physics:jointEnabled=False on every authored shaft-limit spherical joint."""
    from pxr import Usd, UsdPhysics
    stage = Usd.Stage.Open(str(usd_path))
    changed = []
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.SphericalJoint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)
            changed.append(str(prim.GetPath()))
    stage.GetRootLayer().Save()
    return changed


def static_record(art):
    """Once per run: authored joint frames (for incoming-wrench conversion), masses and native DOF settings."""
    import omni.usd
    from pxr import UsdPhysics
    stage = omni.usd.get_context().get_stage()
    view = art.root_physx_view
    ids = [art.joint_names.index(j) for j in JOINTS]
    frames = {}
    cones = {}
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith('/World/Gamepad/'):
            continue
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            q0, q1 = joint.GetLocalRot0Attr().Get(), joint.GetLocalRot1Attr().Get()
            entry = {'body0': [str(t) for t in joint.GetBody0Rel().GetTargets()],
                     'body1': [str(t) for t in joint.GetBody1Rel().GetTargets()],
                     'localPos0': list(joint.GetLocalPos0Attr().Get() or (0, 0, 0)),
                     'localPos1': list(joint.GetLocalPos1Attr().Get() or (0, 0, 0)),
                     'localRot0_wxyz': [q0.GetReal(), *q0.GetImaginary()] if q0 else None,
                     'localRot1_wxyz': [q1.GetReal(), *q1.GetImaginary()] if q1 else None,
                     'jointEnabled': joint.GetJointEnabledAttr().Get(),
                     'excludeFromArticulation': joint.GetExcludeFromArticulationAttr().Get(),
                     'type': prim.GetTypeName()}
            (cones if prim.IsA(UsdPhysics.SphericalJoint) else frames)[path.rsplit('/', 1)[-1]] = entry

    def take(tensor):
        t = tensor[0]
        return {j: t[i].cpu().tolist() for j, i in zip(JOINTS, ids)}
    record = {'joint_frames': frames, 'cone_joints': cones,
              'masses_kg': {n: float(view.get_masses()[0, art.body_names.index(n)]) for n in CHAIN},
              'dof': {'limits': take(view.get_dof_limits()), 'stiffness': take(view.get_dof_stiffnesses()),
                      'damping': take(view.get_dof_dampings()), 'max_force': take(view.get_dof_max_forces()),
                      'max_velocity': take(view.get_dof_max_velocities()), 'friction': take(view.get_dof_friction_properties()),
                      'armature': take(view.get_dof_armatures()), 'drive_type': take(view.get_drive_types()),
                      'dof_type': take(view.get_dof_types()), 'drive_model': take(view.get_dof_drive_model_properties())},
              'body_names': list(art.body_names), 'joint_names': list(art.joint_names),
              'incoming_joint_force_frame': 'PhysX tensor get_link_incoming_joint_force, raw (expected: child joint frame, parent-on-child)'}
    return record


def joint_state(art):
    """Per step: native DOF state/targets/forces, Lab buffers, link poses/accelerations, raw incoming wrenches."""
    view = art.root_physx_view
    ids = [art.joint_names.index(j) for j in JOINTS]
    bodies = [art.body_names.index(n) for n in CHAIN]

    def take(tensor):
        return dict(zip(JOINTS, tensor[0, ids].cpu().tolist()))
    data = art.data
    incoming = view.get_link_incoming_joint_force()[0]
    accel = view.get_link_accelerations()[0]
    return {'q': take(view.get_dof_positions()), 'qd': take(view.get_dof_velocities()),
            'native_position_target': take(view.get_dof_position_targets()),
            'native_velocity_target': take(view.get_dof_velocity_targets()),
            'native_actuation_n': take(view.get_dof_actuation_forces()),
            'native_projected_joint_force': take(view.get_dof_projected_joint_forces()),
            'lab_joint_pos_target': take(data.joint_pos_target), 'lab_joint_vel_target': take(data.joint_vel_target),
            'lab_joint_effort_target': take(data.joint_effort_target), 'lab_applied_torque': take(data.applied_torque),
            'lab_computed_torque': take(data.computed_torque),
            'incoming_joint_wrench_raw': {n: incoming[i].cpu().tolist() for n, i in zip(CHAIN, bodies)},
            'link_acceleration_w': {n: accel[i].cpu().tolist() for n, i in zip(CHAIN, bodies)},
            'body_pose_w': {n: data.body_link_pos_w[0, i].cpu().tolist() + data.body_link_quat_w[0, i].cpu().tolist()
                            for n, i in zip(CHAIN, bodies)}}


def dump(path, value):
    path.write_text(json.dumps(value, indent=1, default=str) + '\n')


def physics_record(simulation):
    """Physics dt used by the simulation and the authored PhysicsScene attributes."""
    import omni.usd
    from pxr import UsdPhysics
    stage = omni.usd.get_context().get_stage()
    scenes = {}
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Scene):
            scenes[str(prim.GetPath())] = {a.GetName(): (a.Get() if isinstance(a.Get(), (int, float, str, bool)) or a.Get() is None else str(a.Get()))
                                           for a in prim.GetAttributes() if a.HasAuthoredValue()}
    return {'get_physics_dt': simulation.get_physics_dt(), 'scenes': scenes}
