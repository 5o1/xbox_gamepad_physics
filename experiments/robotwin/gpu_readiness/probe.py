#!/usr/bin/env python3
"""Run one independent SAPIEN a5 GPU readiness probe and print JSON."""
import argparse
from dataclasses import replace
from importlib.metadata import version
import json
import math
import os
from pathlib import Path
import sys
from unittest.mock import patch
import warnings

import numpy as np
import sapien
import torch

PX = sapien.physx


def system(dt=0.004, gravity=(0, 0, 0), external=True):
    PX.set_scene_config(gravity=gravity, enable_tgs=True,
                        enable_external_forces_every_iteration=external)
    px = PX.PhysxGpuSystem()
    px.timestep = dt
    px.gpu_set_cuda_stream(torch.cuda.current_stream().cuda_stream)
    return px


def subscene(px, x=0):
    scene = sapien.Scene([px])
    px.set_scene_offset(scene, [x, 0, 0])
    return scene


def joint_link(builder, parent, name, kind, limits, mass, frame=None):
    link = builder.create_link_builder(parent)
    link.set_name(name + "_link")
    link.set_joint_name(name)
    link.set_mass_and_inertia(mass, sapien.Pose(), [0.01] * 3)
    link.set_joint_properties(kind, [limits], frame or sapien.Pose(),
                              frame or sapien.Pose())
    return link


def builder_with_root(scene):
    builder = scene.create_articulation_builder()
    root = builder.create_link_builder()
    root.set_name("root")
    root.set_mass_and_inertia(1.0, sapien.Pose(), [0.01] * 3)
    return builder, root


def slider(scene, mass=2.0, fixed=True, limits=(-10, 10), drive=None):
    builder, root = builder_with_root(scene)
    joint_link(builder, root, "slider", "prismatic", limits, mass)
    art = builder.build(fix_root_link=fixed)
    art.set_sleep_threshold(0)
    if drive is not None:
        joint = art.get_active_joints()[0]
        joint.set_drive_properties(*drive[:2], force_limit=drive[2])
        joint.set_drive_target(0)
    return art


def qstate(px):
    px.gpu_fetch_articulation_qpos()
    px.gpu_fetch_articulation_qvel()
    return (px.cuda_articulation_qpos.torch().cpu().tolist(),
            px.cuda_articulation_qvel.torch().cpu().tolist())


def articulation_row(px, art):
    roots = [link for link in px.articulation_link_components if link.is_root]
    return roots.index(art.root)


def row_mapping(px, arts):
    return [{"row": articulation_row(px, art), "native": art.gpu_index,
             "root_pose_index": art.root.gpu_pose_index,
             "dof": art.dof, "links": len(art.get_links())} for art in arts]


def attempt(call):
    try:
        result = call()
        if isinstance(result, np.ndarray):
            result = result.tolist()
        elif isinstance(result, sapien.Pose):
            result = {"p": result.p.tolist(), "q": result.q.tolist()}
        return {"ok": result}
    except Exception as exc:
        return {"exception": type(exc).__name__, "message": str(exc)}


def patch_init():
    px = system()
    scene = subscene(px)
    art = slider(scene)
    cls = type(px)
    original = cls.gpu_init
    events = []

    def wrapper(tag, previous):
        def wrapped(self):
            events.append([tag, "before", self is px, self.step_count])
            result = previous(self)
            events.append([tag, "after", self is px, self.step_count,
                           list(self.cuda_articulation_qpos.shape)])
            return result
        return wrapped

    def assign_instance():
        px.gpu_init = lambda: events.append(["instance"])

    instance = attempt(assign_instance)
    snapshot = {"same_object": scene.physx_system is px, "instance_assignment": instance}
    try:
        cls.gpu_init = wrapper("first", original)
        snapshot["direct"] = attempt(px.gpu_init)
        snapshot["scene"] = attempt(scene.physx_system.gpu_init)
        cls.gpu_init = wrapper("second", cls.gpu_init)
        snapshot["twice"] = attempt(scene.physx_system.gpu_init)
    finally:
        cls.gpu_init = original
    snapshot["events"] = events
    snapshot["restored"] = cls.gpu_init is original
    snapshot["row"] = art.gpu_index
    return snapshot


def force_persistence(external):
    px = system(external=external)
    scenes = [subscene(px, 20 * i) for i in range(2)]
    arts = [slider(scene, mass=mass) for scene, mass in zip(scenes, [2, 3])]
    px.gpu_init()
    # The SAPIEN row is distinct from the native PhysX index.
    rows = [articulation_row(px, art) for art in arts]
    buf = px.cuda_articulation_qf.torch()
    initial = buf.cpu().tolist()
    buf.zero_()
    buf[rows[0], 0] = 6
    px.gpu_apply_articulation_qf()
    samples = []
    previous = qstate(px)[1]

    def run(stage, n):
        nonlocal previous
        for _ in range(n):
            px.step()
            q, qd = qstate(px)
            px.gpu_fetch_articulation_qacc()
            samples.append({"step": px.step_count, "stage": stage, "q_m": q,
                            "qd_m_s": qd,
                            "delta_v_over_dt_m_s2": [
                                (qd[row][0] - previous[row][0]) / px.timestep
                                for row in range(len(qd))],
                            "qacc_m_s2": px.cuda_articulation_qacc.torch().cpu().tolist(),
                            "qf_buffer_n": buf.cpu().tolist()})
            previous = qd

    run("6 N on first articulation", 8)
    row_selection = torch.tensor([rows[1]], device=buf.device)
    buf[row_selection, 0] = torch.tensor([-12.0], device=buf.device)
    px.gpu_apply_articulation_qf()
    run("second row changed to -12 N", 8)
    buf[rows[0], 0] = 0
    run("first staging row edited without apply", 3)
    px.gpu_apply_articulation_qf()
    run("staging buffer reapplied", 3)
    return {"initial_qf_buffer": initial, "dt_s": px.timestep, "rows": rows,
            "native_indices": [art.gpu_index for art in arts], "row_mapping": row_mapping(px, arts),
            "mass_kg": [2, 3],
            "scene_offsets": [px.get_scene_offset(scene).tolist() for scene in scenes],
            "expected_acceleration_m_s2": [[3, 0], [3, -4], [3, -4], [0, -4]],
            "external_forces_every_iteration": px.get_enable_external_forces_every_iteration(),
            "samples": samples}


def click(dt, collision, external, compensate_offset):
    from xbox_gamepad_physics import resources

    # Use the frozen built release tree. The checkout does not ship the wheel's
    # input archive lock and this probe has no reason to prepare new resources.
    root = Path(os.environ["XBOX_GAMEPAD_PHYSICS_RESOURCES"])
    with patch.object(resources, "resource_root", return_value=root):
        return click_from_built_resources(dt, collision, external, compensate_offset)


def click_from_built_resources(dt, collision, external, compensate_offset):
    from xbox_gamepad_physics.robotwin import diagnostics, loader

    px = system(dt, gravity=(0, 0, -9.81), external=external)
    scenes = [subscene(px, 2 * i) for i in range(2)]
    description = loader._validated_description("full_controls")
    options = dict(description.backend_options)
    preload = options.pop("stick_click_preload")["generalized_preload_n"]
    stripped = replace(description, backend_options=options)
    pose = sapien.Pose([0.13, -0.15, 0.25])
    untouched = attempt(lambda: loader.load_into_scene(scenes[0], pose, True,
                                                      attach_visual=False, collision=collision))
    art_cls = PX.PhysxArticulation
    get_qpos = art_cls.get_qpos
    substitution_calls = []

    def construction_qpos(art):
        try:
            return get_qpos(art)
        except RuntimeError as exc:
            if str(exc) != "GPU PhysX is not initialized.":
                raise
            substitution_calls.append(art.dof)
            # Handle construction checks only vector length, not values.
            return np.zeros(art.dof, dtype=np.float32)

    # Consume the preload-only failure in a separate system. A failed loader
    # already added actors to it, so those actors cannot be used as controls.
    failed_px = system(dt, gravity=(0, 0, -9.81), external=external)
    failed_scene = subscene(failed_px)
    with patch.object(loader, "_validated_description", return_value=stripped):
        guard_only = attempt(lambda: loader.load_into_scene(
            failed_scene, pose, True, attach_visual=False, collision=collision))
        with patch.object(art_cls, "get_qpos", construction_qpos):
            with warnings.catch_warnings(record=True) as warning_records:
                warnings.simplefilter("always")
                pads = [loader.load_into_scene(
                    scene,
                    sapien.Pose(pose.p + px.get_scene_offset(scene)) if compensate_offset else pose,
                    True, attach_visual=False, collision=collision) for scene in scenes]
    print(json.dumps({"unmodified_loader": untouched, "preload_only_bypass": guard_only,
                      "metadata_substitutions": substitution_calls,
                      "pre_init_pads": len(pads), "external_forces": external}), file=sys.stderr)
    arts = [pad.articulation for pad in pads]
    click_drives = {d.name: {"k_n_m": d.stiffness, "d_ns_m": d.damping,
                             "cap_n": d.force_limit, "target_m": d.target}
                    for d in description.joint_dynamics if d.name in preload}
    dofs = {joint.name: i for i, joint in enumerate(arts[0].get_active_joints())
            if joint.name in preload}
    steps = []
    px.gpu_init()
    rows = [articulation_row(px, art) for art in arts]

    def sample(label):
        q, qd = qstate(px)
        steps.append({"label": label, "step_count": px.step_count,
                      "pads": [{name: [q[row][idx], qd[row][idx]]
                                for name, idx in dofs.items()} for row in rows]})

    sample("immediately after gpu_init, before preload")
    px.gpu_fetch_articulation_link_data()
    root_buffer_after_init = px.cuda_articulation_link_data.torch().cpu().tolist()
    qf = px.cuda_articulation_qf.torch()
    qf.zero_()
    for name, load in preload.items():
        qf[rows[1], dofs[name]] = load
    px.gpu_apply_articulation_qf()
    sample("immediately after applying preload")
    for _ in range(8):
        px.step()
        sample("after caller step")
    # Simulate an official load record containing a preload, with no change to
    # the physics state. This exercises the diagnostic branch the bypass skipped.
    diagnostic_loads = getattr(scenes[1], diagnostics._LOADS_ATTRIBUTE)
    diagnostic_loads[arts[1]]["generalized_preload_n"] = preload
    diagnostic = attempt(lambda: diagnostics.diagnose_scene(scenes[1]))
    del diagnostic_loads[arts[1]]["generalized_preload_n"]
    return {
        "unmodified_loader": untouched, "preload_only_bypass": guard_only,
        "constructor_metadata_substitutions": substitution_calls,
        "source_file": loader.__file__, "urdf": str(description.urdf_path),
        "dt_s": px.timestep, "collision": collision, "articulation_rows": rows,
        "row_mapping": row_mapping(px, arts),
        "click_coordinates": dofs, "click_drive": click_drives, "applied_N": preload,
        "solver": [pad.solver_policy.iterations for pad in pads],
        "flags": [vars(pad.scene_flags) for pad in pads],
        "root_gpu_local_p_after_init": [root_buffer_after_init[row][0][:3] for row in rows],
        "root_offsets_m": [px.get_scene_offset(scene).tolist() for scene in scenes],
        "probe_compensated_offset": compensate_offset,
        "root_pose_readback": [attempt(art.get_root_pose) for art in arts],
        "snap_modes": [pad.snap_modes() for pad in pads],
        "handle_root_switch": attempt(lambda: pads[1].set_root_fixed(False)),
        "handle_enable_snap": attempt(lambda: pads[1].enable_snap(manual=True)),
        "diagnose_with_preload_record": diagnostic,
        "diagnose_batch_gamepads": attempt(lambda: [len(diagnostics.diagnose_scene(scene)["gamepads"])
                                                    for scene in scenes]),
        "shaft_limits": [pad._shaft_limit_mapping for pad in pads],
        "q_limits_m": {joint.name: joint.limits.tolist() for joint in arts[0].get_active_joints()
                       if joint.name in preload},
        "warnings": list(dict.fromkeys(str(w.message) for w in warning_records)),
        "samples": steps,
    }


def constraints(kind, add_constraint=True, external=True, shapes=False):
    px = system(dt=0.001, external=external)
    # Unconstrained and constrained in separate offset scenes in one GPU system.
    arts = []
    connections = []
    connection = None
    scenes = [subscene(px, 10 * i) for i in range(2)]
    for i, scene in enumerate(scenes):
        builder, root = builder_with_root(scene)
        if kind == "mimic":
            joint_link(builder, root, "a", "prismatic", (-4, 4), 1)
            joint_link(builder, root, "b", "prismatic", (-4, 4), 1)
        else:
            turn_to_z = sapien.Pose(q=[math.sqrt(.5), 0, -math.sqrt(.5), 0])
            first = joint_link(builder, root, "tilt_y", "revolute", (-1.2, 1.2), 1,
                               sapien.Pose(q=[math.sqrt(.5), 0, 0, math.sqrt(.5)]))
            joint_link(builder, first, "tilt_z", "revolute", (-1.2, 1.2), 1, turn_to_z)
        if shapes:
            for link_i, link in enumerate(builder.link_builders):
                link.add_sphere_collision(pose=sapien.Pose([0, 0, 0.03 * link_i]),
                                          radius=0.005)
        art = builder.build(fix_root_link=True)
        art.set_solver_position_iterations(32)
        art.set_solver_velocity_iterations(8)
        art.set_sleep_threshold(0)
        arts.append(art)
        if not i or not add_constraint:
            continue
        if kind == "mimic":
            a, b = art.get_active_joints()
            def add_mimic():
                art.create_mimic_joint(b, "auto", a, "auto", -0.5, -0.02)
                return repr(art.get_mimic_joints())
            connection = attempt(add_mimic)
        else:
            parent, _, child = art.get_links()
            if kind == "cone":
                frame = sapien.Pose()
                drive = scene.create_drive(parent, parent.entity_pose.inv() * child.entity_pose * frame,
                                           child, frame)
                connection = attempt(lambda: drive.set_limit_cone(0.3, 0.3, 0, 0))
                connections.append(drive)
            else:
                anchor = sapien.Pose([0.1, 0, 0])
                distance = scene.create_connection(
                    parent, parent.entity_pose.inv() * child.entity_pose * anchor, child, anchor)
                connection = attempt(lambda: distance.set_limit(0, 0.2 * math.sin(0.15), 0, 0))
                connections.append(distance)

    print(json.dumps({"constraint_added": connection, "external_forces": external}), file=sys.stderr)
    px.gpu_init()
    rows = [articulation_row(px, art) for art in arts]
    qf = px.cuda_articulation_qf.torch()
    qf.zero_()
    qf[rows, 0] = 2 if kind == "mimic" else 0.1
    if kind != "mimic":
        qf[rows, 1] = 0.08
    px.gpu_apply_articulation_qf()
    sample_steps = {0, 1, 10, 25, 50, 100, 150, 200, 250, 300}
    samples = []
    for step in range(301):
        if step in sample_steps:
            q, qd = qstate(px)
            values = [q[row][:2] for row in rows]
            metrics = ([b - 0.5 * a - 0.02 for a, b in values] if kind == "mimic"
                       else [math.acos(math.cos(y) * math.cos(z)) for y, z in values])
            samples.append({"step": step, "q": values, "qd": [qd[row][:2] for row in rows],
                            "residual_m_or_swing_rad": metrics})
        if step < 300:
            px.step()
    return {"kind": kind, "constraint_add": connection, "rows_control_then_constraint": rows,
            "row_mapping": row_mapping(px, arts),
            "link_buffer_shape": list(px.cuda_articulation_link_data.shape),
            "native_qpos_at_end": [attempt(art.get_qpos) for art in arts],
            "collision_shapes": shapes,
            "external_forces_every_iteration": external,
            "samples": samples}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("probe", choices=["b1", "b2", "b2-flag-off", "b3", "cone", "distance", "mimic"])
    parser.add_argument("--dt", type=float, default=0.004)
    parser.add_argument("--collision", default="sdf", choices=["sdf", "coacd"])
    parser.add_argument("--no-constraint", action="store_true")
    parser.add_argument("--flag-off", action="store_true")
    parser.add_argument("--shapes", action="store_true")
    parser.add_argument("--compensate-offset", action="store_true")
    args = parser.parse_args()
    PX.enable_gpu()
    if args.probe == "b1":
        data = patch_init()
    elif args.probe.startswith("b2"):
        data = force_persistence(args.probe == "b2")
    elif args.probe == "b3":
        data = click(args.dt, args.collision, not args.flag_off, args.compensate_offset)
    else:
        data = constraints(args.probe, not args.no_constraint, not args.flag_off, args.shapes)
    print(json.dumps({"probe": args.probe, "sapien": version("sapien"),
                      "torch": torch.__version__, "device": torch.cuda.get_device_name(),
                      "result": data}, indent=2))


if __name__ == "__main__":
    main()
