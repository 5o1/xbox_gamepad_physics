#!/usr/bin/env python3
"""Check API effects on a5 GPU fixtures and print JSON."""
import argparse
import json

import sapien

from probe import PX, articulation_row, attempt, qstate, row_mapping, slider, subscene, system


def articulation_state():
    px = system(external=False)
    scenes = [subscene(px, x) for x in (0, 10)]
    arts = [slider(scene, fixed=False, drive=(0, 5, 20)) for scene in scenes]
    px.gpu_init()
    art, other = arts
    active = art.get_active_joints()[0]
    row = articulation_row(px, art)
    events = []
    callback = px.register_pre_step_callback(lambda: events.append(px.step_count))
    band = attempt(lambda: px.register_pre_step_band_callback(art, [-0.01], [0.01], lambda: None))
    result = {
        "row_mapping": row_mapping(px, arts),
        "pre_step_band": band,
        "get_qvel": attempt(art.get_qvel), "set_qvel": attempt(lambda: art.set_qvel([0.2])),
        "get_qf": attempt(art.get_qf), "set_qf": attempt(lambda: art.set_qf([1])),
        "get_qacc": attempt(art.get_qacc),
        "set_qacc": attempt(lambda: art.set_qacc([1])),
        "get_incoming_joint_forces": attempt(art.get_link_incoming_joint_forces),
        "apply_force_at_point": attempt(lambda: art.get_links()[1].add_force_at_point([1, 0, 0], [0, 0, 0])),
    }

    def data():
        px.gpu_fetch_articulation_link_data()
        return px.cuda_articulation_link_data.torch().cpu().tolist()

    def targets():
        px.gpu_fetch_articulation_target_qpos()
        px.gpu_fetch_articulation_target_qvel()
        return {"q_target": px.cuda_articulation_target_qpos.torch().cpu().tolist(),
                "qd_target": px.cuda_articulation_target_qvel.torch().cpu().tolist()}

    result["initial_link_data"] = data()
    result["positions_via_native"] = [attempt(a.get_qpos) for a in arts]
    result["set_qpos"] = attempt(lambda: art.set_qpos([0.02]))
    result["q_after_native_set"] = qstate(px)
    result["set_qpos_other"] = attempt(lambda: other.set_qpos([-0.03]))
    result["q_after_other_set"] = qstate(px)

    result["native_drive_calls"] = {
        "set_k_d_cap": attempt(lambda: active.set_drive_properties(120, 5, force_limit=20)),
        "set_target": attempt(lambda: active.set_drive_target(0.08)),
        "set_velocity_target": attempt(lambda: active.set_drive_velocity_target(0.12)),
        "read_stiffness": active.stiffness, "read_damping": active.damping,
        "read_force_limit": active.force_limit,
        "read_target": attempt(active.get_drive_target),
        "read_velocity_target": attempt(active.get_drive_velocity_target),
    }
    result["gpu_targets_after_native_calls"] = targets()
    px.step()
    result["state_after_native_calls_and_step"] = qstate(px)
    result["gpu_targets_after_native_calls_and_step"] = targets()
    px.cuda_articulation_target_qpos.torch()[row, 0] = -0.08
    px.cuda_articulation_target_qvel.torch()[row, 0] = -0.12
    px.gpu_apply_articulation_target_position()
    px.gpu_apply_articulation_target_velocity()
    px.step()
    result["gpu_targets_after_buffer_apply"] = targets()
    result["native_target_after_gpu_apply"] = [attempt(active.get_drive_target),
                                              attempt(active.get_drive_velocity_target)]
    result["state_after_buffer_apply_and_step"] = qstate(px)

    result["native_root_setters"] = {
        "pose": attempt(lambda: other.set_root_pose(sapien.Pose([0, 0, 0.25]))),
        "linear": attempt(lambda: other.set_root_linear_velocity([0, 0, 0.5])),
        "angular": attempt(lambda: other.set_root_angular_velocity([0, 0, 0.25])),
    }
    result["gpu_after_native_root_writes"] = data()
    px.step()
    result["gpu_after_native_root_writes_and_step"] = data()
    result["native_after_root_writes_and_step"] = [
        {"root_pose": attempt(a.get_root_pose), "entity_pose": attempt(lambda: a.root.entity_pose),
         "native_linear": attempt(a.get_root_linear_velocity),
         "native_angular": attempt(a.get_root_angular_velocity)} for a in arts]

    px.gpu_fetch_articulation_link_data()
    links = px.cuda_articulation_link_data.torch()
    second_row = articulation_row(px, other)
    links[second_row, 0, 2] = 0.4
    links[second_row, 0, 9] = 0.5
    links[second_row, 0, 12] = 0.25
    px.gpu_apply_articulation_root_data()
    px.gpu_update_articulation_kinematics()
    result["gpu_after_root_data_apply"] = data()
    px.step()
    result["gpu_after_root_data_apply_and_step"] = data()
    result["native_after_root_data_apply_and_step"] = [
        {"root_pose": attempt(a.get_root_pose), "entity_pose": attempt(lambda: a.root.entity_pose),
         "native_linear": attempt(a.get_root_linear_velocity),
         "native_angular": attempt(a.get_root_angular_velocity)} for a in arts]
    for a in arts:
        a_index = articulation_row(px, a)
        result[f"scene_articulations_row_{a_index}"] = [
            articulation_row(px, found) for found in scenes[a_index].get_all_articulations()]

    result["native_root_type_before"] = other.root.joint.type
    result["native_fix_call"] = attempt(lambda: setattr(other.root.joint, "type", "fixed"))
    result["native_root_type_after"] = other.root.joint.type
    result["native_wake_up"] = attempt(other.root.wake_up)
    px.step()
    result["gpu_after_fix_and_one_step"] = data()
    result["native_release_call"] = attempt(lambda: setattr(other.root.joint, "type", "free"))
    result["native_root_type_released"] = other.root.joint.type
    px.step_start()
    result["pending_fetch"] = attempt(px.gpu_fetch_articulation_qpos)
    px.step_finish()
    result["gpu_after_release_and_one_step"] = data()
    px.unregister_pre_step_callback(callback)
    px.step()
    result["plain_callback_at_step_counts"] = events
    result["final_step_count"] = px.step_count
    return result


def contacts():
    px = system(gravity=(0, 0, -9.81), external=False)
    scene = subscene(px)
    floor_builder = scene.create_actor_builder()
    floor_builder.add_box_collision(half_size=[0.3, 0.3, 0.05])
    floor = floor_builder.build_static("floor").find_component_by_type(PX.PhysxRigidStaticComponent)
    box_builder = scene.create_actor_builder()
    box_builder.add_box_collision(half_size=[0.025] * 3)
    box_builder.set_initial_pose(sapien.Pose([0, 0, 0.085]))
    box = box_builder.build("box").find_component_by_type(PX.PhysxRigidDynamicComponent)
    px.gpu_init()
    pair = px.gpu_create_contact_pair_impulse_query([(box, floor)])
    body = px.gpu_create_contact_body_impulse_query([box])
    traces = []
    for step in range(1, 26):
        px.step()
        if step in (1, 5, 10, 15, 20, 25):
            px.gpu_query_contact_pair_impulses(pair)
            px.gpu_query_contact_body_impulses(body)
            px.gpu_fetch_rigid_dynamic_data()
            traces.append({"step": step, "pair_Ns": pair.cuda_impulses.torch().cpu().tolist(),
                           "body_Ns": body.cuda_impulses.torch().cpu().tolist(),
                           "box_gpu_data": px.cuda_rigid_dynamic_data.torch()[box.gpu_index].cpu().tolist(),
                           "box_pose": attempt(lambda: box.pose),
                           "entity_pose": attempt(lambda: box.entity_pose),
                           "legacy_velocity": attempt(lambda: box.linear_velocity)})
    return {"cpu_scene_get_contacts": attempt(scene.get_contacts),
            "cpu_force": attempt(lambda: box.add_force_at_point([0, 0, 1], [0, 0, 0])),
            "samples": traces}


def batch():
    px = system(external=True)
    scenes = [subscene(px, 2 * i) for i in range(32)]
    arts = [slider(scene) for scene in scenes]
    px.gpu_init()
    forces = px.cuda_articulation_qf.torch()
    forces.zero_()
    for i, art in enumerate(arts):
        forces[articulation_row(px, art), 0] = (-1) ** i * (i + 1) / 10
    px.gpu_apply_articulation_qf()
    for _ in range(3):
        px.step()
    _, qd = qstate(px)
    map_ = row_mapping(px, arts)
    errors = [qd[item["row"]][0] / (3 * px.timestep) - (-1) ** i * (i + 1) / 20
              for i, item in enumerate(map_)]
    return {"rows": map_, "dt_s": px.timestep, "qvel_m_s": qd, "qf_N": forces.cpu().tolist(),
            "worst_absolute_acceleration_error_m_s2": max(map(abs, errors)),
            "max_native_index": max(item["native"] for item in map_)}


def reinitialize():
    px = system()
    first_scene = subscene(px)
    first = slider(first_scene)
    px.gpu_init()
    px.cuda_articulation_qf.torch().fill_(6)
    px.gpu_apply_articulation_qf()
    px.step()
    initial = qstate(px)[1]
    second_scene = subscene(px, 10)
    second = slider(second_scene)
    pre_init_step = px.step_count
    px.gpu_init()
    rows = [articulation_row(px, art) for art in (first, second)]
    after_init = qstate(px)[1]
    fresh_buffer = px.cuda_articulation_qf.torch().cpu().tolist()
    px.step()
    after_no_reapply = qstate(px)[1]
    px.cuda_articulation_qf.torch().zero_()
    px.cuda_articulation_qf.torch()[rows[1], 0] = 8
    px.gpu_apply_articulation_qf()
    px.step()
    return {"dt_s": px.timestep, "rows": rows, "steps_before_reinit": pre_init_step,
            "before_reinit_qvel": initial, "after_reinit_qvel": after_init,
            "new_qf_buffer": fresh_buffer, "no_reapply_qvel": after_no_reapply,
            "after_new_buffer_apply_qvel": qstate(px)[1]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("probe", choices=["articulation", "contacts", "batch", "reinitialize"])
    args = parser.parse_args()
    PX.enable_gpu()
    probes = {"articulation": articulation_state, "contacts": contacts,
              "batch": batch, "reinitialize": reinitialize}
    print(json.dumps(probes[args.probe](), indent=2))


if __name__ == "__main__":
    main()
