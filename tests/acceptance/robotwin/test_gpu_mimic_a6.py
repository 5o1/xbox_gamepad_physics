"""P0 two-slider coupling fixture using a6's four-argument native API."""

import argparse
import json
from importlib.metadata import version
from pathlib import Path

import sapien
import torch
from sapien.wrapper.articulation_builder import MimicJointRecord


def measure(before, external, api, output):
    sapien.physx.enable_gpu()
    sapien.physx.set_scene_config(gravity=(0, 0, 0), enable_tgs=True,
                                enable_external_forces_every_iteration=external)
    system = sapien.physx.PhysxGpuSystem()
    system.timestep = 0.001
    stream = torch.cuda.current_stream(system.device.cuda_id)
    system.gpu_set_cuda_stream(stream.cuda_stream)
    scenes = [sapien.Scene([system]) for _ in range(2)]
    arts = []
    for i, scene in enumerate(scenes):
        system.set_scene_offset(scene, (10 * i, 0, 0))
        builder = scene.create_articulation_builder()
        root = builder.create_link_builder()
        root.set_name("root")
        root.set_mass_and_inertia(1, sapien.Pose(), [1, 1, 1])
        for name in ("a", "b"):
            child = builder.create_link_builder(root)
            child.set_name(name + "_link")
            child.set_joint_name(name)
            child.set_joint_properties("prismatic", [[-4, 4]], sapien.Pose(), sapien.Pose())
            child.set_mass_and_inertia(1, sapien.Pose(), [1, 1, 1])
        if i and before:
            if api == "axis-explicit":
                builder.native_mimic_joints = True
            builder.mimic_joint_records.append(MimicJointRecord("b", "a", 0.5, 0.02))
        art = builder.build(fix_root_link=True)
        art.set_solver_position_iterations(32)
        art.set_solver_velocity_iterations(8)
        art.set_sleep_threshold(0)
        if i and not before:
            a, b = art.get_active_joints()
            if api == "axis-explicit":
                art.create_mimic_joint(b, "auto", a, "auto", -0.5, -0.02)
            else:
                art.create_mimic_joint(b, a, 0.5, 0.02)
        arts.append(art)

    receipt = {
        "sapien": version("sapien"), "api": api, "creation": "before" if before else "after",
        "external_forces_requested": external,
        "external_forces_readback": system.get_enable_external_forces_every_iteration(),
        "init": "pending",
    }

    def save():
        output.write_text(json.dumps(receipt, indent=2, allow_nan=False) + "\n")

    save()
    try:
        system.gpu_init()
    except RuntimeError as error:
        receipt.update(init="failed", error=str(error), step300=None)
        save()
        raise
    receipt["init"] = "ok"
    save()
    roots = [link.articulation for link in system.articulation_link_components if link.is_root]
    rows = [roots.index(art) for art in arts]
    force = system.cuda_articulation_qf.torch()
    force.zero_()
    force[rows, 0] = 2
    system.gpu_apply_articulation_qf()
    for step in range(301):
        if step in (0, 300):
            system.gpu_fetch_articulation_qpos()
            system.gpu_fetch_articulation_qvel()
            q = system.cuda_articulation_qpos.torch()[rows[1], :2].tolist()
            qd = system.cuda_articulation_qvel.torch()[rows[1], :2].tolist()
            receipt[f"step{step}"] = {"q_m": q, "qd_m_s": qd, "residual_m": q[1] - 0.5 * q[0] - 0.02}
        if step < 300:
            system.step()
    receipt["gpu_ids"] = [art.gpu_index for art in arts]
    save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--creation", choices=("before", "after"), required=True)
    parser.add_argument("--external", choices=("on", "off"), required=True)
    parser.add_argument("--api", choices=("upstream", "axis-explicit"), default="upstream")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    measure(args.creation == "before", args.external == "on", args.api, args.output)
