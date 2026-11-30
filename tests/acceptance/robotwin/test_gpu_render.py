"""Render matched CPU/GPU gamepad states using native SAPIEN cameras."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import sapien

from tests.acceptance.robotwin.test_gpu_handle import make_system, subscene
from xbox_gamepad_physics.backends.common.signals_torch import NamedJointBatch
from xbox_gamepad_physics.robotwin import bind_gpu_batch, bind_gpu_render, load_into_scene


def configure_scene(scene):
    scene.set_ambient_light([0.45, 0.45, 0.45])
    scene.add_directional_light([0.3, -0.4, -1.0], [2.8, 2.8, 2.8], shadow=False)
    camera = scene.add_camera("pad", 512, 384, math.radians(42), 0.005, 5)
    position = np.array([0.01, -0.20, 0.25])
    forward = -position / np.linalg.norm(position)
    left = np.cross([0, 0, 1], forward)
    left /= np.linalg.norm(left)
    up = np.cross(forward, left)
    matrix = np.eye(4, dtype=np.float32)
    matrix[:3, :3] = np.column_stack((forward, left, up))
    matrix[:3, 3] = position
    camera.local_pose = sapien.Pose(matrix)
    return camera


def rgb(array):
    return np.clip(np.rint(array[..., :3] * 255), 0, 255).astype(np.uint8)


def render_pair(count, output):
    system = make_system(0.001)
    scenes = [subscene(system, (2 * (i + 1), i % 2, 0.25), sapien.render.RenderSystem(system.device))
              for i in range(count)]
    gpu_pads = [load_into_scene(scene, sapien.Pose(), True) for scene in scenes]
    cameras = [configure_scene(scene) for scene in scenes]
    system.gpu_init()
    batch = bind_gpu_batch(gpu_pads)
    for camera, pad in zip(cameras, gpu_pads):
        camera.set_gpu_pose_batch_index(pad.articulation.root.gpu_pose_index)

    bind = bind_gpu_render(gpu_pads, cameras=cameras)
    group = bind.update_render()
    group.take_picture()
    neutral = rgb(group.get_picture_cuda("Color").torch().cpu().numpy())
    commands = (
        ("a_press", "left_stick_x", "left_trigger_hinge"),
        ("b_press", "right_stick_y", "right_trigger_hinge"),
        ("x_press", "left_stick_y", "right_trigger_hinge"),
        ("y_press", "right_stick_x", "left_trigger_hinge"),
    )
    state_targets = []
    for i, controls in enumerate(commands[:count]):
        pad = gpu_pads[i]
        joints = [pad._motion.joint_by_name[name] for name in controls]
        target = {joint.name: max((joint.upper, joint.lower), key=abs) * (0.65 + 0.1 * (i % 2))
                  for joint in joints}
        state_targets.append(target)
        batch.set_joint_positions(NamedJointBatch(tuple(target), batch.tensor([list(target.values())])), (i,))
    physics_q = batch.joint_positions().cpu().tolist()
    group = bind.update_render()
    group.take_picture()
    gpu_images = rgb(group.get_picture_cuda("Color").torch().cpu().numpy())

    cpu_scene = sapien.Scene([sapien.physx.PhysxCpuSystem(), sapien.render.RenderSystem(system.device)])
    cpu_scene.set_timestep(0.001)
    cpu_pad = load_into_scene(cpu_scene, sapien.Pose(), True)
    cpu_camera = configure_scene(cpu_scene)
    cpu_images = []
    output.mkdir(parents=True, exist_ok=True)
    for i, positions in enumerate(physics_q):
        cpu_pad.set_joint_positions(dict(zip(batch.joint_names, positions)))
        cpu_scene.update_render()
        cpu_camera.take_picture()
        image = rgb(cpu_camera.get_picture("Color"))
        cpu_images.append(image)
        Image.fromarray(image).save(output / f"env-{i}-cpu.png")
        Image.fromarray(gpu_images[i]).save(output / f"env-{i}-gpu.png")
        Image.fromarray(neutral[i]).save(output / f"env-{i}-neutral.png")
        diff = np.abs(image.astype(np.int16) - gpu_images[i].astype(np.int16))
        Image.fromarray(np.minimum(diff * 4, 255).astype(np.uint8)).save(output / f"env-{i}-diff.png")
    errors = [[float(np.abs(gpu.astype(np.float32) - cpu).mean()) for cpu in cpu_images]
              for gpu in gpu_images]
    changed = [float(np.abs(gpu.astype(np.float32) - neutral[i]).mean())
               for i, gpu in enumerate(gpu_images)]
    receipt = {"envs": count, "device": system.device.pci_string, "q": physics_q,
               "commands": state_targets, "mean_absolute_rgb_error_u8": errors,
               "mean_absolute_rgb_change_from_neutral_u8": changed}
    (output / "results.json").write_text(json.dumps(receipt, indent=2) + "\n")
    assert all(change > 0 for change in changed)
    assert all(errors[i][i] < changed[i] for i in range(count))
    assert all(errors[i][i] < errors[i][j] for i in range(count) for j in range(count) if i != j)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--envs", type=int, choices=(1, 4), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    render_pair(args.envs, args.output)
