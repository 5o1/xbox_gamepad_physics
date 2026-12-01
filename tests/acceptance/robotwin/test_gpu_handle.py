"""Production loader and direct-GPU buffer integration on a5."""

import argparse
import json
import math
from pathlib import Path
import warnings

import numpy as np
import sapien
import torch

from xbox_gamepad_physics.backends.common.handle import ResetRequest
from xbox_gamepad_physics.backends.common.signals_torch import NamedJointBatch
from xbox_gamepad_physics.robotwin import (
    bind_gpu_batch, diagnose_scene, gpu_force_composer, load_into_scene,
)
from xbox_gamepad_physics.robotwin.errors import SceneCompatibilityError
from xbox_gamepad_physics.robotwin.gpu import PreloadWarning


def make_system(dt, gravity=(0, 0, -9.81)):
    sapien.physx.enable_gpu()
    previous = sapien.physx.get_scene_config()
    sapien.physx.set_scene_config(gravity=gravity, enable_tgs=True,
                                enable_external_forces_every_iteration=True)
    try:
        system = sapien.physx.PhysxGpuSystem()
        system.timestep = dt
        return system
    finally:
        sapien.physx.set_scene_config(previous)


def subscene(system, offset, render=None):
    scene = sapien.Scene([system] if render is None else [system, render])
    if offset is not None:
        system.set_scene_offset(scene, offset)
    return scene


def add_slider(scene):
    builder = scene.create_articulation_builder()
    base = builder.create_link_builder()
    base.set_mass_and_inertia(1.0, sapien.Pose(), [1, 1, 1])
    base.set_name("slider_base")
    slide = builder.create_link_builder(base)
    slide.set_name("slider")
    slide.set_joint_name("slide")
    slide.set_joint_properties("prismatic", [[-0.1, 0.1]], sapien.Pose(), sapien.Pose())
    slide.set_mass_and_inertia(2.0, sapien.Pose(), [1, 1, 1])
    return builder.build(fix_root_link=True)


def check(dt):
    system = make_system(dt)
    scenes = [subscene(system, p) for p in ((2, -1, 0.5), (4, 1, -0.5), (-3, 1.5, 0.25))]
    slider = add_slider(scenes[0])
    pose = (0.13, -0.15, 0.25, 1, 0, 0, 0)
    pads = [load_into_scene(scene, pose, i != 1, attach_visual=False) for i, scene in enumerate(scenes)]
    composer = gpu_force_composer(system)
    device = torch.device("cuda", system.device.cuda_id)
    composer.apply_qf({slider: torch.tensor([1.3], device=device)})
    try:
        bind_gpu_batch(pads)
    except SceneCompatibilityError:
        pass
    else:
        raise AssertionError("GPU batch accepted before init")
    scenes[1].physx_system.gpu_init()
    batch = bind_gpu_batch((pads[2], pads[0], pads[1]))
    root = batch.root_poses()
    np.testing.assert_allclose(root[:2].tolist(), [pose, pose], atol=5e-7, rtol=0)
    assert batch.root_fixed() == (True, True, False)
    assert batch.gamepad_state().values.shape == (3, 32)
    receipt = {"first": batch.diagnostics(), "slider_row": composer.rows[slider]}
    assert len(diagnose_scene(scenes[0])["gamepads"]) == 1
    assert pads[0].joint_names == batch.joint_names

    batch.set_preload_check_idle((0, 1))
    receipt["settle"] = {}
    for step in range(1, 9):
        system.step()
        if step in (1, 3, 8):
            receipt["settle"][step] = batch.diagnostics()
    assert not any(row["preload_check"]["suspect"] for row in receipt["settle"][8])

    positions = batch.joint_positions()
    roots = batch.root_poses()
    requests = (
        ResetRequest(root_pose=batch.tensor([[0, 0, 0, 0, 0, 0, 0]])),
        ResetRequest(joint_velocities=NamedJointBatch(("bad_name",), batch.tensor([[0.0]]))),
        ResetRequest(root_twist=batch.tensor([[1, 0, 0, 0, 0, 0]])),
    )
    for request in requests:
        try:
            batch.reset(request, (1,))
        except ValueError:
            pass
        else:
            raise AssertionError("invalid reset accepted")
        assert torch.equal(positions, batch.joint_positions())
        assert torch.equal(roots, batch.root_poses())
    fixed_pose = (0.21, 0.12, 0.35, math.sqrt(0.5), 0, 0, math.sqrt(0.5))
    batch.reset(ResetRequest(root_pose=batch.tensor([fixed_pose])), (1,))
    np.testing.assert_allclose(batch.root_poses((1,)).tolist(), [fixed_pose], atol=5e-7, rtol=0)
    assert torch.equal(roots[0], batch.root_poses((0,))[0])
    batch.reset(ResetRequest(root_twist=batch.tensor([[0.1, 0, 0, 0, 0, 0]])), (2,))
    assert float(batch.root_twists((2,))[0, 0]) > 0.09
    assert batch.set_root_fixed(True, (2,))[2]["from"] == "moving"
    assert batch.set_root_fixed(True, (2,)) == {}
    system.step()
    np.testing.assert_allclose(batch.root_twists((2,)).tolist(), np.zeros((1, 6)), atol=1e-7)
    assert batch.set_root_fixed(False, (2,))[2]["from"] == "fixed"
    np.testing.assert_allclose(batch.root_twists((2,)).tolist(), np.zeros((1, 6)), atol=1e-7)

    efforts = torch.zeros(pads[0].articulation.dof, device=device)
    left = batch.joint_names.index("left_stick_click")
    efforts[left] = 2.0
    composer.apply_qf({pads[0].articulation: efforts})
    assert abs(float(composer.last_qf[composer.rows[pads[0].articulation], left]) + 5.4) < 1e-6
    added = subscene(system, (5, 2, 1))
    pad = load_into_scene(added, pose, True, attach_visual=False)
    system.gpu_init()
    receipt["reinit"] = bind_gpu_batch((*pads, pad)).diagnostics()
    assert all(row["generation"] == 2 for row in receipt["reinit"])
    assert abs(float(composer.last_qf[composer.rows[slider], 0]) - 1.3) < 1e-6
    assert abs(receipt["reinit"][0]["commanded_qf"]["left_stick_click"] + 5.4) < 1e-6

    # Simulate an external caller violating the command ownership contract.
    target = pad.articulation
    row = composer.rows[target]
    pad.set_preload_check_idle()
    qf = system.cuda_articulation_qf.torch()
    qf[row].zero_()
    system.gpu_apply_articulation_qf()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always", PreloadWarning)
        for _ in range(8):
            system.step()
    assert sum(isinstance(item.message, PreloadWarning) for item in caught) == 1
    receipt["after_bypass"] = bind_gpu_batch((pad,)).diagnostics()[0]
    assert receipt["after_bypass"]["preload_check"]["suspect"]

    system.step_start()
    try:
        system.gpu_init()
    except RuntimeError as error:
        assert "pending physics step" in str(error)
        assert not composer.ready and composer.generation == 2
        receipt["failed_init"] = str(error)
    else:
        raise AssertionError("gpu_init accepted a pending split step")
    finally:
        system.step_finish()
    system.gpu_init()
    assert composer.ready and composer.generation == 3
    assert abs(float(composer.last_qf[composer.rows[slider], 0]) - 1.3) < 1e-6
    upper = pad._motion.joint_by_name["a_press"].upper
    pad.set_joint_positions({"a_press": 0.9 * upper})
    assert pad.snap_states()["a_press"] == "released"
    system.step()
    receipt["automatic_snap"] = pad.snap_states()["a_press"]
    assert receipt["automatic_snap"] == "pressed"
    return receipt


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--dt", type=float, choices=(0.001, 0.004), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(check(args.dt), indent=2) + "\n")
