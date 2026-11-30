"""Exact scripted oracles and GPU timings for the a5 snap relay."""

import argparse
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np
import sapien
import torch

from tests.acceptance.robotwin.test_gpu_handle import make_system, subscene
from xbox_gamepad_physics.backends.common.signals_torch import NamedJointBatch
from xbox_gamepad_physics.robotwin import bind_gpu_batch, load_into_scene
from xbox_gamepad_physics.robotwin.snap import packaged_snap_record


def make_cpu_pad(dt, pose):
    previous = sapien.physx.get_scene_config()
    sapien.physx.set_scene_config(enable_tgs=True, enable_external_forces_every_iteration=True)
    try:
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    finally:
        sapien.physx.set_scene_config(previous)
    scene.set_timestep(dt)
    return scene, load_into_scene(scene, pose, True, attach_visual=False)


def make_gpu_pads(count, dt):
    system = make_system(dt)
    scenes = [subscene(system, (i % 32, i // 32, 0)) for i in range(count)]
    pads = [load_into_scene(scene, sapien.Pose([0, 0, 0.2]), True, attach_visual=False) for scene in scenes]
    system.gpu_init()
    return system, bind_gpu_batch(pads)


def snapshot(cpu, gpu, name):
    offset = cpu._binding(name).qpos_offset
    cj, gj = cpu._binding(name).joint, gpu._binding(name).joint
    old = cpu._snap
    reg = gpu._gpu.pads[gpu.articulation]
    state = gpu._gpu
    state.system.gpu_fetch_articulation_target_qpos()
    target = float(state.view("articulation_target_qpos")[state.rows[gpu.articulation], offset])
    cpu_values = (old._state[offset], old._side[offset], old._mode[offset],
                  cj.stiffness, cj.damping, cj.force_limit, float(cj.get_drive_target()[0]))
    gpu_values = (*reg.states[name], reg.modes[name], gj.stiffness, gj.damping, gj.force_limit, target)
    return cpu_values, gpu_values


def scripted(dt):
    system, batch = make_gpu_pads(1, dt)
    scene, cpu = make_cpu_pad(dt, sapien.Pose([0, 0, 0.2]))
    # Both scripted histories start at the same authored q, after GPU warm-up.
    batch.reset()
    gpu = batch.select(0)
    receipt = {}
    for name, law in gpu._laws.items():
        limit = gpu._motion.joint_by_name[name].upper
        near = lambda q, side: float(np.nextafter(np.float32(q), np.float32(side)))
        down = [v for threshold in (law.q_r, *law.plateau_lower)
                for v in (near(threshold, np.inf), near(threshold, -np.inf))]
        hold = [0.0, near(law.q_p, -np.inf), near(law.q_p, np.inf), 0.0,
                limit * 0.95, *down, 0.0, limit * 0.95, law.q_r * 0.98,
                law.q_v * 1.01, 0.0]
        positions = hold if not law.two_sided else [*hold, *(-q for q in hold)]
        steps = []
        for i, q in enumerate(positions):
            value = float(np.float32(q))
            cpu.set_joint_positions({name: value})
            gpu.set_joint_positions({name: value})
            cpu._snap.check()
            gpu._gpu._pre_step()
            expected, actual = snapshot(cpu, gpu, name)
            assert actual == expected, (dt, name, i, value, expected, actual)
            steps.append([i, value, *actual])
        cpu.set_joint_target(name, law.q_v)
        gpu.set_joint_target(name, law.q_v)
        expected, actual = snapshot(cpu, gpu, name)
        assert actual == expected, (name, "script", expected, actual)
        cpu.restore_passive_targets()
        gpu.restore_passive_targets()
        expected, actual = snapshot(cpu, gpu, name)
        assert actual == expected, (name, "restore", expected, actual)
        receipt[name] = steps
    return receipt


def benchmark(count, dt):
    system, batch = make_gpu_pads(count, dt)
    gpu = batch._gpu
    name = "a_press"
    limit = batch.select(0)._motion.joint_by_name[name].upper
    q = torch.zeros((count, 1), device=batch.device)
    target = NamedJointBatch((name,), q)
    ids = tuple(range(count))

    def measure(mode, samples=40):
        callback, full = [], []
        for i in range(samples + 4):
            q.zero_()
            if mode == "synchronized" and i % 2 == 0:
                q.fill_(limit * 0.95)
            if mode == "staggered":
                q[i % count] = limit * 0.95
            if mode != "steady":
                batch.set_joint_positions(target, ids)
            gpu.stream.synchronize()
            start = perf_counter_ns()
            if mode != "baseline":
                gpu._pre_step()
            gpu.stream.synchronize()
            after = perf_counter_ns()
            # The same scene is timed with the callback invoked separately.
            system.step()
            gpu.stream.synchronize()
            finish = perf_counter_ns()
            if i >= 4:
                callback.append((after - start) / 1000)
                full.append((finish - start) / 1000)
        stats = lambda values: dict(zip(("median_us", "p95_us"),
                                        map(float, np.percentile(values, (50, 95)))))
        return {"callback": stats(callback), "full_step": stats(full)}

    system.unregister_pre_step_callback(gpu.callback)
    return {mode: measure(mode) for mode in ("baseline", "steady", "staggered", "synchronized")}


def unloaded_drive_control(dt):
    """Use the same native drives and load sweep without an external contact pair."""
    receipt = {}
    record = packaged_snap_record()
    for name, sign in (("a_press", 1), ("left_shoulder_press", 1), ("dpad_vertical", -1)):
        system, batch = make_gpu_pads(1, dt)
        scene, cpu = make_cpu_pad(dt, sapien.Pose([0, 0, 0.2]))
        batch.reset()
        gpu = batch.select(0)
        column = batch.joint_names.index(name)
        baseline = cpu.articulation.get_qf().copy()
        external = torch.zeros(len(baseline), device=batch.device)
        fp = float(record["peak_force"][name]["value"])
        up, hold, down = (round(t / dt) for t in (1.0, 0.2, 4.0))
        levels = [*np.linspace(0, 1.2, up, endpoint=False), *([1.2] * hold),
                  *np.linspace(1.2, 0.0, down), *([0.0] * round(0.2 / dt))]
        cpu_trace, gpu_trace = [], []
        for step, level in enumerate(levels):
            force = sign * level * fp
            qf = baseline.copy()
            qf[column] += force
            external[column] = force
            cpu.articulation.set_qf(qf)
            gpu._gpu.apply_qf({gpu.articulation: external})
            scene.step()
            system.step()
            cpu_trace.append([step, float(level), cpu.joint_position(name), cpu.snap_states()[name]])
            gpu_trace.append([step, float(level), gpu.joint_position(name), gpu.snap_states()[name]])
        receipt[name] = {"cpu": cpu_trace, "gpu": gpu_trace}
    return receipt


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--dt", type=float, choices=(.001, .004), required=True)
    parser.add_argument("--bench", type=int, choices=(1, 64, 1024))
    parser.add_argument("--unloaded-drive-control", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.bench is not None:
        result = benchmark(args.bench, args.dt)
    elif args.unloaded_drive_control:
        result = unloaded_drive_control(args.dt)
    else:
        result = scripted(args.dt)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
