"""Measure native joint coupling through the a5 articulation builder on the GPU node."""

import argparse
import json
from dataclasses import dataclass
from importlib.metadata import version

import numpy as np
import sapien
from sapien.wrapper.articulation_builder import MimicJointRecord

import probe as g1


@dataclass(frozen=True)
class Case:
    cpu: bool = False
    cpu_post_insertion: bool = False
    flag: bool = True
    offset: float = 0.02
    multiplier: float = 0.5
    dofs: int = 2
    mimics: int = 1
    scenes: int = 2


CASES = {
    "baseline": Case(),
    "flag_off": Case(flag=False),
    "zero_offset": Case(offset=0),
    "negative_multiplier": Case(multiplier=-0.5),
    "extra_dof": Case(dofs=3),
    "two_mimics": Case(dofs=3, mimics=2),
    "one_scene": Case(scenes=1),
    "cpu": Case(cpu=True),
    "cpu_post": Case(cpu=True, cpu_post_insertion=True),
}


def measure(case):
    px = sapien.physx
    if case.cpu:
        px.set_scene_config(gravity=[0, 0, 0], enable_tgs=True,
                            enable_external_forces_every_iteration=case.flag)
        system = px.PhysxCpuSystem()
        system.timestep = 0.001
    else:
        px.enable_gpu()
        system = g1.system(dt=0.001, external=case.flag)

    scenes = [sapien.Scene([system]) for _ in range(case.scenes)]
    if not case.cpu:
        for i, scene in enumerate(scenes):
            system.set_scene_offset(scene, [10 * i, 0, 0])
    articulations = []
    for i, scene in enumerate([scenes[0], scenes[-1]]):
        builder, root = g1.builder_with_root(scene)
        for name in "abc"[:case.dofs]:
            g1.joint_link(builder, root, name, "prismatic", (-4, 4), 1)
        if i and not case.cpu_post_insertion:
            builder.native_mimic_joints = True
            builder.mimic_joint_records.append(MimicJointRecord("b", "a", case.multiplier, case.offset))
            if case.mimics == 2:
                builder.mimic_joint_records.append(MimicJointRecord("c", "a", 0.25, 0))
        art = builder.build(fix_root_link=True)
        art.set_solver_position_iterations(32)
        art.set_solver_velocity_iterations(8)
        art.set_sleep_threshold(0)
        if i and case.cpu and case.cpu_post_insertion:
            leader, follower = art.get_active_joints()
            art.create_mimic_joint(follower, "auto", leader, "auto", -case.multiplier, -case.offset)
        articulations.append(art)

    if case.cpu:
        system.step()
    else:
        system.gpu_init()
        rows = [g1.articulation_row(system, art) for art in articulations]
        force = system.cuda_articulation_qf.torch()
        force.zero_()
        force[rows, 0] = 2
        system.gpu_apply_articulation_qf()
    assert len(articulations[1].get_mimic_joints()) == case.mimics
    samples = []
    for step in range(301):
        if step in (0, 300):
            if case.cpu:
                q, qd = articulations[1].get_qpos().tolist(), articulations[1].get_qvel().tolist()
            else:
                positions, velocities = g1.qstate(system)
                q, qd = positions[rows[1]][:case.dofs], velocities[rows[1]][:case.dofs]
            residuals = [q[1] - case.multiplier * q[0] - case.offset]
            if case.mimics == 2:
                residuals.append(q[2] - 0.25 * q[0])
            samples.append(dict(step=step, q=q, qd=qd, residual_m=residuals))
        if step < 300:
            if case.cpu:
                load = np.zeros(case.dofs, dtype=np.float32)
                load[0] = 2
                for art in articulations:
                    art.set_qf(load)
            system.step()
    return dict(case=vars(case), sapien=version("sapien"), init="ok",
                flag_readback=system.get_enable_external_forces_every_iteration(),
                samples=samples)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    name = parser.parse_args().case
    print(json.dumps(measure(CASES[name]), indent=2))
