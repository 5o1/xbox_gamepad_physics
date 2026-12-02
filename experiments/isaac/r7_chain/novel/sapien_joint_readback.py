"""Read back every active SAPIEN joint property after public loading (no stepping).

Usage: python sapien_joint_readback.py --resources R --output out.json
Loads full_controls (1 ms and 4 ms scenes) and left_stick (4 ms) with the public loader and
records max velocity, drive, limit, friction and armature values plus solver iterations.
"""
import argparse
import json
from pathlib import Path

import sapien
from xbox_gamepad_physics.robotwin import load_into_scene


def joint_record(joint):
    return {"max_velocity": float(joint.get_max_velocity()), "stiffness": float(joint.stiffness),
            "damping": float(joint.damping), "force_limit": float(joint.force_limit),
            "drive_mode": str(joint.get_drive_mode()), "limits": joint.get_limits().tolist(),
            "friction": float(joint.get_friction()), "armature": joint.get_armature().tolist(),
            "drive_target": joint.get_drive_target().tolist()}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--resources", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    from unittest.mock import patch
    result = {"sapien": sapien.__version__, "loads": {}}
    for profile, dt, collision in (("full_controls", .004, "sdf"), ("full_controls", .001, "sdf"), ("left_stick", .004, "coacd")):
        # CPU-only scene without a render system, as tests/acceptance/robotwin/run_suite.py.
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        scene.set_timestep(dt)
        with patch("xbox_gamepad_physics.resources.resource_root", return_value=a.resources.resolve()):
            pad = load_into_scene(scene, sapien.Pose(), fixed_root=True, profile=profile,
                                  attach_visual=False, collision=collision)
        art = pad.articulation
        result["loads"][f"{profile}@{dt}/{collision}"] = {
            "solver_iterations": [art.get_solver_position_iterations(), art.get_solver_velocity_iterations()],
            "joints": {j.name: joint_record(j) for j in art.get_active_joints()}}
    a.output.write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
