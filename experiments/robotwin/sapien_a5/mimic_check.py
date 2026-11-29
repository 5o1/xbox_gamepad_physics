"""a5 rev3 native mimic joints: cross-build and work-conjugacy checks (CPU, no renderer).

    python mimic_check.py run --output DIR          # default URDF <mimic> path (fixed tendons)
    python mimic_check.py compare --reference DIR --candidate DIR
    python mimic_check.py impulse --output OUT.json  # native vs tendon impulse direction

run      Loads two URDFs with <mimic> through SAPIEN's default loader path (fixed tendons with
         stiffness 1e5): a serial finger (the follower's parent is the leader's child) and two
         sibling sliders. Steps 1000 times at 1 ms with fixed joint forces and saves qpos/qvel.
         With the rev3 switch off this path must be bitwise identical to rev2.
compare  Bitwise comparison of two run outputs.
impulse  From a settled rest (500 steps at q0 without load), one step with a generalized force
         f on the leader only, differenced against an identical run without it. With the free articulation's
         inverse mass from unit-force responses, the coupling's generalized impulse is
         g = M qdd - f. Reports its direction for the native hard mimic and for the default
         fixed tendon, against (-m, 1) and (1 - m, 1) in (leader, follower) order. Report-only.
"""
import argparse
import json
from pathlib import Path
import tempfile

import numpy as np

M, O = 0.6, 0.05
INERTIAL = '<inertial><origin xyz="0 {y} 0"/><mass value="{m}"/><inertia ixx="{i}" iyy="{i}" izz="{i}" ixy="0" ixz="0" iyz="0"/></inertial>'
def finger(scale=1.0):
    """Serial finger; scale multiplies link masses and inertias (1: k h^2 / I of the default
    1e5 tendon is about 50 on the distal joint; 100: about 0.5)."""
    return FINGER_TEMPLATE.format(
        base=INERTIAL.format(y=0, m=0.1 * scale, i=1e-4 * scale),
        proximal=INERTIAL.format(y=0.025, m=0.02 * scale, i=5e-6 * scale),
        distal=INERTIAL.format(y=0.02, m=0.01 * scale, i=2e-6 * scale))


FINGER_TEMPLATE = f"""<?xml version="1.0"?>
<robot name="finger">
  <link name="base">{{base}}</link>
  <link name="proximal">{{proximal}}</link>
  <link name="distal">{{distal}}</link>
  <joint name="leader" type="revolute"><parent link="base"/><child link="proximal"/><axis xyz="1 0 0"/>
    <limit lower="-3" upper="3" effort="10" velocity="100"/></joint>
  <joint name="follower" type="revolute"><parent link="proximal"/><child link="distal"/><origin xyz="0 0.05 0"/><axis xyz="1 0 0"/>
    <limit lower="-3" upper="3" effort="10" velocity="100"/><mimic joint="leader" multiplier="{M}" offset="{O}"/></joint>
</robot>
"""
FINGER = finger()
SIBLINGS = f"""<?xml version="1.0"?>
<robot name="gripper">
  <link name="base">{INERTIAL.format(y=0, m=0.1, i=1e-4)}</link>
  <link name="left">{INERTIAL.format(y=0, m=0.02, i=5e-6)}</link>
  <link name="right">{INERTIAL.format(y=0, m=0.02, i=5e-6)}</link>
  <joint name="leader" type="prismatic"><parent link="base"/><child link="left"/><axis xyz="1 0 0"/>
    <limit lower="-0.1" upper="0.1" effort="10" velocity="100"/></joint>
  <joint name="follower" type="prismatic"><parent link="base"/><child link="right"/><origin xyz="0 0.05 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.1" upper="0.1" effort="10" velocity="100"/><mimic joint="leader" multiplier="{M}" offset="{O / 10}"/></joint>
</robot>
"""


def scene_and_loader(native=False):
    import sapien
    sapien.physx.set_scene_config(gravity=[0, 0, 0])
    try:
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    finally:
        sapien.physx.set_scene_config()
    scene.set_timestep(0.001)
    loader = scene.create_urdf_loader()
    loader.fix_root_link = True
    if native:
        loader.native_mimic_joints = True
    return scene, loader


def write(text):
    path = Path(tempfile.mkdtemp()) / "model.urdf"
    path.write_text(text)
    return str(path)


def run(args):
    import importlib.metadata
    args.output.mkdir(parents=True, exist_ok=False)
    for name, urdf, load in (("finger", FINGER, [0.004, -0.003]), ("siblings", SIBLINGS, [0.2, -0.1])):
        scene, loader = scene_and_loader()
        art = loader.load(write(urdf))
        art.set_qf(np.asarray(load, dtype=np.float32))
        q, v = [], []
        for _ in range(1000):
            scene.step()
            q.append(np.asarray(art.get_qpos()).copy())
            v.append(np.asarray(art.get_qvel()).copy())
        np.savez(args.output / f"{name}.npz", qpos=np.asarray(q), qvel=np.asarray(v))
    (args.output / "meta.json").write_text(json.dumps({"sapien": importlib.metadata.version("sapien")}) + "\n")
    print("ok", args.output)


def compare(args):
    result = {}
    for name in ("finger", "siblings"):
        a, b = np.load(args.reference / f"{name}.npz"), np.load(args.candidate / f"{name}.npz")
        result[name] = {key: bool(np.array_equal(a[key], b[key])) for key in ("qpos", "qvel")}
    result["all_bitwise_equal"] = all(all(v.values()) for k, v in result.items() if isinstance(v, dict))
    for side in ("reference", "candidate"):
        result[side] = json.loads((getattr(args, side) / "meta.json").read_text())
    print(json.dumps(result, indent=1))
    raise SystemExit(0 if result["all_bitwise_equal"] else 1)


def impulse(args):
    out = {"m": M, "offset": O, "models": {}}
    for scale in (1.0, 100.0):
        out["models"][f"finger_x{scale:g}"] = impulse_one(scale)
    args.output.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=1))


def impulse_one(scale):
    dt, f = 0.001, 1e-4 * scale
    q0 = np.array([0.0, O], dtype=np.float32)
    urdf = write(finger(scale))

    def articulation(mode):
        scene, loader = scene_and_loader(native=(mode == "native"))
        if mode == "free":
            builder = loader.load_file_as_articulation_builder(urdf)
            builder.mimic_joint_records.clear()
            art = builder.build(fix_root_link=True)
        else:
            art = loader.load(urdf)
        for joint in art.get_active_joints():  # isolate the coupling: no drive, no friction
            joint.set_drive_properties(0.0, 0.0)
            joint.set_friction(0.0)
        return scene, art

    def accel(mode, load):
        """Paired, deterministic runs: two fresh identical simulations settle 500 steps at q0
        without load; one then steps with the load and one without; the velocity difference
        over dt is the load's effect."""
        velocities = []
        for applied in (np.asarray(load, dtype=np.float32), np.zeros(2, dtype=np.float32)):
            scene, art = articulation(mode)
            art.set_qpos(q0)
            art.set_qvel(np.zeros(2, dtype=np.float32))
            art.set_qf(np.zeros(2, dtype=np.float32))
            for _ in range(500):
                scene.step()
            art.set_qf(applied)
            scene.step()
            velocities.append(np.asarray(art.get_qvel(), dtype=float))
        return (velocities[0] - velocities[1]) / dt, velocities[0]

    inverse_mass = np.stack([accel("free", [f, 0.0])[0] / f, accel("free", [0.0, f])[0] / f], axis=1)
    mass = np.linalg.inv(inverse_mass)
    asymmetry = float(abs(mass[0, 1] - mass[1, 0]) / abs(mass).max())
    out = {"scale": scale, "f_on_leader": f, "mass_matrix": mass.tolist(),
           "mass_matrix_relative_asymmetry": asymmetry,
           "mass_matrix_positive_definite": bool(np.all(np.linalg.eigvalsh((mass + mass.T) / 2) > 0))}
    for mode in ("native", "tendon"):
        a, v_after = accel(mode, [f, 0.0])
        g = mass @ a - np.array([f, 0.0])
        unit = g / np.linalg.norm(g)
        cos = lambda d: float(abs(unit @ (np.asarray(d) / np.linalg.norm(d))))
        out[mode] = {"velocity_after_one_step": v_after.tolist(), "acceleration": a.tolist(),
                     "g": g.tolist(), "ratio_leader_over_follower": float(g[0] / g[1]),
                     "cos_with_(-m,1)": cos([-M, 1.0]), "cos_with_(1-m,1)": cos([1 - M, 1.0])}
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run")
    r.add_argument("--output", type=Path, required=True)
    c = sub.add_parser("compare")
    c.add_argument("--reference", type=Path, required=True)
    c.add_argument("--candidate", type=Path, required=True)
    i = sub.add_parser("impulse")
    i.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    {"run": run, "compare": compare, "impulse": impulse}[args.command](args)


if __name__ == "__main__":
    main()
