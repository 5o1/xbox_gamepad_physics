"""Native SAPIEN 3.0.3 two-hinge cone experiment. No state projection/solver.

python prototype.py --mode cpu|gpu --output results/cpu|gpu
GPU execution must be launched with CUDA_VISIBLE_DEVICES=3 on the named node.
"""
from __future__ import annotations

import argparse
import ctypes
import csv
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import sapien
import sapien.physx as px

HERE = Path(__file__).resolve().parent


def extra_constraint(scene, art, mechanism, fixture):
    """Add only a native inequality. Existing hinges own the other freedoms."""
    root, _, rod = art.get_links()
    length, theta = fixture["tip_and_anchor_length_m"], fixture["limit_rad"]
    if mechanism == "distance":
        joint = scene.create_connection(root, sapien.Pose([0, 0, length]),
                                        rod, sapien.Pose([0, 0, length]))
        joint.set_limit(0, fixture["distance_max_m"], 0, 0)
        return joint, {"requested_limit_m": [0, fixture["distance_max_m"]], "stiffness": 0,
                       "damping": 0, "parameter_readback": None,
                       "readback_reason": "Distance parameter getters are not Python-bound in 3.0.3"}
    if mechanism == "stock_d6":
        # Quaternion Ry(-pi/2) maps native joint +X to rod +Z.
        frame = sapien.Pose(q=[math.sqrt(.5), 0, -math.sqrt(.5), 0])
        joint = scene.create_drive(root, frame, rod, frame)
        joint.set_limit_cone(theta, theta, 0, 0)
        return joint, {"cone_rad_stiffness_damping": list(joint.get_limit_cone())}
    return None, {}


def tip_jacobian(q, length):
    """For Ry(a)Rx(b), tip=L*(sin(a)cos(b),-sin(b),cos(a)cos(b)).

    Virtual work: dq.T*tau = (J*dq).T*F, hence tau=J.T*F.
    Only the imposed load uses this; all joint/limit dynamics are native PhysX.
    """
    a, b = q
    sa, ca, sb, cb = math.sin(a), math.cos(a), math.sin(b), math.cos(b)
    return length * np.array([[ca*cb, -sa*sb], [0, -cb], [-sa*cb, -ca*sb]])


def measure(q, qvel, pose, force, length, t):
    frame = sapien.Pose(pose[:3], pose[3:7])
    axis = frame.to_transformation_matrix()[:3, 2].astype(float)
    tip = frame.p.astype(float) + length*axis
    angle = math.degrees(math.acos(float(np.clip(axis[2]/np.linalg.norm(axis), -1, 1))))
    distance = float(np.linalg.norm(tip - np.array([0, 0, length])))
    return [t, angle, *q, *qvel, *pose, *tip, distance, *force]


def summarize(rows, direction):
    r = np.asarray(rows, dtype=float)
    t, angle = r[:, 0], r[:, 1]
    loaded = t <= 1.0 + 1e-9
    steady = (t >= .8 - 1e-9) & loaded
    release = t >= 1.8 - 1e-9
    a, times = angle[loaded], t[loaded]
    band = (a >= 22.9) & (a <= 23.1)
    suffix = np.logical_and.accumulate(band[::-1])[::-1]
    stable = float(times[np.flatnonzero(suffix)[0]]) if suffix.any() else None
    crossings = np.flatnonzero(a >= 23)
    first_cross = float(times[crossings[0]]) if len(crossings) else None
    peaks = [i for i in range(1, len(a)-1) if a[i] >= 22.9 and a[i] > a[i-1] and a[i+1] <= a[i]]
    first = peaks[0] if peaks else None
    return {
        "steady_min_deg": float(angle[steady].min()), "steady_max_deg": float(angle[steady].max()),
        "steady_mean_deg": float(angle[steady].mean()),
        "limit_pass": bool((angle[steady] <= 23.1).all() and
                           (direction == "diagonal" or (angle[steady] >= 22.9).all())),
        "first_peak_deg": float(a[first]) if first is not None else None,
        "first_peak_time_s": float(times[first]) if first is not None else None,
        "load_peak_deg": float(a.max()), "load_peak_time_s": float(times[a.argmax()]),
        "settled_at_s": stable, "first_23_at_s": first_cross,
        "settle_after_first_23_s": stable-first_cross if stable is not None and first_cross is not None else None,
        "neutral_window_max_deg": float(angle[release].max()),
        "neutral_window_max_speed_rad_s": float(np.abs(r[release, 4:6]).max()),
        "return_pass": bool((angle[release] <= .1).all() and (np.abs(r[release, 4:6]) <= .01).all()),
        "control_exceeds_23_1": bool(angle[steady].max() > 23.1),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["cpu", "gpu"], required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--gpu-library", type=Path)
    parser.add_argument("--frictionless-diagnostic", action="store_true")
    parser.add_argument("--velocity-cap-diagnostic", action="store_true")
    args = parser.parse_args()
    fixture = json.loads((HERE/"fixture.json").read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    config = px.get_scene_config()
    config.gravity = [0, 0, 0]
    config.enable_tgs = True
    px.set_scene_config(config)
    if args.mode == "gpu":
        if args.gpu_library:
            # Same loading sequence as 3.0.3 physx.enable_gpu(), with task-local
            # prerequisite storage instead of its unbounded automatic download.
            ctypes.CDLL("libcuda.so", ctypes.RTLD_GLOBAL)
            ctypes.CDLL(str(args.gpu_library.resolve()), ctypes.RTLD_LOCAL)
            px._enable_gpu()
        else:
            px.enable_gpu()
        system = px.PhysxGpuSystem("cuda:0")
    else:
        system = px.PhysxCpuSystem()
    scene = sapien.Scene([system])
    scene.set_timestep(.001)
    cases = []
    for mechanism in ["control", "stock_d6", "distance"]:
        for direction, unit in [("diagonal", [2**-.5, 2**-.5, 0]),
                                ("x", [1, 0, 0]), ("y", [0, 1, 0])]:
            loader = scene.create_urdf_loader()
            loader.fix_root_link = True
            art = loader.load(str(HERE/"minimal.urdf"))
            art.set_solver_position_iterations(10)
            art.set_solver_velocity_iterations(1)
            art.set_sleep_threshold(0)
            for link in art.get_links():
                link.set_linear_damping(0)
                link.set_angular_damping(0)
            for joint, record in zip(art.get_active_joints(), fixture["drives"]):
                joint.set_drive_property(record["stiffness"], record["damping"], record["force_limit"], "force")
                joint.set_drive_target(record["target"])
                joint.set_friction(0 if args.frictionless_diagnostic else record["friction"])
                joint.set_max_velocity(1000 if args.velocity_cap_diagnostic else 10)
            constraint, settings = extra_constraint(scene, art, mechanism, fixture)
            cases.append(dict(name=mechanism+"_"+direction, mechanism=mechanism, direction=direction,
                              art=art, rod=art.get_links()[-1], joint=constraint, settings=settings,
                              force=np.array(unit)*fixture["load_force_n"], rows=[]))
    metadata = {"mode": args.mode, "sapien": importlib.metadata.version("sapien"),
                "cuda_visible_devices": os.environ.get("CUDA_VISIBLE_DEVICES"),
                "dt_s": .001, "steps": 2000, "system_class": type(system).__name__,
                "frictionless_diagnostic": args.frictionless_diagnostic,
                "velocity_cap_diagnostic": args.velocity_cap_diagnostic,
                "physx_version": px.version(),
                "preregistration_sha256": hashlib.sha256((HERE/"PREREGISTRATION.md").read_bytes()).hexdigest(),
                "fixture_sha256": hashlib.sha256((HERE/"fixture.json").read_bytes()).hexdigest(),
                "native_constraint_impulse": None,
                "impulse_reason": "No native D6/distance reaction readback is exposed by this Python binding"}
    if args.mode == "gpu":
        import torch
        system.gpu_init()
        qbuf = system.cuda_articulation_qpos.torch()
        vbuf = system.cuda_articulation_qvel.torch()
        fbuf = system.cuda_articulation_qf.torch()
        poses = system.cuda_rigid_body_data.torch()
        for case in cases:
            case["index"] = case["art"].gpu_index
            case["pose_index"] = case["rod"].gpu_pose_index
        metadata["cuda_device"] = torch.cuda.get_device_name(0)
        metadata["gpu_indices"] = [{"case": c["name"], "art": c["index"], "pose": c["pose_index"]} for c in cases]
    print(json.dumps(metadata), flush=True)
    def fetch():
        if args.mode == "gpu":
            system.gpu_fetch_articulation_qpos()
            system.gpu_fetch_articulation_qvel()
            system.gpu_fetch_articulation_link_pose()
            return qbuf.cpu().numpy(), vbuf.cpu().numpy(), poses.cpu().numpy()
        return None, None, None
    def state(case, arrays):
        if args.mode == "gpu":
            return arrays[0][case["index"], :2], arrays[1][case["index"], :2], arrays[2][case["pose_index"], :7]
        art, rod = case["art"], case["rod"]
        return art.get_qpos(), art.get_qvel(), np.r_[rod.pose.p, rod.pose.q]
    arrays = fetch()
    start = time.monotonic()
    for step in range(2000):
        applied = []
        if args.mode == "gpu":
            loads = np.zeros(tuple(fbuf.shape), dtype=np.float32)
        for case in cases:
            force = case["force"] if step < 1000 else np.zeros(3)
            applied.append(force)
            q, vel, pose = state(case, arrays)
            if args.mode == "cpu":
                point = (sapien.Pose(pose[:3], pose[3:7])*sapien.Pose([0, 0, fixture["tip_and_anchor_length_m"]])).p
                case["rod"].add_force_at_point(force, point)
            else:
                loads[case["index"], :2] = tip_jacobian(q, fixture["tip_and_anchor_length_m"]).T @ force
        if args.mode == "gpu":
            fbuf.copy_(torch.as_tensor(loads, device="cuda:0"))
            system.gpu_apply_articulation_qf()
        scene.step()
        arrays = fetch()
        for case, force in zip(cases, applied):
            q, vel, pose = state(case, arrays)
            case["rows"].append(measure(q, vel, pose, force, fixture["tip_and_anchor_length_m"], (step+1)*.001))
    metadata["wall_s"] = time.monotonic()-start
    results = {}
    header = ["t_s", "tilt_deg", "qx_rad", "qy_rad", "vx_rad_s", "vy_rad_s",
              "px_m", "py_m", "pz_m", "qw", "qx", "qy", "qz", "tip_x_m", "tip_y_m", "tip_z_m",
              "anchor_distance_m", "Fx_N", "Fy_N", "Fz_N"]
    for case in cases:
        with (args.output/(case["name"]+".csv")).open("w") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            writer.writerows(case["rows"])
        results[case["name"]] = {**summarize(case["rows"], case["direction"]), "constraint": case["settings"]}
    (args.output/"summary.json").write_text(json.dumps({"metadata": metadata, "cases": results}, indent=2)+"\n")
    print(json.dumps({"wall_s": metadata["wall_s"], "cases": results}), flush=True)


if __name__ == "__main__":
    main()
