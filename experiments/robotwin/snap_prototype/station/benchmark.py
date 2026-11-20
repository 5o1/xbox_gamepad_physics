"""Instrument AQ's existing station benchmark without changing its physics.

The AQ probe is an external read-only input, copied into build/ for this run.
All scene construction, station gains, input scheduling and contact preparation
come from that probe. Individual step arrays are saved outside Git.
"""
import argparse
import ctypes
import inspect
from dataclasses import asdict
import hashlib
import importlib.metadata
import importlib.util
import json
import os
from pathlib import Path
import platform
import time
from unittest.mock import patch

import numpy as np


def load_probe(path):
    spec = importlib.util.spec_from_file_location("aq_engine_probe", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--aq-probe", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--condition", choices=["static", "active", "contact"], required=True)
    p.add_argument("--iterations", nargs=2, type=int)
    p.add_argument("--variant", default="default")
    p.add_argument("--sleep-threshold", type=float)
    p.add_argument("--batch-size", type=int)
    p.add_argument("--batch-library", type=Path)
    p.add_argument("--steps", type=int, default=3000)
    p.add_argument("--repetitions", type=int, default=3)
    p.add_argument("--always-awake", action="store_true",
                   help="Wake the gamepad before every backend step; include wake/readback in full-step timing")
    p.add_argument("--config", choices=["base", "wheel_ctrl", "flag", "flag_32", "it32"], required=True)
    p.add_argument("--behavior", action="store_true")
    p.add_argument("--sim-clock", action="store_true", help="Use the ST-1 probe clock for active timing")
    p.add_argument("--library", type=Path, required=True)
    p.add_argument("--station-commit", required=True)
    a = p.parse_args()
    a.iterations = [32, 1] if a.config in ("flag_32", "it32") else None
    a.always_awake = True
    flag = a.config in ("flag", "flag_32")
    expected_version = "3.0.3+concon.physx5.6.1.a3" + (".l2dev1" if a.config in ("wheel_ctrl", "flag", "flag_32") else "")
    actual_version = importlib.metadata.version("sapien")
    if actual_version != expected_version:
        raise RuntimeError(f"wheel mismatch: {actual_version} != {expected_version}")
    a.output.mkdir(parents=True, exist_ok=False)
    aq = load_probe(a.aq_probe)
    import sapien
    from dexhand_workstation import collection
    # PhysX CPU workers=0 executes on the caller thread. BLAS/OMP are fixed
    # separately by the launcher; affinity is captured below.
    config_kw = dict(cpu_workers=0, enable_tgs=True)
    if actual_version.endswith(".l2dev1"):
        config_kw["enable_external_forces_every_iteration"] = flag
    sapien.physx.set_scene_config(**config_kw)
    lib = ctypes.CDLL(str(a.library.resolve()))
    lib.rc_scene_flags.argtypes = [ctypes.c_size_t, ctypes.c_int]
    lib.rc_scene_flags.restype = ctypes.c_uint
    from xbox_gamepad_physics.robotwin import physical
    import xbox_gamepad_physics
    before_allowlist = physical.NATIVE_D6_COMPATIBLE_VERSIONS
    after_allowlist = (*before_allowlist, "3.0.3+concon.physx5.6.1.a3.l2dev1")
    allowlist = dict(module=physical.__name__, symbol="NATIVE_D6_COMPATIBLE_VERSIONS",
                     before=list(before_allowlist), after=list(after_allowlist))
    behavior_arrays, runtime = [], []
    clock = {"steps": 0}
    clock_patch = None
    if a.behavior or a.sim_clock:
        # Change only scheduling reads. Receipt stamps must remain on the real
        # clock used by LatestInput.select's unchanged stale-message guard.
        original_source = inspect.getsource(aq.bench)
        substitutions = {
            "origin=time.monotonic_ns()": "origin=_station_schedule_time_ns()",
            "tick=(time.monotonic_ns()-origin)": "tick=(_station_schedule_time_ns()-origin)",
        }
        modified_source = original_source
        for before, after in substitutions.items():
            if modified_source.count(before) != 1:
                raise RuntimeError("AQ scheduling-clock call site missing or ambiguous")
            modified_source = modified_source.replace(before,after)
        aq._station_schedule_time_ns = lambda: clock["steps"] * 1_000_000
        exec(compile(modified_source, str(a.aq_probe), "exec"),aq.__dict__)
        clock_patch = dict(module=aq.__name__, symbol="_station_schedule_time_ns",
            substitutions=substitutions, receipt_timestamp_clock="unchanged real time.monotonic_ns",
            original_bench_sha256=hashlib.sha256(original_source.encode()).hexdigest(),
            executed_bench_sha256=hashlib.sha256(modified_source.encode()).hexdigest())
        (a.output/"clock_patch.json").write_text(json.dumps(clock_patch,indent=2)+"\n")
    native_arrays, total_arrays = [], []
    native_cpu_arrays, total_cpu_arrays = [], []
    pad_states = []
    original_factory = collection.create_backend

    class PerStepScene(aq.TimedScene):
        def __init__(self, scene):
            super().__init__(scene)
            self.samples = []
            native_arrays.append(self.samples)
            self.cpu_samples = []
            native_cpu_arrays.append(self.cpu_samples)

        def step(self):
            start = time.perf_counter_ns()
            cpu_start = time.thread_time_ns()
            self.scene.step()
            cpu_elapsed = time.thread_time_ns() - cpu_start
            elapsed = time.perf_counter_ns() - start
            self.cpu_samples.append(cpu_elapsed)
            self.ns += elapsed
            self.samples.append(elapsed)

    def factory(*args, **kwargs):
        backend = original_factory(*args, **kwargs)
        samples = []
        total_arrays.append(samples)
        cpu_samples = []
        total_cpu_arrays.append(cpu_samples)
        original_step = backend.step
        root = backend.gamepad.articulation.root
        clock["steps"] = 0
        records = []
        behavior_arrays.append(records)
        owners = {link._physx_pointer: side for side, robot in backend.robots.items() for link in robot.get_links()}
        owners.update({link._physx_pointer: "gamepad" for link in backend.gamepad.articulation.get_links()})
        active_joints = {side: robot.get_active_joints() for side, robot in backend.robots.items()}
        checked = False
        awake_record = dict(calls=0, sleeping_after_wake=0, sleeping_after_step=0)

        def step(*args, **kwargs):
            nonlocal checked
            if not checked:
                art = backend.gamepad.articulation
                native_flags = int(lib.rc_scene_flags(art.get_links()[1]._physx_pointer, -1))
                getter = getattr(backend.scene.physx_system, "get_enable_external_forces_every_iteration", None)
                rb = dict(sapien=actual_version, flag=bool(native_flags & (1 << 16)), native_scene_flags=native_flags,
                    binding_flag=bool(getter()) if getter else None,
                    pad_iterations=[art.get_solver_position_iterations(), art.get_solver_velocity_iterations()],
                    robot_iterations={side:[robot.get_solver_position_iterations(),robot.get_solver_velocity_iterations()] for side,robot in backend.robots.items()},
                    solver_policy=asdict(backend.gamepad.solver_policy), timestep_s=float(backend.scene.timestep),
                    tgs=bool(backend.scene.physx_system.config.enable_tgs),
                    xbox_gamepad_physics_file=xbox_gamepad_physics.__file__,
                    joint_names={side:[j.name for j in joints] for side,joints in active_joints.items()},
                    arm_joint_names={side:list(getattr(backend.spec,side+"_arm").joint_names) for side in backend.robots})
                runtime.append(rb)
                (a.output/"readback.json").write_text(json.dumps(dict(runtime=runtime,allowlist=allowlist), indent=2)+"\n")
                if rb["flag"] != flag or (getter and rb["binding_flag"] != flag) or rb["pad_iterations"] != (a.iterations or [10,1]) or not np.isclose(rb["timestep_s"], .001, rtol=1e-7, atol=0) or not rb["tgs"] or any(v != [10,1] for v in rb["robot_iterations"].values()) or rb["solver_policy"]["source"] != "timestep_policy" or list(rb["solver_policy"]["iterations"]) != [10,1]:
                    raise RuntimeError("critical readback mismatch; see readback.json")
                checked = True
            start = time.perf_counter_ns()
            cpu_start = time.thread_time_ns()
            if a.always_awake:
                root.wake_up()
                awake_record["sleeping_after_wake"] += int(root.sleeping)
            result = original_step(*args, **kwargs)
            if a.always_awake:
                awake_record["calls"] += 1
                awake_record["sleeping_after_step"] += int(root.sleeping)
            cpu_elapsed = time.thread_time_ns() - cpu_start
            elapsed = time.perf_counter_ns() - start
            cpu_samples.append(cpu_elapsed)
            samples.append(elapsed)
            # Diagnostics deliberately follow the end of the original full-step timer.
            contacts = backend.scene.get_contacts()
            contact_rows = []
            impulse = 0.0
            for c in contacts:
                pair = sorted(owners.get(body._physx_pointer, "fixture") for body in c.bodies)
                points = [np.asarray(point.impulse).tolist() for point in c.points]
                contact_rows.append(dict(owners=pair,bodies=[body.entity.name for body in c.bodies],impulses=points))
                if "gamepad" in pair and any(side in pair for side in backend.robots):
                    impulse += sum(float(np.linalg.norm(v)) for v in points)
            records.append(dict(qpos={side:r.get_qpos().tolist() for side,r in backend.robots.items()},
                targets={side:[float(np.asarray(j.get_drive_target()).reshape(-1)[0]) for j in joints] for side,joints in active_joints.items()},
                pad_qpos=backend.gamepad.articulation.get_qpos().tolist(),contacts=contact_rows,
                pair_count=len(contacts),robot_pad_impulse_Ns=impulse))
            clock["steps"] += 1
            return result

        backend.step = step
        original_close = backend.close

        def close():
            art = backend.gamepad.articulation
            owners = {link._physx_pointer: side
                      for side, robot in backend.robots.items()
                      for link in robot.get_links()}
            owners.update({link._physx_pointer: "gamepad" for link in art.get_links()})
            pad_states.append(dict(sleeping=bool(art.get_links()[0].sleeping),
                actual_timestep_s=float(backend.scene.timestep),
                art_iterations=[art.get_solver_position_iterations(), art.get_solver_velocity_iterations()],
                solver_policy=asdict(backend.gamepad.solver_policy),
                always_awake=awake_record if a.always_awake else None,
                sleep_threshold=art.get_sleep_threshold(), qf=art.get_qf().tolist(),
                qpos=art.get_qpos().tolist(), qvel=art.get_qvel().tolist(),
                robot_dof={side:len(robot.get_qpos()) for side,robot in backend.robots.items()},
                contact_bodies=[[body.entity.name for body in contact.bodies]
                                for contact in backend.scene.get_contacts()],
                contact_owners=[[owners.get(body._physx_pointer, "fixture")
                                 for body in contact.bodies]
                                for contact in backend.scene.get_contacts()]))
            return original_close()

        backend.close = close
        return backend

    from experiments.robotwin.station_rtf.overrides import policy
    resources = Path(os.environ["XBOX_GAMEPAD_PHYSICS_RESOURCES"]).resolve()
    with patch("xbox_gamepad_physics.resources.resource_root", return_value=resources), \
         patch.object(physical, "NATIVE_D6_COMPATIBLE_VERSIONS", after_allowlist), \
         patch.object(collection, "create_backend", side_effect=factory), \
         patch.object(aq, "TimedScene", PerStepScene), aq.policy(a.variant), \
         policy(sleep_threshold=a.sleep_threshold, batch_size=a.batch_size,
                batch_library=a.batch_library) as batch_records:
        result = aq.bench(a.output, a.variant, a.steps, a.repetitions, True,
                          "full", a.condition == "active", False,
                          a.iterations, None, a.condition == "contact")
    distribution = {}
    arrays = {}
    for name, repetitions in [("native", native_arrays), ("total", total_arrays),
                              ("native_cpu", native_cpu_arrays), ("total_cpu", total_cpu_arrays)]:
        trials = []
        for i, samples in enumerate(repetitions):
            values = np.asarray(samples[-a.steps:], dtype=np.int64)
            arrays[f"{name}_{i}_ns"] = values
            trials.append(dict(median_us=float(np.median(values)/1000),
                               p95_us=float(np.percentile(values, 95)/1000),
                               max_us=float(np.max(values)/1000),
                               over_800us_steps=int(np.count_nonzero(values > 800_000)),
                               measured_steps=len(values),
                               mean_us=float(np.mean(values)/1000)))
        distribution[name] = dict(trials=trials,
            median_us=float(np.median([r["median_us"] for r in trials])),
            p95_us=float(np.median([r["p95_us"] for r in trials])),
            max_us=max(r["max_us"] for r in trials),
            over_800us_steps=sum(r["over_800us_steps"] for r in trials),
            measured_steps=sum(r["measured_steps"] for r in trials),
            median_range_us=[min(r["median_us"] for r in trials), max(r["median_us"] for r in trials)],
            p95_range_us=[min(r["p95_us"] for r in trials), max(r["p95_us"] for r in trials)])
    np.savez_compressed(a.output/"step_times.npz", **arrays)
    for i, records in enumerate(behavior_arrays):
        records = records[-a.steps:]
        state = {f"{side}_{key}":np.asarray([r[key][side] for r in records]) for side in ("left","right") for key in ("qpos","targets")}
        state.update(pad_qpos=np.asarray([r["pad_qpos"] for r in records]),
                     pair_count=np.asarray([r["pair_count"] for r in records]),
                     robot_pad_impulse_Ns=np.asarray([r["robot_pad_impulse_Ns"] for r in records]))
        np.savez_compressed(a.output/f"states_{i}.npz", **state)
        (a.output/f"contacts_{i}.json").write_text(json.dumps([r["contacts"] for r in records])+"\n")
    source_root = Path(xbox_gamepad_physics.__file__).resolve().parents[1]
    source_hashes = {str(f.relative_to(source_root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(source_root.rglob("*")) if f.is_file() and "__pycache__" not in f.parts}
    receipt = dict(config=a.config, behavior=a.behavior, sim_clock=bool(a.behavior or a.sim_clock), runtime=runtime, allowlist=allowlist,
        cpu_clock="time.thread_time_ns / CLOCK_THREAD_CPUTIME_ID",
        clock_patch=clock_patch,
        source_hashes=source_hashes, source_hash=hashlib.sha256(json.dumps(source_hashes,sort_keys=True).encode()).hexdigest(),
        station_commit=a.station_commit, native_library_sha256=hashlib.sha256(a.library.read_bytes()).hexdigest(),
        result=result, distribution=distribution, pad_states=pad_states,
        batch_records=batch_records,
        versions={n: importlib.metadata.version(n) for n in ["sapien", "xbox-gamepad-physics"]},
        provenance=dict(aq_probe_sha256=hashlib.sha256(a.aq_probe.read_bytes()).hexdigest(),
            script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            python=platform.python_version(), cpu_affinity=sorted(os.sched_getaffinity(0)),
            cpu_workers=0, omp_threads=os.environ.get("OMP_NUM_THREADS"),
            openblas_threads=os.environ.get("OPENBLAS_NUM_THREADS"), cuda=os.environ.get("CUDA_VISIBLE_DEVICES"),
            manifest_sha256=hashlib.sha256((Path(os.environ["XBOX_GAMEPAD_PHYSICS_RESOURCES"])/"robotwin/full_controls/manifest.json").read_bytes()).hexdigest(),
            step_times_sha256=hashlib.sha256((a.output/"step_times.npz").read_bytes()).hexdigest()))
    (a.output/"summary.json").write_text(json.dumps(receipt, indent=2)+"\n")
    print(json.dumps(receipt), flush=True)


if __name__ == "__main__":
    main()
