"""Run the frozen RoboTwin cases with a5/a6 Direct GPU physics buffers."""

from __future__ import annotations

import argparse
from hashlib import sha256
from importlib.metadata import version
from itertools import combinations
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import sapien
import torch

from tests.acceptance import load_suite
from tests.acceptance.probe_drive import for_case, frame_quaternion_wxyz
from tests.acceptance.records import save_result
from tests.acceptance.robotwin import stick_click, stick_click_t3_point_v2, stick_cone_production
from tests.acceptance.robotwin.executor import RobotwinPressExecutor
from tests.acceptance.robotwin.probe import cooked_vertices
from tests.acceptance.robotwin.test_gpu_handle import make_system, subscene
from tests.acceptance.robotwin.timestep_protocol import resample_suite
from tests.acceptance.runner import PressTrajectory, ball_force
from tests.acceptance.scoring import score_case, score_divergence, scored_signals, target_value
from xbox_gamepad_physics.backends.common.signals_torch import NamedJointBatch
from xbox_gamepad_physics.robotwin import bind_gpu_batch, load_into_scene


ROOT = Path(__file__).resolve().parents[1]
PRESS_PROTOCOLS = {
    "T4v1": ROOT / "data/ruling20_sdf303_v1.json",
    "T4v2": ROOT / "data/ruling20_sdf303_v2.json",
}


def rotation(poses):
    return Rotation.from_quat(poses[:, 3:7], scalar_first=True).as_matrix()


def axis_angle(left, right):
    cosine = np.einsum("ni,ni->n", left, right).clip(-1, 1)
    return np.degrees(np.arccos(cosine)), cosine


class World:
    """One shared system, one independent copy of the frozen fixture per env."""

    def __init__(self, case, dt, offsets, suite=None):
        self.system = make_system(dt, gravity=tuple(suite.fixture["gravity_m_s2"]) if suite else (0, 0, -9.81))
        self.dt = dt
        self.offsets = offsets
        self.scenes = [subscene(self.system, offset) for offset in offsets]
        self.fixtures = []
        for scene in self.scenes:
            fixture = RobotwinPressExecutor()
            fixture.scene = scene
            pose = [*case.root_pose.position_m, *case.root_pose.orientation_wxyz]
            fixture.gamepad = load_into_scene(scene, pose, True, attach_visual=False)
            fixture.art = fixture.gamepad.articulation
            fixture.links = {link.name: link for link in fixture.art.get_links()}
            if suite is not None:
                if suite.probe_actuation is None:
                    fixture.add_ball(np.asarray(case.plan["start_m"]) - np.asarray(case.plan["direction"]) * .015, suite)
                else:
                    add_driven_probe(fixture, suite, case)
            self.fixtures.append(fixture)

    def initialize(self):
        self.system.gpu_init()
        self.batch = bind_gpu_batch([fixture.gamepad for fixture in self.fixtures])
        self.gpu = self.batch._gpu
        self.pad_rows = [self.gpu.rows[f.art] for f in self.fixtures]
        self.links = {name: [fixture.links[name].index for fixture in self.fixtures]
                      for name in self.fixtures[0].links}
        self.system.gpu_fetch_articulation_link_data()
        native = self.system.config
        self.config = {
            "dt_s": self.system.timestep, "enable_tgs": bool(native.enable_tgs),
            "enable_external_forces_every_iteration": self.system.get_enable_external_forces_every_iteration(),
            "pad_iterations": [[f.art.get_solver_position_iterations(), f.art.get_solver_velocity_iterations()]
                               for f in self.fixtures],
        }
        assert self.config["enable_tgs"] and self.config["enable_external_forces_every_iteration"]
        assert self.config["pad_iterations"] == [[10, 1] if self.dt == .001 else [64, 16]] * len(self.fixtures)

    def link_poses(self, name):
        self.system.gpu_fetch_articulation_link_data()
        return self.gpu.view("articulation_link_data")[self.pad_rows, self.links[name], :7].cpu().numpy()

    def link_wrenches(self, name, force, point, rotation_matrices, position):
        centers = position + np.einsum("nij,j->ni", rotation_matrices, self.com_local)
        torque = np.cross(point - centers, force)
        indices = self.force_indices
        force_buffer = self.gpu.view("rigid_body_force")
        torque_buffer = self.gpu.view("rigid_body_torque")
        force_buffer[indices] = force_buffer.new_tensor(force)
        torque_buffer[indices] = torque_buffer.new_tensor(torque)
        self.system.gpu_apply_articulation_link_force()
        self.system.gpu_apply_articulation_link_torque()

    def register_link_wrenches(self, name):
        links = [fixture.links[name] for fixture in self.fixtures]
        self.com_local = links[0].cmass_local_pose.p
        self.force_indices = [link.gpu_pose_index for link in links]
        self.gpu.view("rigid_body_force").zero_()
        self.gpu.view("rigid_body_torque").zero_()


def add_driven_probe(fixture, suite, case):
    """Match the frozen CPU fixture with construction-time native targets."""
    spec = suite.probe_actuation
    fixture.drive = drive = for_case(suite, case)
    builder = fixture.scene.create_articulation_builder()
    parent = builder.create_link_builder()
    parent.set_name("probe_anchor")
    carrier = spec["carrier_links"]
    parent.set_mass_and_inertia(carrier["mass_kg"], sapien.Pose(), [carrier["principal_inertia_kg_m2"]] * 3)
    directions = (sapien.Pose(), sapien.Pose(q=[2**-.5, 0, 0, 2**-.5]), sapien.Pose(q=[2**-.5, 0, -2**-.5, 0]))
    material = fixture.scene.create_physical_material(*(suite.fixture["sphere_material"][name]
                                                        for name in ("static_friction", "dynamic_friction", "restitution")))
    mass, radius = suite.settings["mass_kg"], suite.settings["radius_m"]
    for i, name in enumerate(("probe_slide_1", "probe_slide_2", "probe_slide_3",
                              "probe_turn_1", "probe_turn_2", "test_ball")):
        link = builder.create_link_builder(parent)
        link.set_name(name)
        link.set_joint_name(name + "_joint")
        frame = directions[i % 3]
        link.set_joint_properties("prismatic" if i < 3 else "continuous",
                                  [[-np.inf, np.inf]], frame, frame, friction=0., damping=0.)
        if name == "test_ball":
            link.add_sphere_collision(radius=radius, material=material)
            link.set_mass_and_inertia(mass, sapien.Pose(), [2 * mass * radius**2 / 5] * 3)
        else:
            link.set_mass_and_inertia(carrier["mass_kg"], sapien.Pose(), [carrier["principal_inertia_kg_m2"]] * 3)
        parent = link
    builder.set_initial_pose(sapien.Pose(drive.anchor, frame_quaternion_wxyz(drive.frame)))
    entities = builder.build_entities(fix_root_link=True)
    links = [entity.find_component_by_type(sapien.physx.PhysxArticulationLinkComponent) for entity in entities]
    settings = spec["drive"]
    for link in links[1:4]:
        link.joint.set_drive_properties(settings["stiffness_n_per_m"], settings["damping_n_s_per_m"],
                                        force_limit=settings["force_limit_n"], mode="force")
        link.joint.set_drive_target(0.)
        link.joint.set_drive_velocity_target(settings["velocity_target_m_per_s"])
    for entity, link in zip(entities, links):
        link.set_disable_gravity(True)
        link.set_linear_damping(0.)
        link.set_angular_damping(.05)
        fixture.scene.add_entity(entity)
    fixture.probe_art = art = links[0].articulation
    art.set_solver_position_iterations(10)
    art.set_solver_velocity_iterations(1)
    fixture.ball = links[-1]
    mapping = suite.fixture["sapien_mapping"]
    for shape in fixture.ball.get_collision_shapes():
        shape.set_collision_groups(mapping["collision_groups"])
        shape.set_contact_offset(mapping["contact_offset_m"])
        shape.set_rest_offset(mapping["rest_offset_m"])


def stick_case(group, side, value, dt, offsets, data_path):
    case = load_suite().case("L3" if side == "left" else "R3")
    world = World(case, dt, offsets)
    count = len(offsets)
    cap = side + "_stick"
    link = world.fixtures[0].links[cap]
    base = world.fixtures[0].links["controller_body"].pose.to_transformation_matrix()
    frame = link.pose.to_transformation_matrix()
    vertices = np.concatenate(cooked_vertices(link))
    center_local = frame[:3, :3].T @ ((vertices.min(0) + vertices.max(0)) / 2 - frame[:3, 3])
    direction = np.array([1., 0, 0]) if side == "left" else np.array([-1., 0, 0])
    cone = json.loads(stick_cone_production.P.read_text())
    point_protocol = json.loads(stick_click_t3_point_v2.P.read_text())
    point_protocol["dt_s"] = dt
    if group == "T3v2":
        point_local = stick_click_t3_point_v2.cap_point(link, frame[:3, :3].T @ base[:3, :3] @ direction)["point_local_m"]
    elif group == "cone":
        point_local = [0, 0, .017914746775954664]
    else:
        point_local = center_local
    world.initialize()
    world.register_link_wrenches(cap)
    batch = world.batch
    if group in ("T1", "T2"):
        params = stick_click.P["T1"]
        for fixture in world.fixtures:
            for axis in ("x", "y"):
                fixture.gamepad._binding(cap + "_" + axis).joint.set_drive_properties(
                    params["tilt_fixture_stiffness_nm_per_rad"], params["tilt_fixture_damping_nms_per_rad"],
                    force_limit=params["tilt_fixture_effort_nm"], mode="force")
        target = math.radians(value) if group == "T1" else 0.
        batch.set_joint_targets(NamedJointBatch((cap + "_x", cap + "_y"), batch.tensor([[target, 0.]] * count)))
    if group != "T3v2":
        for _ in range(round(stick_click.P["settle_s"] / dt)):
            world.system.step()

    cap_positions = world.link_poses(cap)
    root_rot = rotation(batch.root_poses().cpu().numpy())
    inward = -root_rot[:, :, 2]
    number = {"T1": 2 * round(3 / dt) + 1, "T2": round(1 / dt),
              "cone": round((cone["load_s"] + cone["release_s"]) / dt)}
    factors = []
    if group == "T3v2":
        for stage in ("settle", "ramp_up", "hold", "ramp_down", "observe"):
            steps = round(point_protocol["timing_s"][stage] / dt)
            factors.extend((stage, i, (i+1)/steps if stage == "ramp_up" else 1-(i+1)/steps
                            if stage == "ramp_down" else 1 if stage == "hold" else 0) for i in range(steps))
        number[group] = len(factors)
    q_column = batch.joint_names.index(cap + "_click")
    tilt_columns = [batch.joint_names.index(cap + "_" + axis) for axis in ("x", "y")]
    controller = world.fixtures[0].gamepad._signal_controller
    mapping = next(m for m in controller.scalar_mappings if m.source == cap + "_click")
    trace = []
    failure = [None] * count
    for i in range(number[group]):
        if not np.isfinite(cap_positions).all():
            break
        matrix = rotation(cap_positions)
        axes = -matrix[:, :, 2]
        point = cap_positions[:, :3] + np.einsum("nij,j->ni", matrix, point_local)
        if group == "T1":
            steps = round(3 / dt)
            load = 12 * (i / steps if i <= steps else (2 * steps - i) / steps)
            force = axes * load
        elif group == "T2":
            load = value * 7.4
            force = axes * load
        elif group == "cone":
            vectors = {"diagonal45": [2**-.5, 2**-.5, 0], "positive_x": [1, 0, 0], "positive_y": [0, 1, 0]}
            force = np.broadcast_to(np.asarray(vectors[value]) * (cone["force_n"] if i < round(cone["load_s"] / dt) else 0), (count, 3))
            load = float(np.linalg.norm(force[0]))
        else:
            _, _, factor = factors[i]
            force = factor * (np.einsum("nij,j->ni", root_rot, direction) + value * inward)
            load = factor * value
        world.link_wrenches(cap, force, point, matrix, cap_positions[:, :3])
        world.system.step()
        cap_positions = world.link_poses(cap)
        q = batch.joint_positions(copy=False).cpu().numpy()
        qd = batch.joint_velocities(copy=False).cpu().numpy()
        ok = np.isfinite(cap_positions).all(axis=1)
        new_axis = np.full((count, 3), np.nan)
        if ok.any():
            new_axis[ok] = -rotation(cap_positions[ok])[:, :, 2]
        angles, cosine = axis_angle(new_axis, inward)
        travel = np.clip((q[:, q_column].astype(float) - mapping.lower) / (mapping.upper - mapping.lower), 0, 1)
        travel[travel <= mapping.neutral_epsilon] = 0
        signals = (travel >= controller.contact_thresholds[cap]).astype(float)
        trace.append((q, qd, cap_positions, angles, cosine, travel, signals, load, force, point))
        # PhysX-wide failure propagation is kept in the raw trace for each affected environment.
        if not ok.all():
            for env in np.flatnonzero(~ok):
                failure[env] = {"step": i, "cap_pose": cap_positions[env].tolist()}
            break

    np.savez_compressed(data_path, **{name: np.asarray(v) for name, v in zip(
        ("q", "qd", "cap_pose", "angle_deg", "cosine", "travel", "signal", "load", "force", "point"), zip(*trace))})
    results = []
    key = f"{side}_{value}"
    for env in range(count):
        rows = []
        for i, (q, qd, pose, angles, cosine, travel, signals, load, force, point) in enumerate(trace):
            row = {"step": i, "time_s": (i + 1) * dt, "angle_deg": float(angles[env]),
                   "shaft_angle_deg": float(angles[env]), "cosine": float(cosine[env]),
                   "q_m": float(q[env, q_column]), "raw_fraction": float(q[env, q_column]) / stick_click.P["travel_m"],
                   "signal": float(signals[env]), "travel": float(travel[env]), "applied_force_n": load,
                   "loading": i <= round(3 / dt), "tilt_qvel_rad_s": qd[env, tilt_columns].tolist(),
                   "force_vector_n": force[env].tolist(), "application_point_m": point[env].tolist()}
            if group == "T3v2":
                row.update(phase=factors[i][0], phase_step=factors[i][1])
            rows.append(row)
        result = None
        if trace:
            raw = np.stack([np.concatenate((t[0][env], t[1][env], t[2][env])) for t in trace])
            bad = np.flatnonzero(~np.isfinite(raw).all(axis=1))
            if len(bad):
                step = int(bad[0])
                q, qd, pose = trace[step][:3]
                result = score_divergence(case, [{"step": step, "q": q[env].tolist(), "qd": qd[env].tolist(),
                                                  "cap_pose": pose[env].tolist()}])
        if result is None:
            result = score_divergence(case, rows if failure[env] is None else [failure[env]])
        if result is None and len(trace) < number[group]:
            result = {"status": "execution_error", "physics_passed": None,
                      "missing_reason": "another environment stopped the shared native run"}
        if result is None:
            if group == "T1":
                result = stick_click.score_t1(side, value, rows)
            elif group == "T2":
                result = stick_click.score_t2(side, value, rows, dt)
            elif group == "cone":
                result = stick_cone_production.score_trace(value, rows, cone)
            else:
                result = stick_click_t3_point_v2.score_trace(side, value, rows, point_protocol, "new")
        results.append({"env": env, **with_status(result), "case": key})
    return results, world.config


def with_status(result):
    verdict = result.get("physics_passed", result.get("passed"))
    return {**result, "physics_passed": verdict,
            "status": result.get("status", "passed" if verdict else "failed")}


_PHASES = ("approach", "press", "hold", "withdraw", "observe", "done")


class PressBatch:
    """Frozen probe actuation and observations across one GPU system."""

    def __init__(self, world, suite):
        self.world = world
        self.system = world.system
        self.gpu = world.gpu
        self.implicit = suite.probe_actuation is not None
        fixtures = world.fixtures
        self.balls = [f.ball for f in fixtures]
        self.probe_rows = ([self.gpu.rows[f.probe_art] for f in fixtures] if self.implicit
                           else [ball.gpu_index for ball in self.balls])
        self.probe_columns = [ball.index for ball in self.balls] if self.implicit else None
        self.drive = fixtures[0].drive if self.implicit else None
        self.controller = fixtures[0].gamepad._signal_controller
        self.pad_counts = []
        self.proofs = []
        pairs = []
        for f in fixtures:
            links = [link for link in f.links.values() if link.get_collision_shapes()]
            groups = [shape.get_collision_groups() for link in links for shape in link.get_collision_shapes()]
            # Only the frozen simulation shapes are built by the fixture. SDF/convex shapes
            # have eSIMULATION_SHAPE and no trigger flag; verify the a6 GPU filter's bit/id rule.
            self.proofs.append(bool(groups) and all(g[2] & 0x80000000 and g[3] & 0xffff == 0x5842
                                                   for g in groups))
            pairs.extend((link, f.ball) for link in links)
            pad_pairs = list(combinations(links, 2))
            pairs.extend(pad_pairs)
            self.pad_counts.append((len(links), len(pad_pairs)))
        assert all(count == self.pad_counts[0] for count in self.pad_counts)
        self.query = self.system.gpu_create_contact_pair_impulse_query(pairs)
        self.probe_count, self.internal_count = self.pad_counts[0]
        world.config["probe_inertia_kg_m2"] = [f.ball.inertia.tolist() for f in fixtures]
        if self.implicit:
            world.config["probe_iterations"] = [
                [f.probe_art.get_solver_position_iterations(), f.probe_art.get_solver_velocity_iterations()]
                for f in fixtures]
            assert world.config["probe_iterations"] == [[10, 1]] * len(fixtures)
        else:
            self.gpu.view("rigid_dynamic_force").zero_()

    def probe_data(self):
        if self.implicit:
            self.system.gpu_fetch_articulation_link_data()
            view = self.gpu.view("articulation_link_data")[self.probe_rows, self.probe_columns]
        else:
            self.system.gpu_fetch_rigid_dynamic_data()
            view = self.gpu.view("rigid_dynamic_data")[self.probe_rows]
        return view.cpu().numpy()

    def apply(self, targets, live, suite):
        if self.implicit:
            self.system.gpu_fetch_articulation_target_qpos()
            buffer = self.gpu.view("articulation_target_qpos")
            buffer[self.probe_rows, :3] = buffer.new_tensor([self.drive.axis_targets(target) for target in targets])
            self.system.gpu_apply_articulation_target_position()
            return None
        forces = [ball_force(suite.settings, target, row[:3], row[7:10], suite.fixture["gravity_m_s2"])
                  for target, row in zip(targets, live.tolist())]
        buffer = self.gpu.view("rigid_dynamic_force")
        buffer[self.probe_rows] = buffer.new_tensor(forces)
        self.system.gpu_apply_rigid_dynamic_force()
        return forces

    def contacts(self):
        self.system.gpu_query_contact_pair_impulses(self.query)
        impulses = self.query.cuda_impulses.torch().reshape(len(self.balls), -1, 3)
        probe = impulses[:, :self.probe_count]
        internal = impulses[:, self.probe_count:]
        # Preserve actual impulse witnesses, using max component magnitude for
        # internal pairs. The shape-filter proof establishes the exact zero.
        internal_peak = internal.abs().amax(dim=(1, 2))
        return probe.cpu().numpy(), internal_peak.cpu().numpy()


def press_case(suite, case, dt, offsets, data_path):
    world = World(case, dt, offsets, suite)
    world.initialize()
    probe = PressBatch(world, suite)
    batch = world.batch
    count = len(offsets)
    trajectories = [PressTrajectory(suite, case) for _ in offsets]
    finished = np.zeros(count, dtype=bool)
    live = probe.probe_data()
    trace = []
    for step in range(round(40 / dt)):
        targets = [traj.before_step(step) for traj in trajectories]
        if not np.isfinite(live).all():
            break
        forces = probe.apply(targets, live, suite)
        world.system.step()
        live = probe.probe_data()
        q = batch.joint_positions(copy=False).cpu().numpy()
        contacts, internal_peak = probe.contacts()
        valid = np.isfinite(q).all(axis=1) & np.isfinite(live).all(axis=1)
        if probe.implicit:
            forces = [probe.drive.law_force(target, row[:3], row[7:10])
                      for target, row in zip(targets, live.tolist())]
        phases, ages = [], []
        for i, traj in enumerate(trajectories):
            if traj.phase == "press" and valid[i]:
                positions = dict(zip(batch.joint_names, q[i].tolist()))
                travel = probe.controller.encode_travel(positions)
                events = probe.controller.encode_physical_events(positions)
                value = target_value(case.plan, scored_signals({"travel": travel}), events)
                traj.after_step(step, value, live[i, :3].tolist(), forces[i])
            phases.append(_PHASES.index(traj.phase))
            ages.append((step - traj.phase_start) * dt)
            finished[i] = traj.phase == "done"
        trace.append((q, live, contacts, internal_peak, np.asarray(targets), np.asarray(forces), phases, ages))
        if finished.all() or not valid.all():
            break
    keys = ("q", "probe", "pair_impulse_ns", "internal_peak_ns", "target", "force", "phase", "age")
    arrays = {key: np.asarray(item) for key, item in zip(keys, zip(*trace))}
    np.savez_compressed(data_path, **arrays)
    results = []
    for env in range(count):
        result = press_score(suite, case, env, arrays, batch.joint_names, probe, trajectories[env], finished[env])
        results.append({"env": env, **with_status(result), "case": case.case_id})
    return results, world.config


def press_score(suite, case, env, arrays, names, probe, trajectory, finished):
    data = {key: array[:, env] for key, array in arrays.items()}
    for name in ("q", "probe", "pair_impulse_ns", "internal_peak_ns", "target", "force", "age"):
        array = data[name]
        if not np.isfinite(array).all():
            first = min(int(i[0]) for i in np.argwhere(~np.isfinite(array)))
            row = {"step": first, **{k: v[first].tolist() for k, v in data.items()}}
            divergence = score_divergence(case, [row])
            earlier = [int(np.argwhere(~np.isfinite(v))[0][0]) for v in data.values() if not np.isfinite(v).all()]
            if min(earlier) < first:
                first = min(earlier)
                divergence = score_divergence(case, [{"step": first, **{k: v[first].tolist() for k, v in data.items()}}])
            return divergence
    if not finished:
        return {"status": "execution_error", "physics_passed": None,
                "missing_reason": "explicit step budget or a stalled batched simulation"}
    end = int(np.flatnonzero(data["phase"] == _PHASES.index("done"))[0]) + 1
    proof = probe.proofs[env]
    internal_impulse_max = float(np.max(data["internal_peak_ns"][:end]))
    internal_detected = internal_impulse_max > 0
    positions = data["q"][:end].astype(float)
    selected = np.flatnonzero((data["phase"][:end] == _PHASES.index("hold")) |
                              (data["phase"][:end] == _PHASES.index("observe")))
    limit_excess = {}
    for name, (lo, hi) in case.joint_limits.items():
        q = positions[:, names.index(name)]
        excess = max(float(lo - q.min()), float(q.max() - hi), 0.)
        if excess > 0:
            limit_excess[name] = excess
    rows = []
    for step in selected:
        pose = dict(zip(names, positions[step]))
        rows.append({"step": int(step), "travel": probe.controller.encode_travel(pose),
                     "probe": {"phase": _PHASES[data["phase"][step]], "phase_age_s": float(data["age"][step]),
                               "events": probe.controller.encode_physical_events(pose),
                               "termination": trajectory.termination},
                     "gamepad_internal_pairs": int(internal_detected), "joint_limit_excess": limit_excess})
    result = score_case(suite, case, rows)
    result.update(probe_pair_impulse_observed=bool((data["pair_impulse_ns"][:end] != 0).any()),
                  internal_peak_impulse_ns=internal_impulse_max,
                  internal_count_basis="a6 collision filter and pair impulse witness" if proof else "unavailable")
    if internal_detected or not proof:
        result["internal_pairs"] = None
    if not proof and result["physics_passed"]:
        result.update(physics_passed=None, status="unsupported",
                      missing_reason="exact internal contact count unavailable without verified filter proof")
    return result


def matrix(group, dt, offsets, output, selected=None):
    if group in PRESS_PROTOCOLS:
        suite = resample_suite(dt, load_suite(PRESS_PROTOCOLS[group]))
        cases = [(case.case_id, case) for case in suite.cases]
    else:
        sides = ("left", "right")
        directions = ("diagonal45", "positive_x", "positive_y")
        values = {
            "T1": stick_click.P["T1"]["angles_deg"],
            "T2": stick_click.P["T2"]["force_multipliers"],
            "cone": directions,
            "T3v2": json.loads(stick_click_t3_point_v2.P.read_text())["force"]["vertical_levels_n"],
        }[group]
        cases = [(f"{side}_{value}", (side, value)) for side in sides for value in values]
    selected = set(selected or [case_id for case_id, _ in cases])
    if selected - {case_id for case_id, _ in cases}:
        raise ValueError(f"unknown cases for {group}: {selected}")
    directory = output / group
    directory.mkdir(parents=True, exist_ok=True)
    result_path = directory / "results.json"
    results = json.loads(result_path.read_text())["cases"] if result_path.exists() else {}
    for case_id, case in cases:
        if case_id not in selected or case_id in results:
            continue
        file = directory / (case_id + ".npz")
        if group in PRESS_PROTOCOLS:
            records, readback = press_case(suite, case, dt, offsets, file)
        else:
            records, readback = stick_case(group, *case, dt, offsets, file)
        results[case_id] = {"envs": records, "readback": readback}
        protocols = (PRESS_PROTOCOLS[group],) if group in PRESS_PROTOCOLS else (
            stick_click.PROTOCOL_PATH, stick_click_t3_point_v2.P, stick_cone_production.P)
        save_result(result_path, {"suite": group, "dt": dt, "offsets_m": offsets, "sapien": version("sapien"),
                                  "protocol_sha256": {p.name: sha256(p.read_bytes()).hexdigest() for p in protocols},
                                  "cases": results})
        print(json.dumps({"group": group, "case": case_id, "statuses": [r["status"] for r in records]}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    groups = ("T1", "T2", "cone", "T3v2", "T4v1", "T4v2")
    parser.add_argument("--suite", action="append", choices=groups)
    parser.add_argument("--case", action="append", help="filter one named suite")
    parser.add_argument("--dt", type=float, choices=(.001, .004), required=True)
    parser.add_argument("--envs", type=int, choices=(1, 64), required=True)
    parser.add_argument("--offset", type=float, nargs=3, help="same-offset singleton control")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    suites = args.suite or groups
    if args.case and len(suites) != 1:
        parser.error("--case requires one --suite")
    if args.offset and args.envs != 1:
        parser.error("--offset can only be used with a singleton")
    offsets = [tuple(args.offset)] if args.offset else [(0.5 * (i % 8), 0.5 * (i // 8), 0.) for i in range(args.envs)]
    for group in suites:
        matrix(group, args.dt, offsets, args.output, args.case)


if __name__ == "__main__":
    main()
