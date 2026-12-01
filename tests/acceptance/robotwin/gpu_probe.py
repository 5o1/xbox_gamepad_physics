"""Paired physical snap probes using frozen T4 v1 target trajectories."""

import argparse
import json
from itertools import groupby
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tests.acceptance import load_suite
from tests.acceptance.robotwin import executor, run_suite
from tests.acceptance.robotwin.test_gpu_handle import make_system, subscene
from tests.acceptance.robotwin.timestep_protocol import resample_suite
from tests.acceptance.runner import ball_force
from xbox_gamepad_physics.robotwin.snap import SNAP, drive_of, packaged_snap_record


class GpuSphereProbe(executor.RobotwinPressExecutor):
    """Frozen rigid sphere geometry with a5 buffer I/O."""

    def __init__(self, timestep):
        self.system = make_system(timestep)
        self.subscene = subscene(self.system, (0, 0, 0))

    def reset_case(self, suite, case):
        with patch.object(executor, "create_scene", return_value=self.subscene):
            super().reset_case(suite, case)
        self.system.gpu_init()
        self.gpu = self.gamepad._gpu
        self.query = self.system.gpu_create_contact_pair_impulse_query(
            [(self.links[case.plan["link"]], self.ball)])

    def ball_state(self):
        with self.gpu.use_stream():
            self.system.gpu_fetch_rigid_dynamic_data()
            data = self.gpu.view("rigid_dynamic_data")[self.ball.gpu_index].tolist()
        return {"position_m": data[:3], "velocity_m_s": data[7:10]}

    def apply_ball_force(self, force_n):
        with self.gpu.use_stream():
            force_buffer = self.gpu.view("rigid_dynamic_force")
            force_buffer[self.ball.gpu_index] = force_buffer.new_tensor(force_n)
            self.system.gpu_apply_rigid_dynamic_force()

    def probe_impulse(self, _link):
        with self.gpu.use_stream():
            self.system.gpu_query_contact_pair_impulses(self.query)
            return self.query.cuda_impulses.torch()[0].tolist()

    def restore_construction_state(self, case):
        """Hold initial coordinates constant in the diagnostic warm-step control."""
        self.gamepad._batch.reset()
        p = np.asarray(case.plan["start_m"]) - 0.015 * np.asarray(case.plan["direction"])
        with self.gpu.use_stream():
            self.system.gpu_fetch_rigid_dynamic_data()
            buffer = self.gpu.view("rigid_dynamic_data")
            buffer[self.ball.gpu_index] = buffer.new_tensor([*p, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0])
            self.system.gpu_apply_rigid_dynamic_data()


def cpu_impulse(probe, link):
    result = np.zeros(3)
    for contact in probe.scene.get_contacts():
        pair = contact.bodies
        if probe.ball in pair and link in pair:
            sign = 1 if pair[0] == link else -1
            for point in contact.points:
                result += sign * np.asarray(point.impulse)
    return result.tolist()


def probe_trace(probe, suite, case, targets):
    joint, body = case.plan["joint"], case.plan["link"]
    direction = np.asarray(case.plan["direction"], dtype=float)
    direction /= np.linalg.norm(direction)
    gpu = isinstance(probe, GpuSphereProbe)
    pad = probe.gamepad
    column = pad._binding(joint).qpos_offset
    snap = (pad._gpu.pads[pad.articulation] if gpu else pad._snap)
    law = snap.laws[joint] if gpu else snap._laws[column]
    result = []
    for step, target in enumerate(targets):
        pre_q = pad.joint_position(joint)
        pre_qd = pad.joint_velocity(joint)
        ball = probe.ball_state()
        force = ball_force(suite.settings, target, ball["position_m"], ball["velocity_m_s"],
                           suite.fixture["gravity_m_s2"])
        probe.apply_ball_force(force)
        probe.step(suite.fixture["dt_s"])
        impulse = probe.probe_impulse(body) if gpu else cpu_impulse(probe, probe.links[body])
        state, side = snap.states[joint] if gpu else (snap._state[column], snap._side[column])
        mode = pad.snap_modes()[joint]
        if mode == SNAP:
            stiffness, drive_target = drive_of(law, state, side)
        else:
            stiffness = pad._binding(joint).joint.stiffness
            drive_target = pad._passive_targets[joint]
        result.append({
            "step": step, "pre_q": pre_q, "pre_qd": pre_qd, "q": pad.joint_position(joint),
            "state": pad.snap_states()[joint], "internal_state": state, "mode": mode, "side": side,
            "force_n": float(np.dot(impulse, direction) / suite.fixture["dt_s"]),
            "elastic_generalized_effort": stiffness * (drive_target - pre_q),
            "snap_reference": {"press_q": law.q_p, "release_q": law.q_r, "repress_q": law.q_v},
        })
    return result


def group_states(trace):
    return [(state, list(samples)) for state, samples in groupby(trace, key=lambda row: row["state"])]


def curve(points):
    data = np.array([(abs(row["q"]), row["force_n"]) for row in points])
    data = data[np.argsort(data[:, 0], kind="stable")]
    q, offsets = np.unique(data[:, 0], return_index=True)
    force = [float(np.median(data[i:j, 1])) for i, j in zip(offsets, [*offsets[1:], len(data)])]
    return q, force


def compare(cpu, gpu, case):
    fp = float(packaged_snap_record()["peak_force"][case.plan["joint"]]["value"])
    if case.plan["kind"] == "dpad":
        arm = np.cross(np.asarray(case.plan["point_m"]) - case.plan["pivot_m"], case.plan["direction"])
        fp /= abs(np.dot(arm, case.plan["axis_world"]))
    a, b = group_states(cpu), group_states(gpu)
    states = [[name for name, _ in groups] for groups in (a, b)]
    crosses, curves = [], []
    if states[0] == states[1]:
        for i, ((name, first), (_, second)) in enumerate(zip(a, b)):
            if i:
                row_a, row_b = first[0], second[0]
                crosses.append({"state": name, "cpu_step": row_a["step"], "gpu_step": row_b["step"],
                                "delta_step": row_b["step"] - row_a["step"],
                                "cpu_crossing_q": row_a["pre_q"], "gpu_crossing_q": row_b["pre_q"],
                                "delta_q": row_b["pre_q"] - row_a["pre_q"],
                                "before_jump_delta_n": b[i - 1][1][-1]["force_n"] - a[i - 1][1][-1]["force_n"],
                                "after_jump_delta_n": row_b["force_n"] - row_a["force_n"]})
            qa, fa = curve(first)
            qb, fb = curve(second)
            low, high = max(qa[0], qb[0]), min(qa[-1], qb[-1])
            domain = np.unique(np.concatenate([qa, qb]))
            domain = domain[(domain >= low) & (domain <= high)]
            maximum = (float(np.max(np.abs(np.interp(domain, qa, fa) - np.interp(domain, qb, fb))))
                       if len(domain) else None)
            curves.append({"state": name, "samples": len(domain), "max_force_delta_n": maximum})
    tolerance = 0.02 * fp
    passed = (states[0] == states[1] and all(item["max_force_delta_n"] is not None and
              item["max_force_delta_n"] <= tolerance for item in curves) and
              all(abs(item[f"{part}_jump_delta_n"]) <= tolerance
                  for item in crosses for part in ("before", "after")))
    def events(groups):
        return [{"from": previous[0], "to": name, **rows[0]}
                for previous, (name, rows) in zip(groups, groups[1:])]

    def first_difference(field, samples):
        for x, y in samples:
            if x[field] != y[field]:
                return {"step": x["step"], "cpu": x[field], "gpu": y[field],
                        "delta": y[field] - x[field]}
        return None

    contact = [(x, y) for x, y in zip(cpu, gpu) if x["force_n"] or y["force_n"]]
    force_delta = np.asarray([y["force_n"] - x["force_n"] for x, y in contact])
    press_force = ({"steps_with_contact": len(force_delta),
                    "max_abs_delta_n": float(np.abs(force_delta).max()),
                    "mean_abs_delta_n": float(np.abs(force_delta).mean()),
                    "rms_delta_n": float(np.sqrt(np.mean(force_delta ** 2)))}
                   if len(force_delta) else None)

    return {"passed": passed, "case": case.case_id, "states": states, "equivalent_peak_n": fp,
            "cpu_events": events(a), "gpu_events": events(b),
            "first_force_difference": first_difference("force_n", contact),
            "first_q_difference": first_difference("q", zip(cpu, gpu)),
            "first_contact_q_difference": first_difference("q", contact), "press_force": press_force,
            "tolerance_n": tolerance, "crossings": crosses, "curves": curves}


def run(dt, baseline, output, *, restore_initial=False, scripted_linear=False):
    suite = resample_suite(dt, load_suite())
    output.mkdir(parents=True, exist_ok=True)
    results = []
    for case_name in ("A", "LB", "Dpad_up"):
        case = suite.case(case_name)
        path = baseline / case_name / "trace.jsonl"
        with path.open() as stream:
            targets = [json.loads(line)["probe"]["target_m"] for line in stream]
        gpu = GpuSphereProbe(dt)
        gpu.reset_case(suite, case)
        if restore_initial:
            gpu.restore_construction_state(case)
        cpu = executor.RobotwinPressExecutor()
        with patch.object(executor, "create_scene", side_effect=run_suite.cpu_scene):
            cpu.reset_case(suite, case)
        if scripted_linear:
            joint = case.plan["joint"]
            for probe in (cpu, gpu):
                probe.gamepad.set_joint_target(joint, probe.gamepad._passive_targets[joint])
        traces = [probe_trace(probe, suite, case, targets) for probe in (cpu, gpu)]
        for device, trace in zip(("cpu", "gpu"), traces):
            (output / f"{case_name}-{device}.json").write_text(json.dumps(trace) + "\n")
        result = compare(*traces, case)
        result["mode"] = "scripted_linear_control" if scripted_linear else "snap"
        print(json.dumps(result), flush=True)
        results.append(result)
    (output / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    return scripted_linear or all(row["passed"] for row in results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--dt", type=float, choices=(.001, .004), required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--restore-initial", action="store_true")
    parser.add_argument("--scripted-linear", action="store_true")
    args = parser.parse_args()
    raise SystemExit(not run(args.dt, args.baseline, args.output, restore_initial=args.restore_initial,
                             scripted_linear=args.scripted_linear))
