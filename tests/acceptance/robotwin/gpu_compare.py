"""Compare a6 CPU, singleton GPU, and every replicated GPU environment."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from tests.acceptance.records import save_result
from tests.acceptance.robotwin import stick_cone_production


GROUPS = {"T1": 6, "T2": 12, "cone": 6, "T3v2": 10, "T4v1": 26, "T4v2": 26}
CPU_NAME = {"T4v1": "T4"}
CASE_FIELDS = {"T1": "angle_deg", "T2": "multiplier", "cone": "direction", "T3v2": "vertical_force_n"}


def verdict(row):
    state = row.get("status")
    if state in ("numerical_divergence", "execution_error", "fixture_invalid", "unsupported", "not_run"):
        return state
    result = row.get("physics_passed", row.get("passed"))
    return "passed" if result is True else "failed" if result is False else "unsupported"


def why(group, row):
    state = verdict(row)
    if state == "passed":
        return []
    if state == "numerical_divergence":
        return [row["first_nonfinite"]]
    if state != "failed":
        return [row.get("missing_reason", state)]
    if group == "T1":
        return [
            name for name, passed in (
                ("low force travel > 0.05", row["low_force_max_signal_or_fraction"] <= .05),
                ("transition window absent or > 1 N", row["transition_window_n"] is not None and row["transition_window_n"] <= 1),
                ("50% crossing absent or outside ±10%", row["trigger_force_n"] is not None and
                 abs(row["trigger_force_n"] / row["predicted_force_n"] - 1) <= .1),
                ("final click travel > 0.05", max(row["final"]["travel"], row["final"]["raw_fraction"]) <= .05),
                ("shaft angle error > 0.5°", row["max_angle_error_deg"] <= .5),
            ) if not passed
        ]
    if group == "T2":
        return ["low-load stable max > 0.05" if row["multiplier"] <= .95 else "high-load stable min < 0.95"]
    if group == "cone":
        criteria = json.loads(stick_cone_production.P.read_text())["criteria"]
        return [name for name, passed in (
            ("shaft exceeds cone upper bound", row["upper_bound_pass"]),
            ("single-axis steady angle below boundary minimum", row["direction"] == "diagonal45" or row["boundary_reached"]),
            ("released shaft angle exceeds bound", row["release_max_deg"] <= criteria["release_max_deg"]),
            ("released joint speed exceeds bound", row["release_max_speed_rad_s"] <= criteria["release_joint_speed_max_rad_s"]),
        ) if not passed]
    if group == "T3v2":
        return [name for name, passed in (
            ("cross-axis low-force click travel exceeds bound", row["low_force_pass"] is not False),
            ("positive-control click travel below bound", row["positive_control_pass"] is not False),
            ("unload travel exceeds return bound", row["unload_pass"]),
        ) if not passed]
    return [name for name, passed in (
        ("target hold below frozen threshold", row["signal_passed"]),
        ("other channel misfire during hold", row["no_misfires"]),
        ("target failed to return to neutral in time", row["return_passed"]),
        ("internal contact detected", not (row.get("internal_peak_impulse_ns", 0) or row.get("internal_pairs"))),
    ) if not passed]


def summarize(raw, *, partial=False):
    comparisons, counts, differences = [], {}, []
    for dt in (".001", ".004"):
        counts[dt] = {}
        for group, expected in GROUPS.items():
            file = (raw / f"baseline-h1-v2-{dt}" / "results.json" if group == "T4v2" else
                    raw / f"baseline-h1-suites-{dt}" / CPU_NAME.get(group, group) / "results.json")
            cpu_rows = json.loads(file.read_text())["results"]
            cpu = {f"{r['side']}_{r[CASE_FIELDS[group]]}" if group in CASE_FIELDS else r["case"]: r for r in cpu_rows}
            assert len(cpu) == expected, (dt, group, len(cpu))
            matrices = []
            for n in (1, 64):
                file = raw / f"gpu-{dt}-n{n}" / group / "results.json"
                cases = json.loads(file.read_text())["cases"] if file.exists() else {}
                if not partial:
                    assert set(cases) == set(cpu), (dt, group, n, set(cpu) - set(cases))
                assert all(len(row["envs"]) == n for row in cases.values())
                matrices.append(cases)
            single, batch = matrices
            counts[dt][group] = summary = {
                "CPU": {k: sum(verdict(r) == k for r in cpu_rows) for k in sorted(set(map(verdict, cpu_rows)))}
            }
            for n, cases in zip((1, 64), matrices):
                states = [verdict(r) for c in cases.values() for r in c["envs"]]
                summary[f"N{n}"] = {"cases": len(cases), "envs": len(states),
                                    **{k: states.count(k) for k in sorted(set(states))}}
            for case, native in cpu.items():
                one = single.get(case, {}).get("envs", [None])[0]
                many = batch.get(case, {}).get("envs", [])
                key = {"dt": dt, "group": group, "case": case}
                rows = ([one] if one is not None else []) + many
                comparisons.append({**key, "cpu": native, "gpu_single": one, "gpu_batch": many})
                for i, r in enumerate(rows):
                    n = 1 if i == 0 and one is not None else 64
                    against_cpu = verdict(r) != verdict(native)
                    against_single = n == 64 and one is not None and verdict(r) != verdict(one)
                    if against_cpu or against_single:
                        differences.append({
                            **key, "n": n, "env": r["env"],
                            "cpu": verdict(native), "gpu_single": verdict(one) if one is not None else None,
                            "gpu": verdict(r), "differs_from_cpu": against_cpu, "differs_from_single": against_single,
                            "cpu_criteria": why(group, native), "gpu_criteria": why(group, r),
                        })
    return {"counts": counts, "verdict_differences": differences, "case_comparisons": comparisons}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--partial", action="store_true")
    args = parser.parse_args()
    result = summarize(args.raw, partial=args.partial)
    save_result(args.output, result)
    print(json.dumps({"counts": result["counts"], "verdict_differences": len(result["verdict_differences"])}))
