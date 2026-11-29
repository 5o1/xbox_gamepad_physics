"""RC1 one-DOF equilibrium: a4 default must equal a3; a4 with the option must pass.

Uses the unchanged S2 RC1_H fixture copied for l2dev1
(`../snap_prototype/l2_binding/tests/s2_model.py`, `s2_step.py`): A button,
1 ms, 10/1 iterations, branch H fixed, constant qf = 0.6 Fp for 2 s, final
0.25 s scored. Run each SAPIEN build in its own environment, then compare.

    python rc1_compare.py run --urdf URDF --output OUT_A3        # a3 env: flag off only
    python rc1_compare.py run --urdf URDF --output OUT_A4        # a4 env: off and on
    python rc1_compare.py compare --a3 OUT_A3 --a4 OUT_A4 --output RESULT.json

`compare` requires the a3 and a4 flag-off traces to be bitwise identical
(q, v, P_meas), the a4 flag-off error to reproduce the historical a3 value
(0.12813 T, B2 rule), and the a4 flag-on error to be <= 1% T (B2 gate).
"""
import argparse
import gc
import hashlib
import importlib.metadata
import json
from pathlib import Path
import platform
import sys

FIXTURE = Path(__file__).resolve().parents[1] / "snap_prototype/l2_binding/tests"
A3_REPORTED_ERROR_T = 0.12813
STEPS = 2000


def run(args):
    sys.path.insert(0, str(FIXTURE))
    import numpy as np
    import sapien
    from experiments.common.snap_prototype import protocol
    from s2_model import Model
    from s2_step import step

    has_option = hasattr(sapien.physx.PhysxSystem, "get_enable_external_forces_every_iteration")
    if not has_option:
        # a3 has no such parameter; omitting a False keyword is the a3 default.
        original = sapien.physx.set_scene_config

        def a3_set_scene_config(*positional, enable_external_forces_every_iteration=False, **keywords):
            assert enable_external_forces_every_iteration is False
            return original(*positional, **keywords)

        sapien.physx.set_scene_config = a3_set_scene_config
    args.output.mkdir(parents=True, exist_ok=False)
    btn = protocol.button("A", args.urdf)
    rows = []
    for enabled in ((False, True) if has_option else (False,)):
        model = Model(btn, .001, "main", args.urdf, None, iterations=(10, 1),
                      enable_external_forces_every_iteration=enabled)
        system = model.scene.physx_system
        readback = system.get_enable_external_forces_every_iteration() if has_option else None
        if has_option:
            assert readback == enabled, (readback, enabled)
        q, v, measured = [], [], []
        for _ in range(STEPS):
            result = step(model, {}, 0, .6 * btn.Fp, "qf")
            q.append(result["q"])
            v.append(result["v"])
            measured.append(result["P_meas"])
        q, v, measured = map(np.asarray, (q, v, measured))
        k, target = protocol.branch_linear(btn, 0)
        expected = target + .6 * btn.Fp / k
        stem = "flag_on" if enabled else "flag_off"
        np.savez_compressed(args.output / f"{stem}.npz", q=q, v=v, P_meas=measured)
        rows.append(dict(
            case=stem, flag=enabled, scene_flag_readback=readback,
            expected_q_over_T=expected / btn.T,
            q_tail_mean_over_T=float(np.mean(q[-250:]) / btn.T),
            error_over_T=float(np.max(np.abs(q[-250:] - expected)) / btn.T),
            finite=bool(np.isfinite(q).all() and np.isfinite(v).all()),
            load_readback_error_N=float(np.max(np.abs(measured - .6 * btn.Fp))),
            solver_iterations=model.iterations, tgs=bool(system.config.enable_tgs),
        ))
        print(json.dumps(rows[-1]), flush=True)
        model.close()
        del model
        gc.collect()
    summary = dict(
        sapien=importlib.metadata.version("sapien"), python=platform.python_version(),
        numpy=np.__version__, has_option_binding=has_option,
        urdf_sha256=hashlib.sha256(args.urdf.read_bytes()).hexdigest(), cases=rows,
    )
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


def compare(args):
    import numpy as np

    a3 = json.loads((args.a3 / "summary.json").read_text())
    a4 = json.loads((args.a4 / "summary.json").read_text())
    traces = {}
    for name in ("q", "v", "P_meas"):
        x = np.load(args.a3 / "flag_off.npz")[name]
        y = np.load(args.a4 / "flag_off.npz")[name]
        traces[name] = dict(bitwise_equal=bool(x.shape == y.shape and np.array_equal(x, y)),
                            max_abs_difference=float(np.max(np.abs(x - y))) if x.shape == y.shape else None)
    cases = {row["case"]: row for row in a4["cases"]}
    off, on = cases["flag_off"], cases["flag_on"]
    gates = dict(
        same_urdf=a3["urdf_sha256"] == a4["urdf_sha256"],
        a3_has_no_option=a3["has_option_binding"] is False,
        a4_default_readback_false=off["scene_flag_readback"] is False,
        a4_enabled_readback_true=on["scene_flag_readback"] is True,
        a4_default_bitwise_equal_a3=all(t["bitwise_equal"] for t in traces.values()),
        a4_default_reproduces_a3_error=abs(off["error_over_T"] - A3_REPORTED_ERROR_T) < 1e-4,
        a4_enabled_within_one_percent_T=on["error_over_T"] <= .01,
        all_finite=all(row["finite"] for row in a3["cases"] + a4["cases"]),
    )
    result = dict(a3=a3, a4=a4, flag_off_traces=traces, gates=gates, passed=all(gates.values()))
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(dict(gates=gates, traces=traces, a4_off_error_T=off["error_over_T"],
                          a4_on_error_T=on["error_over_T"]), indent=2))
    return 0 if result["passed"] else 1


def compare_builds(args):
    """Two builds that both bind the option: every trace must be bitwise equal."""
    import numpy as np

    reference = json.loads((args.reference / "summary.json").read_text())
    candidate = json.loads((args.candidate / "summary.json").read_text())
    traces = {}
    for case in ("flag_off", "flag_on"):
        for name in ("q", "v", "P_meas"):
            x = np.load(args.reference / f"{case}.npz")[name]
            y = np.load(args.candidate / f"{case}.npz")[name]
            traces[f"{case}.{name}"] = bool(x.shape == y.shape and np.array_equal(x, y))
    cases = lambda s: {row["case"]: row for row in s["cases"]}
    r, c = cases(reference), cases(candidate)
    gates = dict(
        same_urdf=reference["urdf_sha256"] == candidate["urdf_sha256"],
        both_bind_the_option=reference["has_option_binding"] and candidate["has_option_binding"],
        readbacks_match=all(r[k]["scene_flag_readback"] == c[k]["scene_flag_readback"] for k in ("flag_off", "flag_on")),
        all_traces_bitwise_equal=all(traces.values()),
    )
    result = dict(reference=reference, candidate=candidate, traces=traces, gates=gates, passed=all(gates.values()))
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(dict(gates=gates, traces=traces), indent=2))
    return 0 if result["passed"] else 1


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("run")
    one.add_argument("--urdf", type=Path, required=True)
    one.add_argument("--output", type=Path, required=True)
    two = sub.add_parser("compare")
    two.add_argument("--a3", type=Path, required=True)
    two.add_argument("--a4", type=Path, required=True)
    two.add_argument("--output", type=Path, required=True)
    three = sub.add_parser("compare-builds", help="a4 vs a5 and later: both bind the option")
    three.add_argument("--reference", type=Path, required=True)
    three.add_argument("--candidate", type=Path, required=True)
    three.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "compare-builds":
        return compare_builds(args)
    if args.command == "run":
        run(args)
        return 0
    return compare(args)


if __name__ == "__main__":
    raise SystemExit(main())
