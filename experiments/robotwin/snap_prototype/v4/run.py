"""Protocol v4 (experiments/common/snap_prototype/protocol_v4.json): the v3 harness with the
productized curves and the production armed relay.

    python -m experiments.robotwin.snap_prototype.v4.run --stage gate|point|probe \
        --urdf URDF --library NATIVE_V4 --output OUT [--v3-index V3/index.json]

NATIVE_V4 is built by build_v4.py (rc/native.cpp plus a read-only CFM getter).

Stage ``gate`` (critical, first): with v4 inactive, reproduce two v3 fingertip cells against
the v3 index (rtol 1e-9, atol 1e-12). Stages ``point`` (184 cases) and ``probe`` (32
articulated sphere-probe cases) run with v4 active and add report-only switch counts,
contact flips and load jumps per case.
"""
import argparse
from contextlib import ExitStack
import ctypes
import gc
import hashlib
import json
import math
from pathlib import Path
from unittest.mock import patch

import numpy as np
import sapien

from experiments.common.snap_prototype import protocol
from ..rc.full_v2 import case_run
from ..rc.run import Native
from ..run_sapien import save_json
from ..v3 import presser
from ..v3.presser import ControlModel, FingertipModel

PROTOCOL = Path(__file__).resolve().parents[3] / "common/snap_prototype/protocol_v4_1.json"
GATE_CELLS = (("A", .001, "C5r@r4"), ("Guide", .004, "C5t@r7"))


def report_only(trace, btn, phases=None):
    q = np.asarray(trace["q"])
    z = np.asarray(trace["z"]) if "z" in trace else np.zeros_like(q)
    load = np.asarray(trace["P_meas"])
    jumps = np.diff(load) / btn.Fp
    out = dict(branch_switches=int(np.count_nonzero(np.diff(z))),
               contact_flips=int(np.count_nonzero(np.diff((q >= btn.q_m).astype(int)))),
               max_load_jump_over_Fp=float(np.max(np.abs(jumps))) if len(jumps) else 0.0)
    if "drive_k" in trace:
        drive = np.stack([np.asarray(trace["drive_k"]), np.asarray(trace["drive_target"])], axis=1)
        out["drive_writes"] = int(np.count_nonzero(np.any(np.diff(drive, axis=0) != 0, axis=1)))
    if phases and len(jumps):
        t = np.asarray(trace["t"])[1:]
        for name, key, sign in (("unloading", "release_step_max_rise_over_Fp", 1), ("loading", "press_step_max_drop_over_Fp", -1)):
            if name in phases:
                a, b = phases[name]
                window = sign * jumps[(t >= a) & (t < b)]
                out[key] = float(np.max(window)) if len(window) else None
    return out


def matrix(a, adapter, probe, cells, registered, wheel):
    held, rows = {}, []

    def factory(btn, dt, candidate, args, native):
        held["model"] = (FingertipModel if probe else ControlModel)(btn, dt, "baseline", args.urdf, native)
        return held["model"]

    with ExitStack() as context:
        # v3's configuration readback names the l2dev1 wheel; v4 registers the a5 wheel.
        context.enter_context(patch.object(presser, "WHEEL", wheel))
        linktype = sapien.physx.PhysxArticulationLinkComponent
        for suffix in ("position", "velocity"):
            name = f"get_solver_{suffix}_iterations"

            def getter(link, method=name):
                return getattr(link.articulation, method)()
            context.enter_context(patch.object(linktype, name, getter, create=True))
        # The v3 presser read CFM through the l2dev1-only binding; a4/a5 have none, so read the
        # same public PhysX getter through the v4 diagnostic library (native_v4.cpp).
        getter = adapter.lib.v4_get_cfm_scale
        getter.argtypes, getter.restype = [ctypes.c_size_t, ctypes.POINTER(ctypes.c_float)], ctypes.c_int

        def cfm_scale(link):
            out = ctypes.c_float()
            if getter(link._physx_pointer, ctypes.byref(out)) != 1:
                raise RuntimeError("v4_get_cfm_scale failed")
            return float(out.value)
        context.enter_context(patch.object(linktype, "get_cfm_scale", cfm_scale, create=True))
        for name, dt, case in cells:
            row = case_run(a, adapter, "baseline", name, dt, case, model_factory=factory)
            model = held.pop("model")
            row["registered_protocol_id"] = registered
            row["metric_semantics_version"] = 2
            dest = a.output / row["raw_trace"]
            trace = np.load(dest)
            row["report_only"] = report_only(trace, model.btn, row.get("phases"))
            if probe:  # as protocol v3 recorded it (v3/run.py run_matrix)
                samples = np.asarray(model.finger_samples)
                loading = (trace["t"] >= row["phases"]["loading"][0]) & (trace["t"] < row["phases"]["loading"][1])
                inside = (trace["probe_s"] >= 0) & (trace["probe_s"] <= model.btn.T)
                tracking = samples[:, 2]
                row["fingertip_report_only"] = dict(
                    max_error_m=float(np.max(tracking)), rms_error_m=float(np.sqrt(np.mean(tracking**2))),
                    loading_max_error_m=float(np.max(tracking[loading])),
                    loading_rms_error_m=float(np.sqrt(np.mean(tracking[loading]**2))),
                    contact_count_inside_min=int(np.min(samples[inside, 3])),
                    contact_count_inside_max=int(np.max(samples[inside, 3])),
                    max_abs_drive_force=float(np.max(np.abs(samples[:, 4]))),
                    min_q_over_T=float(np.min(trace["q"]) / model.btn.T))
                np.savez_compressed(str(dest.with_suffix("")) + ".fingertip.npz", samples=samples)
                row["load_application"] = "Articulation-link sphere contact; frozen generalized impulse/dt measurement"
            row["curve"] = None if model.btn.curve is None else dict(zip(
                ("u_p", "u_v", "u_r", "u_a", "f_v", "f_rel", "f0"), model.btn.curve))
            save_json(Path(str(dest.with_suffix("")) + ".json"), row)
            rows.append(row)
            save_json(a.output / "index.json", rows)
            del model
            gc.collect()
    return rows


def differences(new, old, path="metrics", rtol=1e-9, atol=1e-12):
    if isinstance(new, dict) and isinstance(old, dict):
        out = []
        for key in sorted(set(new) | set(old)):
            out += differences(new.get(key), old.get(key), f"{path}.{key}", rtol, atol)
        return out
    if isinstance(new, (list, tuple)) and isinstance(old, (list, tuple)):
        if len(new) != len(old):
            return [f"{path}: length {len(new)} != {len(old)}"]
        return [d for i, (x, y) in enumerate(zip(new, old)) for d in differences(x, y, f"{path}[{i}]", rtol, atol)]
    if isinstance(new, bool) or isinstance(old, bool) or not isinstance(new, (int, float)) or not isinstance(old, (int, float)):
        return [] if new == old else [f"{path}: {new!r} != {old!r}"]
    if math.isnan(new) and math.isnan(old):
        return []
    return [] if math.isclose(new, old, rel_tol=rtol, abs_tol=atol) else [f"{path}: {new!r} != {old!r}"]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--stage", choices=("gate", "point", "probe"), required=True)
    p.add_argument("--urdf", type=Path, required=True)
    p.add_argument("--library", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--v3-index", type=Path)
    p.add_argument("--protocol", type=Path, default=PROTOCOL)
    p.add_argument("--buttons", nargs="+", default=protocol.BUTTONS, choices=protocol.BUTTONS)
    p.add_argument("--dt", nargs="+", type=float, default=(.001, .004), choices=(.001, .004))
    p.add_argument("--cases", nargs="+", choices=protocol.CASES + protocol.PROBE_CASES)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    registered = json.loads(a.protocol.read_text())
    wheel = registered["configuration_under_test"]["wheel"]
    sources = {str(f): hashlib.sha256(f.read_bytes()).hexdigest()
               for top in ("experiments/common/snap_prototype", "experiments/robotwin/snap_prototype", "src")
               for f in Path(top).rglob("*") if f.is_file() and f.suffix in (".py", ".json")}
    save_json(a.output / "sources.json", sources)
    adapter = Native(a.library)
    if a.stage == "gate":
        protocol.activate_v4(None)
        rows = matrix(a, adapter, True, GATE_CELLS, "snap-prototype-20261122-v3 (v4 reproduction gate)", wheel)
        reference = {(r["button"], r["dt"], r["case_id"]): r for r in json.loads(a.v3_index.read_text())}
        diffs = {f"{r['button']} {r['dt']} {r['case_id']}": differences(r["metrics"], reference[(r["button"], r["dt"], r["case_id"])]["metrics"])
                 for r in rows}
        save_json(a.output / "gate.json", dict(cells=list(diffs), differences=diffs, passed=not any(diffs.values())))
        print(json.dumps({k: v[:3] for k, v in diffs.items()}, indent=1))
        raise SystemExit(0 if not any(diffs.values()) else 1)
    protocol.activate_v4(registered["changes"]["curves"], registered["changes"].get("release_unload_steps"))
    probe = a.stage == "probe"
    cases = a.cases or (protocol.PROBE_CASES if probe else protocol.CASES)
    cells = [(name, dt, case) for dt in a.dt for name in a.buttons for case in cases]
    rows = matrix(a, adapter, probe, cells, registered["protocol_id"], wheel)
    summary = dict(stage=a.stage, cells=len(rows), passed=sum(bool(r["metrics"]["pass"]) for r in rows),
                   failures=[(r["button"], r["dt"], r["case_id"]) for r in rows if not r["metrics"]["pass"]],
                   report_only={f"{r['button']} {r['dt']} {r['case_id']}": r["report_only"] for r in rows})
    save_json(a.output / "summary.json", summary)
    print(json.dumps({k: summary[k] for k in ("stage", "cells", "passed", "failures")}, indent=1))


if __name__ == "__main__":
    main()
