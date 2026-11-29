"""Decompose the T4 final ball force per control: linear model vs snap relay.

    python t4_force_decomposition.py --old OLD_SUITE --new NEW_SUITE \
        --references references/full_controls.json --output OUT.json

OLD_SUITE and NEW_SUITE are `tests.acceptance.robotwin.timestep_suite` output
directories (each with T4/<case>/trace.jsonl) of the same timestep, run without and
with the snap relay. T4 drives a 50 g ball with a 3000 N/m spring toward a target
moving at 5 mm/s along the press direction and stops at 98% travel; its reported
`force_norm_n` is the commanded ball force, which includes +0.4905 N of vertical
gravity compensation. Per control this script reports, at the termination step:
the travel u, the force norm, the push along the press direction without the
compensation, its off-axis part, and the largest push before termination. The push
is compared with each model's restoring force at u:
- linear: reference_force_n * (u + passive preload fraction) for buttons and
  shoulders; the D-pad has no preload, and its torque is stiffness_nm_per_rad * q;
- snap: the pressed branch f_L(u) * Fp of the joint's family.
Read-only; it does not run a simulation.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

GRAVITY_COMPENSATION = np.array([0.0, 0.0, 0.05 * 9.81])  # T4 ball mass 50 g
CASES = {"A": ("south", "a_press"), "B": ("east", "b_press"), "X": ("west", "x_press"),
         "Y": ("north", "y_press"), "View": ("back", "view_press"), "Menu": ("start", "menu_press"),
         "Guide": ("guide", "guide_press"), "LB": ("left_shoulder", "left_shoulder_press"),
         "RB": ("right_shoulder", "right_shoulder_press"), "Dpad_up": ("dpad_up", "dpad_vertical"),
         "Dpad_down": ("dpad_down", "dpad_vertical"), "Dpad_left": ("dpad_left", "dpad_horizontal"),
         "Dpad_right": ("dpad_right", "dpad_horizontal")}


def value(record):
    return record["value"] if isinstance(record, dict) else record


def models(references):
    snap = references["snap_switch_model"]
    family = {joint: spec for spec in snap["families"].values() for joint in spec["joints"]}
    groups = {joint: group for group in references["control_groups"].values()
              for joint in group.get("joints", [])}
    preload = value(references["passive_preload_policy"]["preload_fraction"])

    def pressed(joint, u):
        spec = family[joint]
        f_v, f_rel = value(spec["f_valley"]), value(spec["f_release"])
        u_v, u_r = value(spec["u_v_valley"]), value(spec["u_r_release"])
        return (f_v + (f_v - f_rel) / (u_v - u_r) * (u - u_v)) * value(snap["peak_force"][joint])

    def linear(joint, u, q):
        group = groups[joint]
        if joint.startswith("dpad"):
            return value(group["stiffness_nm_per_rad"]) * abs(q)  # N m
        return value(group["reference_force_n"]) * (u + preload)  # N

    return pressed, linear


def analyse(path, channel, joint):
    rows = [json.loads(line) for line in Path(path).open()]
    approach = [r for r in rows if r["probe"]["phase"] == "approach"]
    start, end = (np.asarray(approach[i]["probe"]["target_m"]) for i in (0, -1))
    direction = (end - start) / np.linalg.norm(end - start)
    k = next(i for i, r in enumerate(rows) if r["probe"]["termination"])
    force = np.asarray(rows[k]["probe"]["force_n"])
    spring = force - GRAVITY_COMPENSATION
    push = float(spring @ direction)
    pushes = [float((np.asarray(r["probe"]["force_n"]) - GRAVITY_COMPENSATION) @ direction)
              for r in rows[:k + 1] if r["probe"]["phase"] in ("press", "hold")]
    return {"direction_z": float(direction[2]), "u": float(rows[k]["travel"][channel]),
            "q": float(rows[k]["joints"][joint]), "force_norm_n": float(np.linalg.norm(force)),
            "push_n": push, "off_axis_n": float(np.linalg.norm(spring - push * direction)),
            "peak_push_n": max(pushes)}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--old", type=Path, required=True)
    parser.add_argument("--new", type=Path, required=True)
    parser.add_argument("--references", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    pressed, linear = models(json.loads(args.references.read_text()))
    result = {}
    for case, (channel, joint) in CASES.items():
        old = analyse(args.old / "T4" / case / "trace.jsonl", channel, joint)
        new = analyse(args.new / "T4" / case / "trace.jsonl", channel, joint)
        old["model_restoring"] = linear(joint, old["u"], old["q"])
        new["model_restoring"] = pressed(joint, new["u"])
        row = {"joint": joint, "old": old, "new": new,
               "force_norm_ratio": new["force_norm_n"] / old["force_norm_n"],
               "push_ratio": new["push_n"] / old["push_n"],
               "model_ratio": new["model_restoring"] / old["model_restoring"]}
        if not joint.startswith("dpad"):
            row["old_push_minus_model_n"] = old["push_n"] - old["model_restoring"]
            row["new_push_minus_model_n"] = new["push_n"] - new["model_restoring"]
        result[case] = row
        print(f"{case:>10} u {old['u']:.3f}/{new['u']:.3f} norm {old['force_norm_n']:.3f}->{new['force_norm_n']:.3f} "
              f"push {old['push_n']:.3f}->{new['push_n']:.3f} model {old['model_restoring']:.4g}->{new['model_restoring']:.4g} "
              f"push ratio {row['push_ratio']:.3f} model ratio {row['model_ratio']:.3f} peak {new['peak_push_n']:.3f}")
    args.output.write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
