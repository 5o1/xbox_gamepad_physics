"""C3-t triangle-proxy metrics and unchanged-geometry gates; node execution only.

The owner defines strict subtheta d<computed upstream theta and endpoint
mismatch >0.01 degrees. NORMAL unit error uses the separately declared numerical
rounding allowance 2*float32 epsilon, derived for a normalized float64 direction
rounded to float32; it is not an owner-literal or physical threshold. Angular
metrics use raw glTF body-local vectors normalized in float64. Only diagnostic
locations are transformed to pad millimeters.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np

try:
    from .test_shell_correction_normals import (body, lossless_record_split_invariants,
                                              edge_normal_metrics, _angle, _distribution)
except ImportError:
    from test_shell_correction_normals import (body, lossless_record_split_invariants,
                                              edge_normal_metrics, _angle, _distribution)
try:
    from .test_shell_correction_normals_adoption import production_repeat_identity
except ImportError:
    from test_shell_correction_normals_adoption import production_repeat_identity
try:
    from .test_shell_correction_topology import boundary_measurement
except ImportError:
    from test_shell_correction_topology import boundary_measurement


def normal_unit_report(path):
    _, _, _, arrays, indices = body(path)
    return _normal_unit_values(arrays["NORMAL"], indices.size)


def _normal_unit_values(values, indexed_corners=0):
    normals = np.asarray(values, dtype=np.float64)
    lengths = np.linalg.norm(normals, axis=1)
    finite = bool(np.isfinite(normals).all())
    nonzero = bool(np.all(lengths > 0))
    bound = float(2 * np.finfo(np.float32).eps)
    error = float(np.abs(lengths - 1).max()) if finite else None
    return {"stored_normal_records": len(normals), "indexed_corners": indexed_corners,
            "finite": finite, "nonzero": nonzero,
            "maximum_abs_float64_length_minus_one": error,
            "unit_error_allowance": bound,
            "allowance_derivation": "2*np.finfo(np.float32).eps: conservative float32 component-rounding allowance for a normalized float64 direction, not a physical threshold",
            "passed": bool(finite and nonzero and error <= bound)}


def candidate_critical_gate(baseline, candidate, repeat, scale_mm):
    invariant = lossless_record_split_invariants(baseline, candidate)
    _, _, _, arrays, indices = body(candidate)
    controls = {"exact": boundary_measurement(arrays["POSITION"].astype(float) * scale_mm, indices, 0),
                "1um": boundary_measurement(arrays["POSITION"].astype(float) * scale_mm, indices, .001)}
    unit = normal_unit_report(candidate)
    deterministic = production_repeat_identity(candidate, repeat)
    result = {"baseline": str(baseline), "candidate": str(candidate),
              "normal_only": invariant, "boundary_controls": controls,
              "normal_unit": unit, "deterministic_repeat": deterministic}
    result["passed"] = bool(invariant["passed"] and invariant["body_triangle_counts"] == [4858, 4858]
        and invariant["unique_position_topology_after"]["unique_positions"] == 2509
        and all(row["boundary_edges"] == 160 and row["branched_boundary_vertices"] == 0 for row in controls.values())
        and unit["passed"] and deterministic["passed"])
    return result


def _pad_transform(inventory):
    parts = json.loads(Path(inventory).read_text())["objects"]
    world = np.asarray(next(row["source_matrix_world"] for row in parts if row["name"] == "Controller Body"))
    conversion = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    return world, world[:3, :3] @ conversion


def _add_pad_locations(row, world, transform, scale_mm):
    result = dict(row)
    for key in ("position0_mm", "position1_mm"):
        result["pad_" + key] = (np.asarray(row[key]) @ transform.T + world[:3, 3] * scale_mm).tolist()
    result["coordinate_basis"] = "position*_mm are raw glTF body-local mm; pad_position*_mm include recorded frame-zero world transform"
    return result


def subtheta_edge_report(path, inventory, scale_mm, theta_radians, scratch):
    """Reuse D's edge math in an exact raw-frame adapter, without affine drift."""
    adapter = Path(scratch) / "raw-frame-inventory.json"
    adapter.write_text(json.dumps({"objects": [{"name": "Controller Body", "source_matrix_world":
        [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]]}]}))
    measured = edge_normal_metrics(path, adapter, scale_mm)
    groups = Counter((tuple(row["position0_mm"]), tuple(row["position1_mm"])) for row in measured["rows"])
    world, transform = _pad_transform(inventory)
    selected, nonmanifold = [], []
    theta_degrees = float(np.degrees(theta_radians))
    for row in measured["rows"]:
        key = (tuple(row["position0_mm"]), tuple(row["position1_mm"]))
        is_manifold = groups[key] == 1 and row["triangle_a"] != row["triangle_b"]
        row["edge_domain"] = "two_distinct_triangle_interior" if is_manifold else "nonmanifold_or_repeated_incidence"
        if not is_manifold:
            nonmanifold.append(row)
        elif row["geometric_dihedral_degrees"] < theta_degrees:
            selected.append(row)
    endpoint_angles = [value for row in selected for value in row["normal_endpoint_jump_degrees"]]
    edge_angles = [row["normal_endpoint_jump_max_degrees"] for row in selected]
    _, _, _, arrays, indices = body(path)
    topology = boundary_measurement(arrays["POSITION"].astype(float) * scale_mm, indices, 0)
    worst = max(selected, key=lambda row: row["normal_endpoint_jump_max_degrees"]) if selected else None
    named_pairs = {}
    for pair in ((3028, 4634), (902, 4773)):
        rows = [row for row in measured["rows"] if {row["triangle_a"], row["triangle_b"]} == set(pair)]
        named_pairs[f"{pair[0]}/{pair[1]}"] = {"found": bool(rows), "measurement_only_not_geometry_selection": True,
            "edges": [_add_pad_locations(row, world, transform, scale_mm) for row in rows]}
    return {"path": str(path), "frame": "raw glTF body-local positions/normals; float64 normalization; no inventory affine in angle calculation",
            "theta_radians": theta_radians, "theta_degrees": theta_degrees,
            "selection": "exact-position geometric edge has two distinct triangle uses and oriented geometric dihedral strictly below theta",
            "mismatch_threshold_degrees": .01,
            "subtheta_edges": len(selected), "subtheta_endpoints": len(endpoint_angles),
            "endpoints_over_0p01_degrees": sum(value > .01 for value in endpoint_angles),
            "edges_with_max_over_0p01_degrees": sum(value > .01 for value in edge_angles),
            "endpoint_mismatch_degrees": _distribution(endpoint_angles),
            "edge_max_mismatch_degrees": _distribution(edge_angles),
            "exact_position_boundary_edges": topology["boundary_edges"],
            "exact_position_nonmanifold_edges": topology["nonmanifold_edges"],
            "nonmanifold_pair_rows_excluded": len(nonmanifold),
            "nonmanifold_pairs": [_add_pad_locations(row, world, transform, scale_mm) for row in nonmanifold],
            "maximum_edge_handle": _add_pad_locations(worst, world, transform, scale_mm) if worst else None,
            "all_edges_over_0p01_degrees": [_add_pad_locations(row, world, transform, scale_mm)
                                           for row in selected if row["normal_endpoint_jump_max_degrees"] > .01],
            "named_measurement_pairs": named_pairs,
            "rows": [_add_pad_locations(row, world, transform, scale_mm) for row in selected]}


def original_polygon_context(baseline, provenance, edge_rows, theta_radians):
    """Diagnostic comparison of original polygon and rendered-triangle domains."""
    from xbox_gamepad_physics.builders.shell_correction.normals_numpy import _polygon_normals, _arithmetic_basis
    _, _, _, arrays, indices = body(baseline)
    with np.load(provenance, allow_pickle=False) as archive:
        points = archive["polygon_corner_positions"].copy()
        offsets = archive["polygon_offsets"].copy()
        corners = archive["triangle_corner_to_polygon_corner"].copy()
    if not np.array_equal(points[corners], arrays["POSITION"][indices]):
        return {"available": False, "reason": "Provenance is not exactly bound to published triangle corners"}
    polygon_for_corner = np.repeat(np.arange(len(offsets) - 1), np.diff(offsets))
    polygon_for_triangle = polygon_for_corner[corners]
    geometric = _polygon_normals(_arithmetic_basis(points), offsets)
    rows = []
    for edge in edge_rows:
        first = polygon_for_triangle[edge["triangle_a"]]
        second = polygon_for_triangle[edge["triangle_b"]]
        if len(set(first)) != 1 or len(set(second)) != 1:
            rows.append({"triangle_a": edge["triangle_a"], "triangle_b": edge["triangle_b"],
                         "available": False, "reason": "Triangle corners do not share one original polygon"})
            continue
        first_polygon, second_polygon = int(first[0]), int(second[0])
        dihedral = float(_angle(geometric[first_polygon].astype(float), geometric[second_polygon].astype(float)))
        rows.append({"triangle_a": edge["triangle_a"], "triangle_b": edge["triangle_b"],
                     "available": True, "original_polygons": [first_polygon, second_polygon],
                     "original_polygon_Newell_dihedral_degrees": dihedral,
                     "raw_triangle_dihedral_degrees": edge["geometric_dihedral_degrees"],
                     "theta_degrees": float(np.degrees(theta_radians)),
                     "original_polygon_pair_at_or_above_theta": bool(dihedral >= np.degrees(theta_radians)),
                     "same_original_polygon": first_polygon == second_polygon})
    return {"available": True, "source": str(provenance),
            "definition": "Original provenance polygon Newell normals, normalized in float64 for the diagnostic angle; not an N2t input",
            "edge_context": rows}


def corner_change_report(baseline, candidate, inventory, scale_mm):
    _, _, _, before, first_indices = body(baseline)
    _, _, _, after, second_indices = body(candidate)
    if before["POSITION"][first_indices].tobytes() != after["POSITION"][second_indices].tobytes():
        raise ValueError("Corner-angle comparison requires the critical exact ordered-position gate")
    angles = _angle(before["NORMAL"][first_indices].astype(float), after["NORMAL"][second_indices].astype(float))
    world, transform = _pad_transform(inventory)
    positions = before["POSITION"][first_indices].astype(float)
    pad = (positions @ transform.T + world[:3, 3]) * scale_mm
    order = np.argsort(-angles.reshape(-1), kind="stable")
    largest, seen_positions = [], set()
    for flat_index in order:
        triangle, corner = np.unravel_index(int(flat_index), angles.shape)
        key = tuple(positions[triangle, corner])
        if key in seen_positions:
            continue
        seen_positions.add(key)
        largest.append({"triangle": int(triangle), "corner": int(corner), "angle_degrees": float(angles[triangle, corner]),
                        "position_pad_mm": pad[triangle, corner].tolist(),
                        "reference_normal": before["NORMAL"][first_indices[triangle, corner]].astype(float).tolist(),
                        "candidate_normal": after["NORMAL"][second_indices[triangle, corner]].astype(float).tolist()})
        if len(largest) == 20:
            break
    p99 = float(np.quantile(angles, .99))
    tail = angles >= p99
    tail_positions = pad[tail]
    octants = Counter(tuple(int(value >= 0) for value in point) for point in tail_positions)
    return {"all_indexed_corner_angles_degrees": _distribution(angles.reshape(-1)),
            "normalization": "float64 unit directions, raw glTF body-local basis",
            "largest_twenty_distinct_position_handles": largest,
            "empirical_p99_tail": {"definition": "corners with measured angle >= empirical p99; descriptive, not an adoption threshold",
                "p99_degrees": p99, "corners": int(tail.sum()),
                "minimum_pad_mm": tail_positions.min(axis=0).tolist(), "maximum_pad_mm": tail_positions.max(axis=0).tolist(),
                "pad_coordinate_sign_octants": {str(key): value for key, value in sorted(octants.items())}}}


class N2tMetricPolicyTests(unittest.TestCase):
    def test_raw_normal_unit_check_accepts_rounding_not_scaled_or_undefined_directions(self):
        direction = np.array([[1., 2., 3.]], dtype=float)
        direction /= np.linalg.norm(direction, axis=1, keepdims=True)
        rounded = direction.astype(np.float32)
        self.assertTrue(_normal_unit_values(rounded)["passed"])
        self.assertFalse(_normal_unit_values(rounded * np.float32(1.000001))["passed"])
        self.assertFalse(_normal_unit_values(np.zeros((1, 3), dtype=np.float32))["passed"])
        self.assertFalse(_normal_unit_values(np.array([[np.nan, 0., 1.]]))["passed"])


@unittest.skipUnless(os.environ.get("XGP_N2T_REPORT"), "XGP_N2T_REPORT not set; experimental N2t audit required")
class N2tAcceptance(unittest.TestCase):
    def test_candidate_geometry_bytes_topology_repeat_and_units(self):
        report = json.loads(Path(os.environ["XGP_N2T_REPORT"]).read_text())
        self.assertTrue(report["critical"]["passed"], report["critical"])
        self.assertTrue(report["theta_metadata_matches_published"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", action="store_true", required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--baseline-stats", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--repeat", type=Path, required=True)
    parser.add_argument("--candidate-metadata", type=Path, required=True)
    parser.add_argument("--inventory", type=Path, required=True)
    parser.add_argument("--kinematics", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--original-polygon-provenance", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    scale_mm = json.loads(args.kinematics.read_text())["visual"]["meters_per_native_unit"] * 1000
    theta = json.loads(args.baseline_stats.read_text())["shading_normals"]["angle_evidence"]["angle_radians"]
    metadata = json.loads(args.candidate_metadata.read_text())
    candidate_theta = metadata["angle_evidence"]["angle_radians"]
    critical = candidate_critical_gate(args.baseline, args.candidate, args.repeat, scale_mm)
    result = {"critical": critical, "theta_metadata_matches_published": candidate_theta == theta,
              "baseline_unit": normal_unit_report(args.baseline)}
    if critical["passed"] and candidate_theta == theta:
        result["edge_metrics"] = {name: subtheta_edge_report(path, args.inventory, scale_mm, theta, args.output)
                                   for name, path in (("N2w", args.baseline), ("N2t", args.candidate))}
        result["corner_changes"] = corner_change_report(args.baseline, args.candidate, args.inventory, scale_mm)
        if args.original_polygon_provenance:
            result["baseline_original_polygon_context"] = original_polygon_context(
                args.baseline, args.original_polygon_provenance,
                result["edge_metrics"]["N2w"]["all_edges_over_0p01_degrees"], theta)
    result["passed"] = critical["passed"] and candidate_theta == theta
    (args.output / "n2t-audit.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"], "critical": critical["passed"],
                      "theta_equal": candidate_theta == theta,
                      "metrics": {name: {key: value for key, value in data.items() if key in
                          ("subtheta_edges", "subtheta_endpoints", "endpoints_over_0p01_degrees", "edges_with_max_over_0p01_degrees", "endpoint_mismatch_degrees", "edge_max_mismatch_degrees")}
                          for name, data in result.get("edge_metrics", {}).items()}}))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    if "--audit" in os.sys.argv:
        main()
    else:
        unittest.main()
