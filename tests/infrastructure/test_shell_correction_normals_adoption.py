"""Final N2w adoption gates, executed only on the compute node.

The frozen reviewed N2w output is read only by these tests. Production normal
fields must be generated from inputs, never loaded from this test reference.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np

try:
    from . import test_shell_correction_normals as normal_checks
except ImportError:
    import test_shell_correction_normals as normal_checks
try:
    from .test_shell_correction_normals import body, unique_position_topology
except ImportError:
    from test_shell_correction_normals import body, unique_position_topology
try:
    from .test_shell_correction_topology import boundary_measurement
except ImportError:
    from test_shell_correction_topology import boundary_measurement
from xbox_gamepad_physics.builders.shell_correction.verification import transplant_invariants


def match_position_triangles(reference_positions, reference_indices, output_positions, output_indices,
                             scale_mm, tolerance_mm=1e-4):
    """Unique, oriented position matching; no UV/normal selection or producer sort."""
    from scipy.spatial import cKDTree
    reference = np.asarray(reference_positions, dtype=float)[reference_indices] * scale_mm
    output = np.asarray(output_positions, dtype=float)[output_indices] * scale_mm
    tree = cKDTree(output.mean(axis=1))
    matches, missing, ambiguous = [], [], []
    uses = defaultdict(list)
    for source_index, triangle in enumerate(reference):
        options = []
        for target_index in tree.query_ball_point(triangle.mean(axis=0), tolerance_mm):
            for shift in range(3):
                target = np.roll(output[target_index], -shift, axis=0)
                distances = np.linalg.norm(target - triangle, axis=1)
                if float(distances.max()) <= tolerance_mm:
                    options.append((int(target_index), shift, distances))
        if not options:
            missing.append(source_index)
        elif len(options) != 1:
            ambiguous.append({"reference_triangle": source_index,
                              "choices": [{"output_triangle": row[0], "cyclic_shift": row[1],
                                           "maximum_vertex_distance_mm": float(row[2].max())} for row in options]})
        else:
            target_index, shift, distances = options[0]
            uses[target_index].append(source_index)
            matches.append({"reference_triangle": source_index, "output_triangle": target_index,
                            "cyclic_shift": shift, "vertex_distances_mm": distances.tolist()})
    duplicate_uses = {str(index): source for index, source in uses.items() if len(source) != 1}
    unused = sorted(set(range(len(output))) - set(uses))
    distances = [distance for row in matches for distance in row["vertex_distances_mm"]]
    return {"method": "KD-tree centroid neighborhood, all three cyclic winding-preserving alignments, unique geometric choice and unique target use",
            "position_tolerance_mm": tolerance_mm, "reference_triangles": len(reference),
            "output_triangles": len(output), "matched_triangles": len(matches),
            "unmatched_reference": missing, "ambiguous_reference": ambiguous,
            "duplicate_target_uses": duplicate_uses, "unused_output": unused,
            "maximum_vertex_distance_mm": max(distances, default=None),
            "one_to_one": not missing and not ambiguous and not duplicate_uses and not unused and len(reference) == len(output),
            "matches": matches}


def normal_angle_measurement(reference_normals, output_normals, tolerance_degrees=1e-4):
    """Angular acceptance only; ULP/raw differences remain diagnostic metadata."""
    reference, output = np.asarray(reference_normals), np.asarray(output_normals)
    valid = (reference.shape == output.shape and np.isfinite(reference).all() and np.isfinite(output).all()
             and np.all(np.linalg.norm(reference.astype(float), axis=-1) > 0)
             and np.all(np.linalg.norm(output.astype(float), axis=-1) > 0))
    if not valid:
        return {"passed": False, "valid_directions": False, "angle_tolerance_degrees": tolerance_degrees,
                "maximum_angle_degrees": None, "corners_over_tolerance": None}
    angles = normal_checks._angle(reference, output)
    ulp = float32_ulp_distance(reference, output)
    absolute = np.abs(reference.astype(float) - output.astype(float))
    bits_a, bits_b = np.ascontiguousarray(reference).view(np.uint32), np.ascontiguousarray(output).view(np.uint32)
    return {"passed": bool(np.all(angles <= tolerance_degrees)), "valid_directions": True,
            "angle_tolerance_degrees": tolerance_degrees, "maximum_angle_degrees": float(angles.max()),
            "corners_over_tolerance": int((angles > tolerance_degrees).sum()),
            "different_raw_corner_count": int(np.any(bits_a != bits_b, axis=-1).sum()),
            "different_numeric_corner_count": int(np.any(absolute != 0, axis=-1).sum()),
            "maximum_absolute_component_difference": float(absolute.max()),
            "maximum_component_ULP_diagnostic_only": int(ulp.max()),
            "raw_corner_bytes_identical": reference.tobytes() == output.tobytes()}


def adoption_invariants(author, baseline, validated_n2w, output, scale_mm, historical_d7):
    """C3-final-2: exact pre/post geometry; angle-bound review; d7 shape budget."""
    try:
        from .test_shell_correction_serialization import postprocess_serialization_identity
    except ImportError:
        from test_shell_correction_serialization import postprocess_serialization_identity
    baseline_doc, _, baseline_body, before, before_indices = body(baseline)
    _, _, _, reviewed, reviewed_indices = body(validated_n2w)
    output_doc, _, output_body, after, after_indices = body(output)
    _, _, _, historical, historical_indices = body(historical_d7)
    same_corner_shape = before_indices.shape == after_indices.shape
    keys = sorted(set(before) - {"NORMAL", "TANGENT"})
    names_equal = set(before) - {"NORMAL", "TANGENT"} == set(after) - {"NORMAL", "TANGENT"}
    corner_identity = {key: (same_corner_shape and key in after
                            and before[key][before_indices].tobytes() == after[key][after_indices].tobytes()) for key in keys}
    material_before = baseline_doc["meshes"][baseline_body]["primitives"][0].get("material")
    material_after = output_doc["meshes"][output_body]["primitives"][0].get("material")
    serialization = postprocess_serialization_identity(baseline, output)
    author_identity = transplant_invariants(author, output)
    positions_mm = after["POSITION"].astype(float) * scale_mm
    topology = {"exact": boundary_measurement(positions_mm, after_indices, 0),
                "1um": boundary_measurement(positions_mm, after_indices, .001)}
    unique = unique_position_topology(after["POSITION"], after_indices)
    d7_match = match_position_triangles(historical["POSITION"], historical_indices,
                                       after["POSITION"], after_indices, scale_mm)
    review_match = match_position_triangles(reviewed["POSITION"], reviewed_indices,
                                           after["POSITION"], after_indices, scale_mm)
    uv_difference, uv_unequal_corners = [], 0
    for row in d7_match["matches"]:
        old = historical["TEXCOORD_0"][historical_indices[row["reference_triangle"]]]
        new = after["TEXCOORD_0"][np.roll(after_indices[row["output_triangle"]], -row["cyclic_shift"])]
        uv_difference.append(float(np.abs(old.astype(float) - new.astype(float)).max()))
        uv_unequal_corners += int(np.any(old != new, axis=1).sum())
    old_normals, new_normals = [], []
    for row in review_match["matches"]:
        old_normals.append(reviewed["NORMAL"][reviewed_indices[row["reference_triangle"]]])
        new_normals.append(after["NORMAL"][np.roll(after_indices[row["output_triangle"]], -row["cyclic_shift"])])
    angle = (normal_angle_measurement(np.asarray(old_normals), np.asarray(new_normals))
             if review_match["one_to_one"] else {"passed": False, "reason": "Reviewed N2w geometry correspondence is unavailable or ambiguous"})
    if review_match["one_to_one"]:
        reference_values, output_values = np.asarray(old_normals), np.asarray(new_normals)
        ulps = float32_ulp_distance(reference_values, output_values)
        pair_index, corner, component = np.unravel_index(int(ulps.argmax()), ulps.shape)
        pair = review_match["matches"][int(pair_index)]
        reference_value = reference_values[pair_index, corner, component]
        output_value = output_values[pair_index, corner, component]
        point = reviewed["POSITION"][reviewed_indices[pair["reference_triangle"], corner]]
        angle["maximum_ULP_component_handle_diagnostic_only"] = {
            "reviewed_triangle": pair["reference_triangle"], "output_triangle": pair["output_triangle"],
            "output_cyclic_shift": pair["cyclic_shift"], "matched_corner": int(corner),
            "component": ("X", "Y", "Z")[component], "reference_value": float(reference_value),
            "output_value": float(output_value), "reference_float32_bits": f"{int(reference_value.view(np.uint32)):08x}",
            "output_float32_bits": f"{int(output_value.view(np.uint32)):08x}",
            "ULP_distance": int(ulps.max()), "opposite_sign_bits": bool(np.signbit(reference_value) != np.signbit(output_value)),
            "absolute_component_difference": float(abs(float(reference_value) - float(output_value))),
            "reference_normal": reference_values[pair_index, corner].astype(float).tolist(),
            "output_normal": output_values[pair_index, corner].astype(float).tolist(),
            "corner_angle_degrees": float(normal_checks._angle(reference_values[pair_index, corner], output_values[pair_index, corner])),
            "reference_position_native": point.astype(float).tolist(),
            "position_units": "raw glTF body-local native units"}
    result = {"rule": "C3-final-2: exact pre/post ordered geometry and protected bytes; <=1e-4mm historical shape budget; <=1e-4degree reviewed NORMAL angle",
              "paths": {"author": str(author), "baseline": str(baseline), "validated_N2w": str(validated_n2w),
                        "output": str(output), "historical_d7": str(historical_d7)},
              "sha256": {"validated_N2w": hashlib.sha256(Path(validated_n2w).read_bytes()).hexdigest(),
                         "output": hashlib.sha256(Path(output).read_bytes()).hexdigest()},
              "ordered_non_normal_corner_attributes_identical": corner_identity,
              "non_normal_attribute_names_equal": names_equal, "material_reference_identical": material_before == material_after,
              "pre_post_serialization": serialization, "author_identity": author_identity,
              "triangle_counts": [len(before_indices), len(reviewed_indices), len(after_indices)],
              "body_vertex_records": [len(before["POSITION"]), len(reviewed["POSITION"]), len(after["POSITION"])],
              "unique_position_topology": unique, "boundary_controls": topology,
              "historical_d7_geometry_match": d7_match, "reviewed_N2w_geometry_match": review_match,
              "historical_UV_delta_measured_not_gated": {"maximum_component_difference": max(uv_difference, default=None),
                                                        "different_corner_count": uv_unequal_corners},
              "NORMAL_angle": angle, "scale_mm_per_native_unit": scale_mm}
    result["passed"] = bool(names_equal and all(corner_identity.values()) and material_before == material_after
        and serialization["passed"] and d7_match["one_to_one"] and review_match["one_to_one"] and angle["passed"]
        and result["triangle_counts"] == [4858, 4858, 4858] and unique["unique_positions"] == 2509
        and all(control["boundary_edges"] == 160 and control["branched_boundary_vertices"] == 0 for control in topology.values())
        and author_identity["json_identical_except_body_primitive_refs_and_appended"]
        and len(author_identity["other_parts_byte_identical"]) == 15
        and all(author_identity["other_parts_byte_identical"].values()))
    return result


def float32_ulp_distance(first, second):
    """Monotonic finite-float ordering with the two signed zeros identified.

    Negative magnitude bits run backwards below 0x80000000; positive bits run
    forwards above it. Thus -min-subnormal -> zero -> +min-subnormal are two
    successive ULP steps. NaN/infinity validity is checked by the calling gate.
    """
    def ordered(values):
        bits = np.ascontiguousarray(values, dtype=np.float32).view(np.uint32)
        magnitude = (bits & np.uint32(0x7fffffff)).astype(np.int64)
        negative = (bits & np.uint32(0x80000000)) != 0
        return np.int64(0x80000000) + np.where(negative, -magnitude, magnitude)
    return np.abs(ordered(first) - ordered(second))


def production_repeat_identity(first, second):
    """Byte comparison of separate outputs; caller records independent run commands."""
    first, second = Path(first), Path(second)
    first_bytes, second_bytes = first.read_bytes(), second.read_bytes()
    distinct = first.resolve() != second.resolve()
    return {"first": str(first), "second": str(second), "distinct_output_paths": distinct,
            "first_size": len(first_bytes), "second_size": len(second_bytes),
            "first_sha256": hashlib.sha256(first_bytes).hexdigest(),
            "second_sha256": hashlib.sha256(second_bytes).hexdigest(),
            "byte_identical": first_bytes == second_bytes,
            "passed": distinct and first_bytes == second_bytes,
            "provenance_limit": "Independent producer invocations are established by their recorded commands/logs, not inferred from equal bytes."}


def unordered_geometry_diagnostic(baseline, validated_n2w, output):
    """Diagnostic only: exact-position triangle matching never relaxes the gate."""
    _, _, _, before, reference_indices = body(baseline)
    _, _, _, reviewed, reviewed_indices = body(validated_n2w)
    _, _, _, after, output_indices = body(output)

    def key(points):
        return min(tuple(np.roll(points, -shift, axis=0).reshape(-1)) for shift in range(3))

    candidates = defaultdict(list)
    for index, triangle in enumerate(output_indices):
        candidates[key(after["POSITION"][triangle])].append(index)
    available = set(range(len(output_indices)))
    pairs, missing = [], []
    maximum = {"POSITION": 0., "TEXCOORD_0": 0., "NORMAL": 0.}
    position_bytes = uv_bytes = True
    max_ulp, max_angle, changed_corners = 0, 0., 0
    uv_max_ulp = uv_changed_corners = normal_over_one_corners = normal_over_one_components = 0
    worst_absolute = worst_ulp = None
    attribute_handles = []
    for reference_index, triangle in enumerate(reference_indices):
        points = before["POSITION"][triangle]
        matches = []
        for candidate_index in candidates.get(key(points), []):
            if candidate_index not in available:
                continue
            for shift in range(3):
                aligned = np.roll(output_indices[candidate_index], -shift)
                if np.array_equal(points, after["POSITION"][aligned]):
                    matches.append((candidate_index, shift, aligned))
        if len(matches) != 1:
            missing.append({"baseline_triangle": reference_index, "matching_choices": len(matches)})
            continue
        candidate_index, shift, aligned = matches[0]
        available.remove(candidate_index)
        for name in ("POSITION", "TEXCOORD_0"):
            maximum[name] = max(maximum[name], float(np.abs(before[name][triangle].astype(float) - after[name][aligned].astype(float)).max()))
        position_bytes = position_bytes and points.tobytes() == after["POSITION"][aligned].tobytes()
        uv_bytes = uv_bytes and before["TEXCOORD_0"][triangle].tobytes() == after["TEXCOORD_0"][aligned].tobytes()
        uv_delta = float32_ulp_distance(before["TEXCOORD_0"][triangle], after["TEXCOORD_0"][aligned])
        uv_max_ulp = max(uv_max_ulp, int(uv_delta.max()))
        uv_changed_corners += int(np.any(uv_delta != 0, axis=1).sum())
        old_normal = reviewed["NORMAL"][reviewed_indices[reference_index]]
        new_normal = after["NORMAL"][aligned]
        delta = float32_ulp_distance(old_normal, new_normal)
        absolute = np.abs(old_normal.astype(float) - new_normal.astype(float))
        maximum["NORMAL"] = max(maximum["NORMAL"], float(absolute.max()))
        max_ulp = max(max_ulp, int(delta.max()))
        angles = normal_checks._angle(old_normal, new_normal)
        max_angle = max(max_angle, float(angles.max()))
        changed_corners += int(np.any(delta != 0, axis=1).sum())
        normal_over_one_corners += int(np.any(delta > 1, axis=1).sum())
        normal_over_one_components += int((delta > 1).sum())

        def location(corner, component):
            return {"baseline_triangle": reference_index, "candidate_triangle": candidate_index,
                    "candidate_cyclic_shift": shift, "matched_corner": int(corner), "component": int(component),
                    "reference_position_native": points[corner].astype(float).tolist(),
                    "position_units": "raw glTF body-local native units",
                    "reference_normal": old_normal[corner].astype(float).tolist(),
                    "candidate_normal": new_normal[corner].astype(float).tolist(),
                    "max_component_difference": float(absolute[corner, component]),
                    "component_ULP_distance": int(delta[corner, component]),
                    "corner_angle_degrees": float(angles[corner])}

        abs_corner, abs_component = np.unravel_index(int(absolute.argmax()), absolute.shape)
        ulp_corner, ulp_component = np.unravel_index(int(delta.argmax()), delta.shape)
        if worst_absolute is None or absolute.max() > worst_absolute["max_component_difference"]:
            worst_absolute = location(abs_corner, abs_component)
        if worst_ulp is None or delta.max() > worst_ulp["component_ULP_distance"]:
            worst_ulp = location(ulp_corner, ulp_component)
        if np.any(delta > 1) or np.any(uv_delta != 0):
            attribute_handles.append({"baseline_triangle": reference_index, "candidate_triangle": candidate_index,
                "candidate_cyclic_shift": shift, "positions_native": points.astype(float).tolist(),
                "NORMAL_component_ULP_distances": delta.tolist(), "NORMAL_absolute_differences": absolute.tolist(),
                "NORMAL_corner_angles_degrees": angles.tolist(), "UV_component_ULP_distances": uv_delta.tolist(),
                "reference_UV": before["TEXCOORD_0"][triangle].astype(float).tolist(),
                "candidate_UV": after["TEXCOORD_0"][aligned].astype(float).tolist()})
        pairs.append({"baseline_triangle": reference_index, "candidate_triangle": candidate_index,
                      "candidate_cyclic_shift": shift})
    return {"diagnostic_only_not_the_ordered_gate": True, "matched_triangles": len(pairs),
            "unmatched_baseline": missing, "unmatched_candidate": sorted(available),
            "triangles_at_different_array_indices": sum(row["baseline_triangle"] != row["candidate_triangle"] for row in pairs),
            "triangles_with_cyclic_corner_rotation": sum(row["candidate_cyclic_shift"] != 0 for row in pairs),
            "matched_POSITION_bytes_exact": position_bytes and not missing and not available,
            "matched_TEXCOORD_0_bytes_exact": uv_bytes and not missing and not available,
            "matched_max_component_difference": maximum, "matched_NORMAL_max_ULP": max_ulp,
            "matched_NORMAL_max_angle_degrees": max_angle,
            "matched_NORMAL_corners_nonzero_ULP": changed_corners,
            "matched_NORMAL_corners_over_one_ULP": normal_over_one_corners,
            "matched_NORMAL_components_over_one_ULP": normal_over_one_components,
            "matched_UV_max_ULP": uv_max_ulp, "matched_UV_corners_nonzero_ULP": uv_changed_corners,
            "worst_NORMAL_absolute_handle": worst_absolute, "worst_NORMAL_ULP_handle": worst_ulp,
            "attribute_difference_handles": attribute_handles,
            "permutations": [row for row in pairs if row["baseline_triangle"] != row["candidate_triangle"]
                              or row["candidate_cyclic_shift"] != 0]}


def fixture_stl_byte_identity(reference_dir, output_dir):
    result = {}
    for filename in ("controller_assembly.stl", "controller_shell.stl"):
        reference, output = Path(reference_dir) / filename, Path(output_dir) / filename
        reference_bytes, output_bytes = reference.read_bytes(), output.read_bytes()
        result[filename] = {"reference": str(reference), "output": str(output),
                            "byte_identical": reference_bytes == output_bytes,
                            "reference_size": len(reference_bytes), "output_size": len(output_bytes),
                            "reference_sha256": hashlib.sha256(reference_bytes).hexdigest(),
                            "output_sha256": hashlib.sha256(output_bytes).hexdigest()}
    return {"files": result, "passed": all(record["byte_identical"] for record in result.values())}


@unittest.skipUnless(os.environ.get("XGP_N2W_ADOPTION_REPORT"), "XGP_N2W_ADOPTION_REPORT not set; final adoption output required")
class N2wAdoptionAcceptance(unittest.TestCase):
    def test_angular_budget_accepts_small_and_rejects_large_normal_rotation(self):
        report_path = Path(os.environ["XGP_N2W_ADOPTION_REPORT"])
        result = json.loads(report_path.read_text())
        inputs = result["adoption"]["paths"]
        source = Path(inputs["output"])
        document, binary, body_index, attributes, indices = body(source)
        accessor = document["accessors"][document["meshes"][body_index]["primitives"][0]["attributes"]["NORMAL"]]
        view = document["bufferViews"][accessor["bufferView"]]
        vertex = int(indices[0, 0])
        offset = view.get("byteOffset", 0) + accessor.get("byteOffset", 0) + vertex * view.get("byteStride", 12)
        normal = attributes["NORMAL"][vertex].astype(float)
        normal /= np.linalg.norm(normal)
        axis = np.eye(3)[int(np.argmin(np.abs(normal)))]
        tangent = np.cross(normal, axis)
        tangent /= np.linalg.norm(tangent)
        with tempfile.TemporaryDirectory(prefix=".normal-angle-control-", dir=report_path.parent) as scratch:
            for degrees, expected in ((.5e-4, True), (2e-4, False)):
                angle = np.radians(degrees)
                value = (normal * np.cos(angle) + tangent * np.sin(angle)).astype(np.float32)
                changed = bytearray(binary)
                changed[offset:offset + 12] = value.tobytes()
                candidate = Path(scratch) / f"angle-{degrees}.glb"
                normal_checks.NormalFieldMathTests.write_fixture(candidate, document, changed)
                gate = adoption_invariants(Path(inputs["author"]), Path(inputs["baseline"]), Path(inputs["validated_N2w"]),
                                           candidate, result["adoption"]["scale_mm_per_native_unit"], Path(inputs["historical_d7"]))
                with self.subTest(rotation_degrees=degrees):
                    self.assertEqual(gate["passed"], expected, gate["NORMAL_angle"])
                    self.assertTrue(all(gate["ordered_non_normal_corner_attributes_identical"].values()))

    def test_reviewed_angle_pre_post_geometry_and_historical_shape_budget(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        gate = result["adoption"]
        self.assertTrue(gate["passed"], gate)
        self.assertTrue(gate["NORMAL_angle"]["passed"])
        self.assertLessEqual(gate["NORMAL_angle"]["maximum_angle_degrees"], 1e-4)
        self.assertTrue(all(gate["ordered_non_normal_corner_attributes_identical"].values()))
        self.assertTrue(gate["pre_post_serialization"]["passed"])
        self.assertTrue(gate["historical_d7_geometry_match"]["one_to_one"])
        self.assertLessEqual(gate["historical_d7_geometry_match"]["maximum_vertex_distance_mm"], 1e-4)
        self.assertEqual(gate["triangle_counts"], [4858, 4858, 4858])
        for control in gate["boundary_controls"].values():
            self.assertEqual(control["boundary_edges"], 160)
            self.assertEqual(control["branched_boundary_vertices"], 0)

    def test_two_pre_normal_and_two_final_outputs_are_byte_identical(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        self.assertTrue(result["pre_normal_repeat"]["passed"], result["pre_normal_repeat"])
        self.assertTrue(result["production_repeat"]["passed"], result["production_repeat"])


class GeometryMatchingPolicyTests(unittest.TestCase):
    def test_cyclic_winding_matches_and_reversal_does_not(self):
        points = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]])
        reference = np.array([[0, 1, 2]])
        moved = points.copy()
        moved[0, 0] += .5e-4
        match = match_position_triangles(points, reference, moved, np.array([[2, 0, 1]]), 1.)
        self.assertTrue(match["one_to_one"])
        self.assertLessEqual(match["maximum_vertex_distance_mm"], 1e-4)
        self.assertFalse(match_position_triangles(points, reference, moved, np.array([[0, 2, 1]]), 1.)["one_to_one"])

    def test_ambiguous_triangle_choices_are_reported_not_greedily_assigned(self):
        points = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]])
        match = match_position_triangles(points, np.array([[0, 1, 2]]), points, np.array([[0, 1, 2], [0, 1, 2]]), 1.)
        self.assertFalse(match["one_to_one"])
        self.assertEqual(len(match["ambiguous_reference"]), 1)

    def test_normal_angular_threshold_and_undefined_direction(self):
        normal = np.array([[0., 0., 1.]], dtype=np.float32)
        for degrees, expected in ((.5e-4, True), (2e-4, False)):
            angle = np.radians(degrees)
            rotated = np.array([[np.sin(angle), 0., np.cos(angle)]], dtype=np.float32)
            self.assertEqual(normal_angle_measurement(normal, rotated)["passed"], expected)
        self.assertFalse(normal_angle_measurement(normal, np.zeros((1, 3), dtype=np.float32))["passed"])


class Float32UlpPolicyTests(unittest.TestCase):
    def test_ordering_signed_zero_and_adjacent_finite_values(self):
        positive_min = np.nextafter(np.float32(0), np.float32(np.inf))
        negative_min = np.nextafter(np.float32(0), np.float32(-np.inf))
        self.assertEqual(float32_ulp_distance(np.float32(0), np.float32(-0.0)).item(), 0)
        self.assertEqual(float32_ulp_distance(negative_min, np.float32(0)).item(), 1)
        self.assertEqual(float32_ulp_distance(np.float32(0), positive_min).item(), 1)
        self.assertEqual(float32_ulp_distance(negative_min, positive_min).item(), 2)
        for value, direction in ((np.float32(1), np.float32(np.inf)),
                                  (np.float32(-1), np.float32(-np.inf))):
            following = np.nextafter(value, direction)
            self.assertEqual(float32_ulp_distance(value, following).item(), 1)

    def test_repeat_comparison_requires_distinct_paths_and_equal_bytes(self):
        with tempfile.TemporaryDirectory() as scratch:
            first, second = Path(scratch) / "first.glb", Path(scratch) / "second.glb"
            first.write_bytes(b"same bytes")
            second.write_bytes(first.read_bytes())
            self.assertTrue(production_repeat_identity(first, second)["passed"])
            self.assertFalse(production_repeat_identity(first, first)["passed"])
            second.write_bytes(b"one byte differs")
            self.assertFalse(production_repeat_identity(first, second)["passed"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", action="store_true", required=True)
    parser.add_argument("--author", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, required=True, help="deterministic pre-normal GLB")
    parser.add_argument("--repeat-baseline", type=Path, required=True)
    parser.add_argument("--historical-d7", type=Path, required=True)
    parser.add_argument("--validated-n2w", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--repeat-output", type=Path, required=True)
    scale = parser.add_mutually_exclusive_group(required=True)
    scale.add_argument("--scale-mm", type=float)
    scale.add_argument("--kinematics", type=Path)
    parser.add_argument("--stl-reference", type=Path)
    parser.add_argument("--stl-output", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    scale_mm = (json.loads(args.kinematics.read_text())["visual"]["meters_per_native_unit"] * 1000
                if args.kinematics else args.scale_mm)
    result = {"adoption": adoption_invariants(args.author, args.baseline, args.validated_n2w,
                                               args.source, scale_mm, args.historical_d7)}
    result["production_repeat"] = production_repeat_identity(args.source, args.repeat_output)
    result["pre_normal_repeat"] = production_repeat_identity(args.baseline, args.repeat_baseline)
    result["adoption"]["scale_source"] = str(args.kinematics) + "#visual.meters_per_native_unit" if args.kinematics else "explicit --scale-mm"
    if args.stl_reference or args.stl_output:
        if not args.stl_reference or not args.stl_output:
            parser.error("Both --stl-reference and --stl-output are required for STL byte comparison")
        result["stl"] = fixture_stl_byte_identity(args.stl_reference, args.stl_output)
    result["passed"] = (result["adoption"]["passed"] and result["production_repeat"]["passed"]
                        and result["pre_normal_repeat"]["passed"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"],
                      "normal_max_angle_degrees": result["adoption"]["NORMAL_angle"].get("maximum_angle_degrees"),
                      "normal_angle_passed": result["adoption"]["NORMAL_angle"]["passed"],
                      "ordered_pre_post_geometry": result["adoption"]["ordered_non_normal_corner_attributes_identical"],
                      "protected_old_BIN_bytes_exact": result["adoption"]["pre_post_serialization"]["BIN_protection"]["passed"],
                      "d7_max_position_difference_mm": result["adoption"]["historical_d7_geometry_match"]["maximum_vertex_distance_mm"],
                      "pre_repeat_byte_identical": result["pre_normal_repeat"]["byte_identical"],
                      "final_repeat_byte_identical": result["production_repeat"]["byte_identical"]}))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    if "--audit" in os.sys.argv:
        main()
    else:
        unittest.main()
