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

import test_shell_correction_normals as normal_checks
from test_shell_correction_normals import body, unique_position_topology
from test_shell_correction_topology import boundary_measurement
from xbox_gamepad_physics.builders.shell_correction.verification import transplant_invariants


def adoption_invariants(author, baseline, validated_n2w, output, scale_mm):
    """C3-final-a: reviewed NORMAL within one float32 ULP; geometry stays exact."""
    baseline_doc, _, baseline_body, before, before_indices = body(baseline)
    validated_doc, _, _, reviewed, reviewed_indices = body(validated_n2w)
    output_doc, _, output_body, after, after_indices = body(output)
    same_corner_shape = before_indices.shape == after_indices.shape == reviewed_indices.shape
    other_keys = sorted(set(before) - {"NORMAL", "TANGENT"})
    names_equal = set(before) - {"NORMAL", "TANGENT"} == set(after) - {"NORMAL", "TANGENT"}
    corner_identity = {key: (same_corner_shape and key in after
                            and before[key][before_indices].tobytes() == after[key][after_indices].tobytes())
                       for key in other_keys}
    normals_equal = (same_corner_shape
                     and reviewed["NORMAL"][reviewed_indices].tobytes() == after["NORMAL"][after_indices].tobytes())
    reviewed_normals = reviewed["NORMAL"][reviewed_indices]
    output_normals = after["NORMAL"][after_indices]
    normal_components_finite = bool(np.isfinite(reviewed_normals).all() and np.isfinite(output_normals).all())
    distances = (float32_ulp_distance(reviewed_normals, output_normals)
                 if same_corner_shape and normal_components_finite else None)
    within_one_ulp = distances is not None and bool(np.all(distances <= 1))
    material_before = baseline_doc["meshes"][baseline_body]["primitives"][0].get("material")
    material_after = output_doc["meshes"][output_body]["primitives"][0].get("material")
    author_identity = transplant_invariants(author, output)
    # These glTF-local positions already use the same rigid body basis. Exact
    # topology is rotation/scale invariant; the metric weld uses the explicit
    # caller-supplied mm/native-unit scale, never a simulator default.
    positions_mm = after["POSITION"].astype(float) * scale_mm
    topology = {"exact": boundary_measurement(positions_mm, after_indices, 0),
                "1um": boundary_measurement(positions_mm, after_indices, .001)}
    unique = unique_position_topology(after["POSITION"], after_indices)
    result = {"rule": "C3-final-a: each NORMAL component <=1 float32 ULP; ordered geometry exact",
              "paths": {"author": str(author), "baseline": str(baseline),
                        "validated_N2w": str(validated_n2w), "output": str(output)},
              "sha256": {"validated_N2w": hashlib.sha256(Path(validated_n2w).read_bytes()).hexdigest(),
                         "output": hashlib.sha256(Path(output).read_bytes()).hexdigest()},
              "ordered_non_normal_corner_attributes_identical": corner_identity,
              "non_normal_attribute_names_equal": names_equal,
              "ordered_NORMAL_corner_bytes_exact_validated_N2w": bool(normals_equal),
              "ordered_NORMAL_components_within_one_float32_ULP": within_one_ulp,
              "NORMAL_components_finite": normal_components_finite,
              "NORMAL_ULP_policy": "ordered=0x80000000+sign*magnitude_bits; negative magnitudes reversed; +0/-0 map to the same zero; adjacent finite values distance1; no normalization",
              "NORMAL_max_component_ULP_distance": int(distances.max()) if distances is not None else None,
              "NORMAL_corners_with_nonzero_ULP": int(np.any(distances != 0, axis=2).sum()) if distances is not None else None,
              "NORMAL_max_angle_degrees": float(normal_checks._angle(reviewed_normals, output_normals).max())
                  if same_corner_shape and normal_components_finite else None,
              "triangle_counts": [len(before_indices), len(reviewed_indices), len(after_indices)],
              "body_vertex_records": [len(before["POSITION"]), len(reviewed["POSITION"]), len(after["POSITION"])],
              "material_reference_identical": material_before == material_after,
              "author_identity": author_identity, "unique_position_topology": unique,
              "boundary_controls": topology, "scale_mm_per_native_unit": scale_mm}
    if same_corner_shape:
        difference = np.abs(reviewed["NORMAL"][reviewed_indices].astype(float)
                            - after["NORMAL"][after_indices].astype(float))
        result["NORMAL_max_component_difference_diagnostic_only"] = float(difference.max())
        reviewed_bits = np.ascontiguousarray(reviewed["NORMAL"][reviewed_indices]).view(np.uint32)
        output_bits = np.ascontiguousarray(after["NORMAL"][after_indices]).view(np.uint32)
        result["NORMAL_unequal_corner_count"] = int(np.any(reviewed_bits != output_bits, axis=2).sum())
        result["NORMAL_numerically_unequal_corner_count"] = int(np.any(difference != 0, axis=2).sum())
    result["passed"] = bool(names_equal and all(corner_identity.values()) and within_one_ulp
        and material_before == material_after and result["triangle_counts"] == [4858, 4858, 4858]
        and unique["unique_positions"] == 2509
        and all(control["boundary_edges"] == 160 and control["branched_boundary_vertices"] == 0
                for control in topology.values())
        and author_identity["json_identical_except_body_primitive_refs_and_appended"]
        and author_identity["bin_prefix_identical"]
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
    def test_one_ulp_is_permitted_and_two_ulps_are_rejected(self):
        report_path = Path(os.environ["XGP_N2W_ADOPTION_REPORT"])
        result = json.loads(report_path.read_text())
        inputs = result["adoption"]["paths"]
        reference = Path(inputs["validated_N2w"])
        document, binary, body_index, attributes, indices = body(reference)
        accessor = document["accessors"][document["meshes"][body_index]["primitives"][0]["attributes"]["NORMAL"]]
        view = document["bufferViews"][accessor["bufferView"]]
        vertex = int(indices[0, 0])
        stride = view.get("byteStride", 12)
        offset = view.get("byteOffset", 0) + accessor.get("byteOffset", 0) + vertex * stride
        with tempfile.TemporaryDirectory(prefix=".normal-ulp-negative-", dir=report_path.parent) as scratch:
            value = attributes["NORMAL"][vertex, 0]
            for count in (1, 2):
                value = np.nextafter(value, np.float32(np.inf))
                changed = bytearray(binary)
                changed[offset:offset + 4] = value.tobytes()
                candidate = Path(scratch) / f"{count}_ulp.glb"
                normal_checks.NormalFieldMathTests.write_fixture(candidate, document, changed)
                gate = adoption_invariants(Path(inputs["author"]), Path(inputs["baseline"]), reference,
                                           candidate, result["adoption"]["scale_mm_per_native_unit"])
                with self.subTest(ulp_distance=count):
                    self.assertEqual(gate["passed"], count == 1)
                    self.assertFalse(gate["ordered_NORMAL_corner_bytes_exact_validated_N2w"])
                    self.assertEqual(gate["NORMAL_max_component_ULP_distance"], count)
                    self.assertGreater(gate["NORMAL_unequal_corner_count"], 0)
                    self.assertTrue(all(gate["ordered_non_normal_corner_attributes_identical"].values()))

    def test_reviewed_normals_within_one_ulp_and_geometry_exact(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        self.assertTrue(result["adoption"]["passed"], result["adoption"])
        self.assertTrue(result["adoption"]["ordered_NORMAL_components_within_one_float32_ULP"])
        self.assertTrue(all(result["adoption"]["ordered_non_normal_corner_attributes_identical"].values()))
        self.assertEqual(result["adoption"]["triangle_counts"], [4858, 4858, 4858])
        for control in result["adoption"]["boundary_controls"].values():
            self.assertEqual(control["boundary_edges"], 160)
            self.assertEqual(control["branched_boundary_vertices"], 0)

    def test_stl_exports_remain_byte_identical(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        self.assertTrue(result["stl"]["passed"], result["stl"])

    def test_two_production_outputs_are_byte_identical(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        self.assertTrue(result["production_repeat"]["passed"], result["production_repeat"])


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
    parser.add_argument("--baseline", type=Path, required=True)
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
                                               args.source, scale_mm)}
    result["production_repeat"] = production_repeat_identity(args.source, args.repeat_output)
    result["adoption"]["scale_source"] = str(args.kinematics) + "#visual.meters_per_native_unit" if args.kinematics else "explicit --scale-mm"
    if args.stl_reference or args.stl_output:
        if not args.stl_reference or not args.stl_output:
            parser.error("Both --stl-reference and --stl-output are required for STL byte comparison")
        result["stl"] = fixture_stl_byte_identity(args.stl_reference, args.stl_output)
    result["passed"] = (result["adoption"]["passed"] and result["production_repeat"]["passed"]
                        and result.get("stl", {"passed": True})["passed"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"],
                      "ordered_NORMAL_corner_bytes_exact_validated_N2w": result["adoption"]["ordered_NORMAL_corner_bytes_exact_validated_N2w"],
                      "normal_components_within_one_ULP": result["adoption"]["ordered_NORMAL_components_within_one_float32_ULP"],
                      "ordered_geometry": result["adoption"]["ordered_non_normal_corner_attributes_identical"],
                      "normal_max_difference": result["adoption"].get("NORMAL_max_component_difference_diagnostic_only"),
                      "normal_max_ULP": result["adoption"]["NORMAL_max_component_ULP_distance"],
                      "normal_max_angle_degrees": result["adoption"]["NORMAL_max_angle_degrees"],
                      "repeat_byte_identical": result["production_repeat"]["byte_identical"],
                      "stl_passed": result.get("stl", {}).get("passed")}))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    if "--audit" in os.sys.argv:
        main()
    else:
        unittest.main()
