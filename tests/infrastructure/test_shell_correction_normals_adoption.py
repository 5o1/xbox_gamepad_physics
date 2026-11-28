"""Final N2w adoption gates, executed only on the compute node.

The frozen reviewed N2w output is read only by these tests. Production normal
fields must be generated from inputs, never loaded from this test reference.
"""
from __future__ import annotations

import argparse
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
    """Require exact reviewed NORMAL corner bytes and unchanged ordered geometry."""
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
    result = {"rule": "final N2w adoption; no NORMAL tolerance or normalization",
              "paths": {"author": str(author), "baseline": str(baseline),
                        "validated_N2w": str(validated_n2w), "output": str(output)},
              "sha256": {"validated_N2w": hashlib.sha256(Path(validated_n2w).read_bytes()).hexdigest(),
                         "output": hashlib.sha256(Path(output).read_bytes()).hexdigest()},
              "ordered_non_normal_corner_attributes_identical": corner_identity,
              "non_normal_attribute_names_equal": names_equal,
              "ordered_NORMAL_corner_bytes_exact_validated_N2w": bool(normals_equal),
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
    result["passed"] = bool(names_equal and all(corner_identity.values()) and normals_equal
        and material_before == material_after and result["triangle_counts"] == [4858, 4858, 4858]
        and unique["unique_positions"] == 2509
        and all(control["boundary_edges"] == 160 and control["branched_boundary_vertices"] == 0
                for control in topology.values())
        and author_identity["json_identical_except_body_primitive_refs_and_appended"]
        and author_identity["bin_prefix_identical"]
        and len(author_identity["other_parts_byte_identical"]) == 15
        and all(author_identity["other_parts_byte_identical"].values()))
    return result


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
    def test_a_one_ulp_normal_change_is_rejected(self):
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
        changed_value = np.nextafter(attributes["NORMAL"][vertex, 0], np.float32(np.inf))
        changed = bytearray(binary)
        changed[offset:offset + 4] = changed_value.tobytes()
        with tempfile.TemporaryDirectory(prefix=".normal-ulp-negative-", dir=report_path.parent) as scratch:
            candidate = Path(scratch) / "one_ulp.glb"
            normal_checks.NormalFieldMathTests.write_fixture(candidate, document, changed)
            gate = adoption_invariants(Path(inputs["author"]), Path(inputs["baseline"]), reference,
                                       candidate, result["adoption"]["scale_mm_per_native_unit"])
        self.assertFalse(gate["passed"])
        self.assertFalse(gate["ordered_NORMAL_corner_bytes_exact_validated_N2w"])
        self.assertGreater(gate["NORMAL_unequal_corner_count"], 0)
        self.assertGreater(gate["NORMAL_max_component_difference_diagnostic_only"], 0)
        self.assertLess(gate["NORMAL_max_component_difference_diagnostic_only"], 1e-6)
        self.assertTrue(all(gate["ordered_non_normal_corner_attributes_identical"].values()))

    def test_reviewed_normals_and_geometry_are_exact(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        self.assertTrue(result["adoption"]["passed"], result["adoption"])
        self.assertTrue(result["adoption"]["ordered_NORMAL_corner_bytes_exact_validated_N2w"])
        self.assertTrue(all(result["adoption"]["ordered_non_normal_corner_attributes_identical"].values()))
        self.assertEqual(result["adoption"]["triangle_counts"], [4858, 4858, 4858])
        for control in result["adoption"]["boundary_controls"].values():
            self.assertEqual(control["boundary_edges"], 160)
            self.assertEqual(control["branched_boundary_vertices"], 0)

    def test_stl_exports_remain_byte_identical(self):
        result = json.loads(Path(os.environ["XGP_N2W_ADOPTION_REPORT"]).read_text())
        self.assertTrue(result["stl"]["passed"], result["stl"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", action="store_true", required=True)
    parser.add_argument("--author", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--validated-n2w", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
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
    result["adoption"]["scale_source"] = str(args.kinematics) + "#visual.meters_per_native_unit" if args.kinematics else "explicit --scale-mm"
    if args.stl_reference or args.stl_output:
        if not args.stl_reference or not args.stl_output:
            parser.error("Both --stl-reference and --stl-output are required for STL byte comparison")
        result["stl"] = fixture_stl_byte_identity(args.stl_reference, args.stl_output)
    result["passed"] = result["adoption"]["passed"] and result.get("stl", {"passed": True})["passed"]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"],
                      "ordered_NORMAL_corner_bytes_exact_validated_N2w": result["adoption"]["ordered_NORMAL_corner_bytes_exact_validated_N2w"],
                      "ordered_geometry": result["adoption"]["ordered_non_normal_corner_attributes_identical"],
                      "normal_max_difference": result["adoption"].get("NORMAL_max_component_difference_diagnostic_only"),
                      "stl_passed": result.get("stl", {}).get("passed")}))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    if "--audit" in os.sys.argv:
        main()
    else:
        unittest.main()
