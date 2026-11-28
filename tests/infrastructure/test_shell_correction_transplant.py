"""Transplant acceptance checks; execute on the compute node only.

Set XGP_SHELL_DRYRUN to the read-only dry-run correction directory to reproduce
its complete GLB. Set XGP_SHELL_OUTPUT to a stage output to check G1 as well.
"""
import json
import os
import hashlib
from collections import Counter
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np

from xbox_gamepad_physics.builders.shell_correction.glb import acc, primitive_arrays, read
from xbox_gamepad_physics.builders.shell_correction.transplant import transplant
from xbox_gamepad_physics.builders.shell_correction.verification import (
    tangent_check, transplant_invariants,
)

def compare_body(reference, candidate):
    """Report ordered differences and exact oriented triangle equivalence.

    A vertex record includes every primitive attribute together. Canonical
    triangle keys allow cyclic rotation but retain winding and multiplicity.
    No rounding or distance tolerance is used for the semantic comparison.
    """
    arrays = []
    for path in (reference, candidate):
        J, B = read(path)
        mesh = next(m for m in J["meshes"] if m["name"].startswith("Controller Body"))
        arrays.append(primitive_arrays(J, B, mesh["primitives"][0]))
    (ra, ri), (ca, ci) = arrays
    metrics = {}
    for key in sorted(set(ra) | set(ca)):
        if key not in ra or key not in ca or ra[key].shape != ca[key].shape:
            metrics[key] = {"same_shape": False, "max_abs_dev": None, "byte_identical": False}
        else:
            metrics[key] = {"same_shape": True,
                            "max_abs_dev": float(np.abs(ra[key] - ca[key]).max()),
                            "byte_identical": ra[key].tobytes() == ca[key].tobytes()}
    metrics["indices"] = {"same_shape": ri.shape == ci.shape,
                           "max_abs_dev": (int(np.abs(ri.astype(np.int64) - ci.astype(np.int64)).max())
                                           if ri.shape == ci.shape else None),
                           "byte_identical": ri.tobytes() == ci.tobytes()}
    semantic = {"attribute_names_equal": ra.keys() == ca.keys()}
    compatible = (semantic["attribute_names_equal"]
                  and all(ra[key].shape[1:] == ca[key].shape[1:] for key in ra))
    if compatible:
        keys = sorted(ra)
        reference_records = np.concatenate([ra[key] for key in keys], axis=1)
        candidate_records = np.concatenate([ca[key] for key in keys], axis=1)
        _, ids = np.unique(np.concatenate([reference_records, candidate_records]),
                           axis=0, return_inverse=True)
        reference_ids = ids[:len(reference_records)]
        candidate_ids = ids[len(reference_records):]

        def oriented_triangles(indices, vertex_ids):
            result = Counter()
            for triangle in vertex_ids[indices.reshape(-1, 3)]:
                value = tuple(map(int, triangle))
                result[min(value, value[1:] + value[:1], value[2:] + value[:2])] += 1
            return result

        reference_triangles = oriented_triangles(ri, reference_ids)
        candidate_triangles = oriented_triangles(ci, candidate_ids)
        records_equal = Counter(reference_ids) == Counter(candidate_ids)
        unique = (len(set(reference_ids)) == len(reference_ids)
                  and len(set(candidate_ids)) == len(candidate_ids))
        semantic.update({
            "vertex_counts": [len(reference_records), len(candidate_records)],
            "triangle_counts": [len(ri) // 3, len(ci) // 3],
            "vertex_record_multiset_equal": records_equal,
            "unique_vertex_records": unique,
            "exact_oriented_attribute_triangle_multiset_equal": reference_triangles == candidate_triangles,
            "oriented_attribute_triangles_missing": sum((reference_triangles - candidate_triangles).values()),
            "oriented_attribute_triangles_added": sum((candidate_triangles - reference_triangles).values()),
            "max_attribute_deviation_after_exact_record_matching": 0.0 if records_equal else None,
        })
        if unique and records_equal:
            reference_index = {int(value): index for index, value in enumerate(reference_ids)}
            candidate_to_reference = np.array([reference_index[int(value)] for value in candidate_ids])
            remapped = candidate_to_reference[ci]
            semantic["candidate_to_reference_vertex_mapping"] = candidate_to_reference.tolist()
            semantic["bijective_vertex_mapping"] = len(set(candidate_to_reference)) == len(reference_ids)
            semantic["oriented_index_topology_equal_after_vertex_mapping"] = (
                oriented_triangles(ri, np.arange(len(reference_ids)))
                == oriented_triangles(remapped, np.arange(len(reference_ids))))
        else:
            semantic["candidate_to_reference_vertex_mapping"] = None
            semantic["bijective_vertex_mapping"] = None
            semantic["oriented_index_topology_equal_after_vertex_mapping"] = None
    return {"body_arrays": metrics, "semantic": semantic,
            "whole_file_byte_identical": Path(reference).read_bytes() == Path(candidate).read_bytes(),
            "sha256": {"reference": hashlib.sha256(Path(reference).read_bytes()).hexdigest(),
                       "candidate": hashlib.sha256(Path(candidate).read_bytes()).hexdigest()}}



def synthetic_glb(path, offset=0.0, include_other=False, permutation=None, reverse_winding=False):
    """Use an interleaved position accessor to exercise the author input layout."""
    positions = np.array([[0, 0, 0, 77], [1, 0, 0, 77], [0, 1, 0, 77]], dtype=np.float32)
    positions[:, 2] += offset
    values = {"POSITION": positions,
              "NORMAL": np.array([[0, 0, 1]] * 3, dtype=np.float32),
              "TANGENT": np.array([[1, 0, 0, -1]] * 3, dtype=np.float32),
              "TEXCOORD_0": np.array([[0, 0], [1, 0], [0, 1]], dtype=np.float32)}
    if permutation is not None:
        values = {key: value[permutation] for key, value in values.items()}
    J = {"asset": {"version": "2.0"}, "buffers": [{"byteLength": 0}],
         "bufferViews": [], "accessors": [], "meshes": []}
    B = bytearray()
    attributes = {}
    for key, value in values.items():
        offset_bytes = len(B)
        B.extend(value.tobytes())
        view = {"buffer": 0, "byteOffset": offset_bytes, "byteLength": value.nbytes}
        if key == "POSITION":
            view["byteStride"] = 16
        J["bufferViews"].append(view)
        J["accessors"].append({"bufferView": len(J["bufferViews"]) - 1,
                               "componentType": 5126, "count": 3,
                               "type": "VEC3" if key == "POSITION" else {2: "VEC2", 3: "VEC3", 4: "VEC4"}[value.shape[1]]})
        attributes[key] = len(J["accessors"]) - 1
    indices = np.array([0, 1, 2], dtype=np.uint32)
    if permutation is not None:
        indices = np.argsort(permutation)[indices].astype(np.uint32)
        indices = np.roll(indices, 1)
    if reverse_winding:
        indices = indices[[0, 2, 1]]
    J["bufferViews"].append({"buffer": 0, "byteOffset": len(B), "byteLength": indices.nbytes})
    B.extend(indices.tobytes())
    J["accessors"].append({"bufferView": len(J["bufferViews"]) - 1,
                           "componentType": 5125, "count": 3, "type": "SCALAR"})
    primitive = {"attributes": attributes, "indices": len(J["accessors"]) - 1, "material": 0}
    J["meshes"].append({"name": "Controller Body_synthetic", "primitives": [primitive]})
    if include_other:
        J["meshes"].append({"name": "Unchanged part", "primitives": [primitive.copy()]})
    J["buffers"][0]["byteLength"] = len(B)
    js = json.dumps(J, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    Path(path).write_bytes(struct.pack("<III", 0x46546C67, 2, 28 + len(js) + len(B))
                           + struct.pack("<II", len(js), 0x4E4F534A) + js
                           + struct.pack("<II", len(B), 0x004E4942) + B)


class TransplantBoundaryTests(unittest.TestCase):
    def test_semantic_comparison_allows_reordering_but_preserves_winding(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            reference, reordered, reversed_mesh = (root / name for name in ("r.glb", "c.glb", "bad.glb"))
            synthetic_glb(reference)
            synthetic_glb(reordered, permutation=[2, 0, 1])
            synthetic_glb(reversed_mesh, permutation=[2, 0, 1], reverse_winding=True)
            report = compare_body(reference, reordered)
            self.assertFalse(report["whole_file_byte_identical"])
            self.assertGreater(report["body_arrays"]["POSITION"]["max_abs_dev"], 0)
            semantic = report["semantic"]
            self.assertTrue(semantic["vertex_record_multiset_equal"])
            self.assertTrue(semantic["bijective_vertex_mapping"])
            self.assertTrue(semantic["exact_oriented_attribute_triangle_multiset_equal"])
            self.assertTrue(semantic["oriented_index_topology_equal_after_vertex_mapping"])
            bad = compare_body(reference, reversed_mesh)["semantic"]
            self.assertTrue(bad["vertex_record_multiset_equal"])
            self.assertFalse(bad["exact_oriented_attribute_triangle_multiset_equal"])
            self.assertFalse(bad["oriented_index_topology_equal_after_vertex_mapping"])

    def test_only_body_replaced_and_tangent_sign_adapted(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            author, body, roundtrip, output = (root / name for name in ("a.glb", "b.glb", "r.glb", "out.glb"))
            synthetic_glb(author, include_other=True)
            synthetic_glb(body, offset=0.25)
            synthetic_glb(roundtrip)
            report = transplant(author, body, roundtrip, output)
            self.assertTrue(report["json_identical_except_body_primitive_refs_and_appended"])
            self.assertTrue(report["bin_prefix_identical"])
            self.assertEqual(report["other_parts_byte_identical"], {"Unchanged part": True})
            J, B = read(output)
            primitive = J["meshes"][0]["primitives"][0]
            np.testing.assert_array_equal(acc(J, B, primitive["attributes"]["POSITION"])[:, 2], [0.25] * 3)
            np.testing.assert_array_equal(acc(J, B, primitive["attributes"]["TANGENT"])[:, 3], [1] * 3)
            self.assertEqual(tangent_check(output)[0]["fraction_along_positive_dP_dv"], 1.0)
            # The input stride padding must remain untouched in the BIN prefix.
            JA, BA = read(author)
            self.assertEqual(B[:len(BA)], BA)
            np.testing.assert_array_equal(acc(JA, BA, 0)[:, 2], [0] * 3)


@unittest.skipUnless(os.environ.get("XGP_SHELL_DRYRUN"), "XGP_SHELL_DRYRUN not set; frozen node assets required")
class FrozenTransplantTests(unittest.TestCase):
    def test_dryrun_transplant_is_byte_identical(self):
        root = Path(os.environ["XGP_SHELL_DRYRUN"])
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "corrected.glb"
            transplant(root / "author_upstream.glb", root / "body_corrected.glb",
                       root / "body_upstream_roundtrip.glb", output)
            self.assertEqual(output.read_bytes(),
                             (root / "xbox_one_s_controllergamepad_animated.corrected.glb").read_bytes())

    @unittest.skipUnless(os.environ.get("XGP_SHELL_OUTPUT"), "XGP_SHELL_OUTPUT not set; stage output required")
    def test_stage_g1_arrays_and_transplant(self):
        root = Path(os.environ["XGP_SHELL_DRYRUN"])
        output = Path(os.environ["XGP_SHELL_OUTPUT"])
        if output.is_dir():
            output = output / "xbox_one_s_controllergamepad_animated.corrected.glb"
        report = compare_body(root / "xbox_one_s_controllergamepad_animated.corrected.glb", output)
        semantic = report["semantic"]
        self.assertTrue(semantic["attribute_names_equal"])
        self.assertEqual(semantic["vertex_counts"][0], semantic["vertex_counts"][1])
        self.assertEqual(semantic["triangle_counts"], [4858, 4858])
        self.assertTrue(semantic["vertex_record_multiset_equal"])
        self.assertTrue(semantic["exact_oriented_attribute_triangle_multiset_equal"])
        self.assertLessEqual(semantic["max_attribute_deviation_after_exact_record_matching"], 1e-7)
        if semantic["unique_vertex_records"]:
            self.assertTrue(semantic["bijective_vertex_mapping"])
            self.assertTrue(semantic["oriented_index_topology_equal_after_vertex_mapping"])
        invariant = transplant_invariants(root / "author_upstream.glb", output)
        self.assertTrue(invariant["bin_prefix_identical"])
        self.assertTrue(invariant["json_identical_except_body_primitive_refs_and_appended"])
        self.assertEqual(len(invariant["other_parts_byte_identical"]), 15)
        self.assertTrue(all(invariant["other_parts_byte_identical"].values()))
if __name__ == "__main__":
    unittest.main()
