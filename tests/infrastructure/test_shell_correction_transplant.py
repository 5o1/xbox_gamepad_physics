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



def compare_body_c1(reference, candidate):
    """Apply Claude's C-1 ruling after matching oriented position triangles.

    UV area is half the absolute 2-D determinant, in UV units squared. A
    tangent corner is exempt only when its triangle is degenerate in BOTH
    files. Split accessor record counts and storage order are observations;
    indexed triangle winding and multiplicity must still match.
    """
    from collections import defaultdict
    from scipy.spatial import cKDTree

    attributes, indices = [], []
    for path in (reference, candidate):
        document, binary = read(path)
        body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
        att, ind = primitive_arrays(document, binary, body["primitives"][0])
        attributes.append(att)
        indices.append(ind.reshape(-1, 3))
    ra, ca = attributes
    ri, ci = indices
    rp, cp = ra["POSITION"][ri], ca["POSITION"][ci]

    def position_key(triangle):
        return min(tuple(np.roll(triangle, -shift, axis=0).reshape(-1)) for shift in range(3))

    by_position = defaultdict(list)
    for index, triangle in enumerate(cp):
        by_position[position_key(triangle)].append(index)
    tree = cKDTree(cp.mean(axis=1))
    available = set(range(len(cp)))
    correspondence, unmatched = [], []
    for reference_index, triangle in enumerate(rp):
        candidates = by_position.get(position_key(triangle), [])
        if not candidates:
            candidates = tree.query_ball_point(triangle.mean(axis=0), np.sqrt(3) * 1e-7)
        options = []
        for candidate_index in candidates:
            if candidate_index not in available:
                continue
            for shift in range(3):  # cyclic rotations preserve winding
                corners = np.roll(ci[candidate_index], -shift)
                position_error = float(np.abs(triangle - ca["POSITION"][corners]).max())
                if position_error <= 1e-7:
                    # Resolve coincident triangles using UVs/normals, never tangents.
                    other_error = max(float(np.abs(ra[key][ri[reference_index]] - ca[key][corners]).max())
                                      for key in ("TEXCOORD_0", "NORMAL"))
                    options.append((position_error, other_error, candidate_index, shift))
        if not options:
            unmatched.append(reference_index)
            continue
        _, _, candidate_index, shift = min(options)
        available.remove(candidate_index)
        correspondence.append((reference_index, candidate_index, shift))
    result = {"ruling": "C-1", "tolerances": {"position_normal_uv": 1e-7, "tangent_xyzw": 1e-6,
              "degenerate_uv_area": 1e-12, "uv_area_units": "UV units^2"},
              "vertex_counts": [len(ra["POSITION"]), len(ca["POSITION"])],
              "triangle_counts": [len(ri), len(ci)],
              "oriented_indices_match_after_matching": not unmatched and not available,
              "unmatched_reference_triangles": unmatched,
              "unmatched_candidate_triangles": sorted(available)}
    if unmatched or available:
        result["passed"] = False
        return result

    matched_indices = np.array([np.roll(ci[candidate_index], -shift)
                                for _, candidate_index, shift in correspondence])
    deltas = {key: np.abs(ra[key][ri].astype(np.float64) - ca[key][matched_indices].astype(np.float64))
              for key in ("POSITION", "NORMAL", "TEXCOORD_0", "TANGENT")}

    def uv_area(uv):
        uv = uv.astype(np.float64)
        a, b = uv[:, 1] - uv[:, 0], uv[:, 2] - uv[:, 0]
        return np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / 2

    reference_area = uv_area(ra["TEXCOORD_0"][ri])
    candidate_area = uv_area(ca["TEXCOORD_0"][matched_indices])
    reference_degenerate, candidate_degenerate = reference_area < 1e-12, candidate_area < 1e-12
    exempt = reference_degenerate & candidate_degenerate
    tangent_error = deltas["TANGENT"].max(axis=2)
    differing = np.argwhere(tangent_error > 1e-7)  # retains the original 25-corner diagnostic
    corners = []
    for triangle_index, corner_index in differing:
        _, candidate_index, shift = correspondence[triangle_index]
        corners.append({"reference_triangle": int(triangle_index), "reference_corner": int(corner_index),
                        "candidate_triangle": int(candidate_index), "candidate_corner": int((corner_index + shift) % 3),
                        "reference_uv_area": float(reference_area[triangle_index]),
                        "candidate_uv_area": float(candidate_area[triangle_index]),
                        "reference_degenerate_uv": bool(reference_degenerate[triangle_index]),
                        "candidate_degenerate_uv": bool(candidate_degenerate[triangle_index]),
                        "exempt": bool(exempt[triangle_index]),
                        "tangent_xyz_max_deviation": float(deltas["TANGENT"][triangle_index, corner_index, :3].max()),
                        "tangent_w_deviation": float(deltas["TANGENT"][triangle_index, corner_index, 3])})
    defined_error = deltas["TANGENT"][~exempt]
    maximum_defined = float(defined_error.max()) if defined_error.size else 0.0
    result.update({"attribute_max_deviation": {key: float(value.max()) for key, value in deltas.items()},
                   "degenerate_uv_triangles": {"reference": int(reference_degenerate.sum()),
                       "candidate": int(candidate_degenerate.sum()), "both": int(exempt.sum())},
                   "differing_corners_at_original_1e7": corners,
                   "differing_corner_count": len(corners),
                   "exempt_differing_corner_count": sum(corner["exempt"] for corner in corners),
                   "nondegenerate_tangent_max_deviation": maximum_defined,
                   "nondegenerate_tangent_xyz_max_deviation": float(defined_error[:, :, :3].max()) if defined_error.size else 0.0,
                   "nondegenerate_tangent_w_max_deviation": float(defined_error[:, :, 3].max()) if defined_error.size else 0.0,
                   "nondegenerate_corners_over_1e6": int((tangent_error[~exempt] > 1e-6).sum())})
    result["passed"] = (all(result["attribute_max_deviation"][key] <= 1e-7
                            for key in ("POSITION", "NORMAL", "TEXCOORD_0"))
                        and maximum_defined <= 1e-6)
    return result


def compare_body_c2(reference, candidate):
    """C-2 gates matched geometry only; all tangent differences are observations."""
    report = compare_body_c1(reference, candidate)
    report["ruling"] = "C-2"
    report["tangents_gated"] = False
    report["superseded_c1_passed"] = report["passed"]
    report["passed"] = (report["oriented_indices_match_after_matching"]
                        and all(report["attribute_max_deviation"][key] <= 1e-7
                                for key in ("POSITION", "NORMAL", "TEXCOORD_0")))
    corners = report.get("differing_corners_at_original_1e7", [])
    unique_triangles = {corner["reference_triangle"]: corner for corner in corners}
    distribution = {}
    for label in ("reference", "candidate"):
        areas = np.array([corner[f"{label}_uv_area"] for corner in unique_triangles.values()])
        distribution[label] = ({"triangle_count": len(areas), "units": "UV units^2",
            "minimum": float(areas.min()), "p25": float(np.quantile(areas, .25)),
            "median": float(np.median(areas)), "p75": float(np.quantile(areas, .75)),
            "maximum": float(areas.max()), "area_lt_1e12_count": int((areas < 1e-12).sum())}
            if len(areas) else {"triangle_count": 0, "units": "UV units^2"})
    report["tangent_report"] = {"difference_count_threshold": 1e-7,
        "differing_corner_count": len(corners), "differing_triangle_count": len(unique_triangles),
        "uv_area_distribution_unique_triangles": distribution,
        "max_xyz_difference": max((corner["tangent_xyz_max_deviation"] for corner in corners), default=0.0),
        "w_differs": any(corner["tangent_w_deviation"] != 0 for corner in corners),
        "w_differing_corner_count": sum(corner["tangent_w_deviation"] != 0 for corner in corners),
        "max_w_difference": max((corner["tangent_w_deviation"] for corner in corners), default=0.0)}
    return report


def classify_c2_regions(candidate, data, inventory, report):
    """Describe spatial membership; do not infer which operation caused a tangent.

    Use the evaluated frame-zero source world matrix and Blender's glTF Y-up
    to Z-up vertex conversion, then the exact scale recorded by the stage.
    Regions are the geometric envelopes in the historical UV-patch functions.
    These diagnostic labels are never used to alter or accept geometry.
    """
    document, binary = read(candidate)
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    attributes, indices = primitive_arrays(document, binary, body["primitives"][0])
    values = {key: entry["value"] for key, entry in
              json.loads((Path(data) / "parameters.json").read_text())["parameters"].items()}
    parts = json.loads(Path(inventory).read_text())["objects"]
    world = np.asarray(next(part["source_matrix_world"] for part in parts if part["name"] == "Controller Body"))
    yup_to_zup = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    scale = json.loads((Path(candidate).parent / "stats.json").read_text())["stage"]["scale_mm_per_native_unit"]
    pad = ((attributes["POSITION"] @ yup_to_zup.T) @ world[:3, :3].T + world[:3, 3]) * scale
    nx0, nx1, nz0, nz1 = values["PORT_NEW"]
    side, below, above, radius = values["PORT_LOOP"]

    def membership(point):
        x, y, z = point
        jack_distance = np.linalg.norm(np.array([x, z]) - values["JACK_C_NEW"])
        jack = y < -values["literal_L379_C49"] and jack_distance <= values["JACK_R_CUT"] + values["literal_L379_C33"]
        lx0, lx1, lz0, lz1 = nx0 - side, nx1 + side, nz0 - below, nz1 + above
        q = np.abs(np.array([x, z]) - [(lx0 + lx1) / 2, (lz0 + lz1) / 2]) - [(lx1 - lx0) / 2 - radius, (lz1 - lz0) / 2 - radius]
        port_sdf = np.linalg.norm(np.maximum(q, 0)) + min(max(q), 0) - radius
        port = y < -values["literal_L452_C89"] and port_sdf <= 0
        protected = (jack_distance < values["JACK_R_CUT"] - values["literal_L594_C91"]
            or (abs(x) < nx1 + max(values["PORT_SIDE_ORIG"]) * values["PORT_K"] + values["literal_L595_C63"]
                and z > nz0 - values["PORT_BELOW"][0] + values["literal_L595_C100"]))
        band = (abs(x) <= values["literal_L575_C45"] and y <= -values["literal_L641_C59"]
                and z <= values["BEND_POLY"][1][1] + values["literal_L642_C26"] and not protected)
        return {"band_flatten_envelope": bool(band), "port_frame_envelope": bool(port),
                "jack_ring_envelope": bool(jack)}

    corners = report["differing_corners_at_original_1e7"]
    for corner in corners:
        vertex = indices.reshape(-1, 3)[corner["candidate_triangle"], corner["candidate_corner"]]
        corner["pad_mm"] = pad[vertex].tolist()
        corner["regions"] = membership(pad[vertex])
    region_names = ("band_flatten_envelope", "port_frame_envelope", "jack_ring_envelope")
    report["tangent_report"]["spatial_region_counts_corners"] = {
        name: sum(corner["regions"][name] for corner in corners) for name in region_names}
    report["tangent_report"]["spatial_region_definition"] = (
        "Point membership in historical pad-mm geometric envelopes: band abs(x)<=x_max, y<=-12, "
        "z<=R+0.02 and outside protected jack/port zones; port rounded rectangle PORT_LOOP with y<-18; "
        "jack JACK_R_CUT circle with y<-18. Overlap permitted. Band envelope does not claim exact pre-flatten "
        "polygon/UV-island/curve-distance selection or causal attribution.")
    report["tangent_report"]["region_matrix_source"] = str(inventory) + "#Controller Body.source_matrix_world"
    report["tangent_report"]["region_scale_mm_per_native_unit"] = scale
    return report


def synthetic_glb(path, offset=0.0, include_other=False, permutation=None, reverse_winding=False,
                  degenerate_uv=False, tangent_w=-1):
    """Use an interleaved position accessor to exercise the author input layout."""
    positions = np.array([[0, 0, 0, 77], [1, 0, 0, 77], [0, 1, 0, 77]], dtype=np.float32)
    positions[:, 2] += offset
    values = {"POSITION": positions,
              "NORMAL": np.array([[0, 0, 1]] * 3, dtype=np.float32),
              "TANGENT": np.array([[1, 0, 0, tangent_w]] * 3, dtype=np.float32),
              "TEXCOORD_0": np.array([[0, 0], [1, 0], [0, 1]], dtype=np.float32)}
    if degenerate_uv:
        values["TEXCOORD_0"][:, 1] = 0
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
    def test_c2_reports_tangents_and_still_gates_geometry_and_winding(self):
        with tempfile.TemporaryDirectory() as directory:
            reference, candidate = Path(directory) / "a.glb", Path(directory) / "b.glb"
            synthetic_glb(reference)
            synthetic_glb(candidate, tangent_w=1, permutation=[2, 0, 1])
            report = compare_body_c2(reference, candidate)
            self.assertTrue(report["passed"])
            self.assertFalse(report["tangents_gated"])
            self.assertEqual(report["tangent_report"]["differing_corner_count"], 3)
            self.assertTrue(report["tangent_report"]["w_differs"])
            synthetic_glb(candidate, offset=1e-4, tangent_w=1)
            self.assertFalse(compare_body_c2(reference, candidate)["passed"])
            synthetic_glb(candidate, tangent_w=1, reverse_winding=True)
            self.assertFalse(compare_body_c2(reference, candidate)["passed"])

    def test_c1_exempts_only_uv_degenerate_tangents(self):
        with tempfile.TemporaryDirectory() as directory:
            reference, candidate = Path(directory) / "a.glb", Path(directory) / "b.glb"
            for degenerate in (False, True):
                with self.subTest(degenerate_uv=degenerate):
                    synthetic_glb(reference, degenerate_uv=degenerate)
                    synthetic_glb(candidate, degenerate_uv=degenerate, tangent_w=1, permutation=[2, 0, 1])
                    report = compare_body_c1(reference, candidate)
                    self.assertEqual(report["passed"], degenerate)
                    self.assertEqual(report["differing_corner_count"], 3)
                    self.assertEqual(report["exempt_differing_corner_count"], 3 if degenerate else 0)
                    self.assertEqual(report["nondegenerate_corners_over_1e6"], 0 if degenerate else 3)
            synthetic_glb(candidate, degenerate_uv=True, tangent_w=1, reverse_winding=True)
            self.assertFalse(compare_body_c1(reference, candidate)["passed"])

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
        stats = json.loads((output.parent / "stats.json").read_text())
        if "topology_cleanup" in stats["stage"]["steps"]:
            # The new owner's topology gates supersede old-output identity;
            # the unchanged author prefix/other-parts invariant still applies.
            cleanup = stats["stage"]["steps"]["topology_cleanup"]
            self.assertEqual(cleanup["faces_before"], 4588)
            self.assertLessEqual(cleanup["max_original_vertex_displacement_mm"], 1e-4)
        else:
            report = compare_body_c2(root / "xbox_one_s_controllergamepad_animated.corrected.glb", output)
            self.assertTrue(report["oriented_indices_match_after_matching"])
            self.assertEqual(report["triangle_counts"], [4858, 4858])
            self.assertTrue(report["passed"], report)
        invariant = transplant_invariants(root / "author_upstream.glb", output)
        self.assertTrue(invariant["bin_prefix_identical"])
        self.assertTrue(invariant["json_identical_except_body_primitive_refs_and_appended"])
        self.assertEqual(len(invariant["other_parts_byte_identical"]), 15)
        self.assertTrue(all(invariant["other_parts_byte_identical"].values()))
if __name__ == "__main__":
    if "--c2-report" in os.sys.argv:
        start = os.sys.argv.index("--c2-report")
        reference, candidate, author, data, inventory, destination = map(Path, os.sys.argv[start + 1:])
        report = classify_c2_regions(candidate, data, inventory, compare_body_c2(reference, candidate))
        report["sha256"] = {"reference": hashlib.sha256(reference.read_bytes()).hexdigest(),
                            "candidate": hashlib.sha256(candidate.read_bytes()).hexdigest()}
        report["transplant"] = transplant_invariants(author, candidate)
        stats = json.loads((candidate.parent / "stats.json").read_text())
        stage = stats["stage"]
        report["statistics"] = {"matched": stage["matched"], "moved": stage["moved"],
            "faces": stage["faces_corrected"], "triangles": stats["transplant"]["corrected_triangles"]}
        report["statistics_match"] = tuple(report["statistics"].values()) == (3332, 1018, 4588, 4858)
        report["verification"] = stats["verification"]
        report["verification_passed"] = (report["verification"]["objects_same_names"]
            and report["verification"]["n_objects"] == [39, 39]
            and not report["verification"]["mismatching_objects"])
        report["passed"] = (report["passed"] and report["statistics_match"] and report["verification_passed"]
            and report["transplant"]["bin_prefix_identical"]
            and report["transplant"]["json_identical_except_body_primitive_refs_and_appended"]
            and len(report["transplant"]["other_parts_byte_identical"]) == 15
            and all(report["transplant"]["other_parts_byte_identical"].values()))
        destination.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps({key: report[key] for key in ("passed", "statistics", "tangent_report")}))
        raise SystemExit(0 if report["passed"] else 1)
    elif "--c1-report" in os.sys.argv:
        start = os.sys.argv.index("--c1-report")
        reference, candidate, author, destination = map(Path, os.sys.argv[start + 1:])
        report = compare_body_c1(reference, candidate)
        report["sha256"] = {"reference": hashlib.sha256(reference.read_bytes()).hexdigest(),
                            "candidate": hashlib.sha256(candidate.read_bytes()).hexdigest()}
        report["transplant"] = transplant_invariants(author, candidate)
        destination.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps({key: report[key] for key in ("passed", "degenerate_uv_triangles",
            "differing_corner_count", "exempt_differing_corner_count", "nondegenerate_tangent_max_deviation")}))
        raise SystemExit(0 if report["passed"] else 1)
    else:
        unittest.main()
