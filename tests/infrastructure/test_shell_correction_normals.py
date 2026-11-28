"""Normals-only shell acceptance and diagnostic normal-field measurements.

Run only on the compute node. Raw normal bytes are never normalized by the
untouched-corner gate; normalization is restricted to angular diagnostics.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import copy
import csv
import itertools
import json
import os
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np

if "--proxy-checks" in os.sys.argv:
    # Blender's --python execution does not add the checkout package to sys.path.
    os.sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
    os.sys.path.insert(0, str(Path(__file__).resolve().parent))

from xbox_gamepad_physics.builders.shell_correction.glb import primitive_arrays, read


def body(path):
    document, binary = read(path)
    index = next(index for index, mesh in enumerate(document["meshes"])
                 if mesh["name"].startswith("Controller Body"))
    primitive = document["meshes"][index]["primitives"][0]
    attributes, indices = primitive_arrays(document, binary, primitive)
    return document, binary, index, attributes, indices.reshape(-1, 3)


def corner_records(attributes, keys):
    return [b"".join(np.asarray(attributes[key][index]).tobytes() for key in keys)
            for index in range(len(attributes["POSITION"]))]


def oriented_multiset(records, indices):
    result = Counter()
    for triangle in indices:
        values = tuple(records[int(index)] for index in triangle)
        result[min(values, values[1:] + values[:1], values[2:] + values[:2])] += 1
    return result


def normal_only_invariants(baseline, candidate):
    """Report exact non-normal data identity, including metadata and author bytes."""
    ja, ba, ia, aa, fa = body(baseline)
    jb, bb, ib, ab, fb = body(candidate)
    keys_a = sorted(set(aa) - {"NORMAL", "TANGENT"})
    keys_b = sorted(set(ab) - {"NORMAL", "TANGENT"})
    same_attributes = keys_a == keys_b
    oriented = (same_attributes and oriented_multiset(corner_records(aa, keys_a), fa)
                == oriented_multiset(corner_records(ab, keys_b), fb))
    before, after = copy.deepcopy(ja), copy.deepcopy(jb)
    # Appending NORMAL/TANGENT accessors leaves original JSON records untouched.
    for document, index in ((before, ia), (after, ib)):
        attributes = document["meshes"][index]["primitives"][0]["attributes"]
        attributes.pop("NORMAL", None)
        attributes.pop("TANGENT", None)
        document["buffers"][0]["byteLength"] = "*"
    after["accessors"] = after["accessors"][:len(before["accessors"])]
    after["bufferViews"] = after["bufferViews"][:len(before["bufferViews"])]
    other_parts = {}
    for index, mesh in enumerate(ja["meshes"]):
        if index == ia:
            continue
        same = mesh == jb["meshes"][index]
        for primitive_a, primitive_b in zip(mesh["primitives"], jb["meshes"][index]["primitives"]):
            arrays_a, indices_a = primitive_arrays(ja, ba, primitive_a)
            arrays_b, indices_b = primitive_arrays(jb, bb, primitive_b)
            same = (same and arrays_a.keys() == arrays_b.keys()
                    and indices_a.tobytes() == indices_b.tobytes()
                    and all(arrays_a[key].tobytes() == arrays_b[key].tobytes() for key in arrays_a))
        other_parts[mesh["name"]] = bool(same)
    result = {"non_normal_attribute_names_equal": same_attributes,
              "oriented_non_normal_corner_triangle_multisets_equal": bool(oriented),
              "body_triangle_counts": [len(fa), len(fb)],
              "body_vertex_counts": [len(aa["POSITION"]), len(ab["POSITION"])],
              "ordered_positions_identical": aa["POSITION"].tobytes() == ab["POSITION"].tobytes(),
              "ordered_uvs_identical": aa["TEXCOORD_0"].tobytes() == ab["TEXCOORD_0"].tobytes(),
              "ordered_indices_identical": fa.tobytes() == fb.tobytes(),
              "json_identical_except_body_normal_tangent_refs_appended_arrays_buffer_length": before == after,
              "original_binary_prefix_identical": bb[:len(ba)] == ba,
              "other_parts_byte_identical": other_parts}
    result["passed"] = bool(oriented and before == after and bb[:len(ba)] == ba
                             and len(other_parts) == 15 and all(other_parts.values()))
    return result


def untouched_normal_identity(upstream, candidate):
    """Match identical oriented POSITION triangles, compare original NORMAL bytes.

    UV identity is intentionally not a matching condition: the literal N1
    definition is unchanged vertex positions and the same polygon. Duplicate
    position polygons retain all legitimate source normal signatures.
    """
    _, _, _, original, original_faces = body(upstream)
    _, _, _, corrected, corrected_faces = body(candidate)
    original_positions = [tuple(point) for point in original["POSITION"]]
    corrected_positions = [tuple(point) for point in corrected["POSITION"]]
    lookup = defaultdict(list)
    for index, triangle in enumerate(original_faces):
        values = tuple(original_positions[int(vertex)] for vertex in triangle)
        lookup[min(values, values[1:] + values[:1], values[2:] + values[:2])].append(index)
    matched, mismatches, ambiguous = [], [], []
    for target_index, triangle in enumerate(corrected_faces):
        values = tuple(corrected_positions[int(vertex)] for vertex in triangle)
        candidates = lookup.get(min(values, values[1:] + values[:1], values[2:] + values[:2]), [])
        if not candidates:
            continue
        signatures = []
        matches = []
        for source_index in candidates:
            for shift in range(3):
                source_triangle = np.roll(original_faces[source_index], -shift)
                source_positions = tuple(original_positions[int(vertex)] for vertex in source_triangle)
                if source_positions == values:
                    signatures.append(original["NORMAL"][source_triangle].tobytes())
                    matches.append({"source_triangle": source_index, "cyclic_shift": shift})
        if len(candidates) > 1:
            ambiguous.append({"target_triangle": target_index, "source_triangles": candidates})
        raw = corrected["NORMAL"][triangle].tobytes()
        row = {"target_triangle": target_index, "source_matches": matches}
        matched.append(row)
        if raw not in signatures:
            mismatches.append(row)
    return {"definition": "exact float32 POSITION values and cyclic oriented polygon equality; raw NORMAL bytes",
            "untouched_triangles": len(matched), "untouched_corners": len(matched) * 3,
            "mismatching_untouched_triangles": mismatches,
            "duplicate_geometry_matches": ambiguous,
            "passed": bool(matched and not mismatches), "matches": matched}


def lossless_record_split_invariants(baseline, candidate):
    """Owner ruling C3-2: exact ordered corners, with lossless record splits.

    Preserve the original strict result as an observation. Every candidate
    record used by an index may represent only one original record; distinct
    old records cannot be merged even when their position/UV bytes coincide.
    """
    strict = normal_only_invariants(baseline, candidate)
    ja, ba, ia, aa, fa = body(baseline)
    jb, bb, ib, ab, fb = body(candidate)
    keys = sorted(set(aa) - {"NORMAL", "TANGENT"})
    source_records = set(corner_records(aa, keys))
    candidate_records = corner_records(ab, keys)
    records_are_source_duplicates = all(record in source_records for record in candidate_records)
    ordered_attributes = {key: aa[key][fa].tobytes() == ab[key][fb].tobytes()
                          for key in keys} if fa.shape == fb.shape else {key: False for key in keys}
    record_sources = defaultdict(set)
    if fa.shape == fb.shape:
        for old_index, new_index in zip(fa.reshape(-1), fb.reshape(-1)):
            record_sources[int(new_index)].add(int(old_index))
    no_merges = all(len(sources) == 1 for sources in record_sources.values())
    old_record_ids_retained = all(index >= len(aa["POSITION"]) or sources == {index}
                                  for index, sources in record_sources.items())
    original_prefix = all(len(ab[key]) >= len(aa[key])
                          and ab[key][:len(aa[key])].tobytes() == aa[key].tobytes() for key in keys)
    before, after = copy.deepcopy(ja), copy.deepcopy(jb)
    for document, index in ((before, ia), (after, ib)):
        primitive = document["meshes"][index]["primitives"][0]
        primitive["attributes"] = {key: "*" for key in primitive["attributes"] if key not in ("NORMAL", "TANGENT")}
        primitive["indices"] = "*"
        document["buffers"][0]["byteLength"] = "*"
    after["accessors"] = after["accessors"][:len(before["accessors"])]
    after["bufferViews"] = after["bufferViews"][:len(before["bufferViews"])]
    same_rest_json = before == after
    result = {"ruling": "C3-2", "raw_append_only_passed": strict["passed"],
              "oriented_non_normal_corner_triangle_multisets_equal": strict["oriented_non_normal_corner_triangle_multisets_equal"],
              "ordered_non_normal_corner_attributes_identical": ordered_attributes,
              "original_non_normal_attribute_record_prefix_identical": original_prefix,
              "distinct_old_records_never_merged": no_merges,
              "original_record_ids_not_reassigned": old_record_ids_retained,
              "every_non_normal_attribute_record_is_a_source_duplicate": records_are_source_duplicates,
              "json_identical_except_body_accessor_refs_appended_arrays_buffer_length": same_rest_json,
              "original_binary_prefix_identical": strict["original_binary_prefix_identical"],
              "other_parts_byte_identical": strict["other_parts_byte_identical"],
              "body_vertex_counts": strict["body_vertex_counts"],
              "added_vertex_records": len(ab["POSITION"]) - len(aa["POSITION"]),
              "body_triangle_counts": strict["body_triangle_counts"],
              "unique_position_topology_before": unique_position_topology(aa["POSITION"], fa),
              "unique_position_topology_after": unique_position_topology(ab["POSITION"], fb)}
    result["passed"] = bool(records_are_source_duplicates and same_rest_json and all(ordered_attributes.values())
        and original_prefix and no_merges and old_record_ids_retained
        and strict["oriented_non_normal_corner_triangle_multisets_equal"]
        and strict["original_binary_prefix_identical"]
        and result["unique_position_topology_before"] == result["unique_position_topology_after"]
        and len(strict["other_parts_byte_identical"]) == 15 and all(strict["other_parts_byte_identical"].values()))
    return result


def unique_position_topology(positions, indices):
    """Boundary counts after exact-coordinate identity, unaffected by normals splits."""
    _, inverse = np.unique(positions, axis=0, return_inverse=True)
    faces = inverse[indices]
    edges = np.sort(np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]])), axis=1)
    unique, counts = np.unique(edges, axis=0, return_counts=True)
    boundary = unique[counts == 1]
    _, degrees = np.unique(boundary, return_counts=True)
    return {"triangles": len(faces), "unique_positions": len(set(inverse)),
            "boundary_edges": len(boundary), "branched_boundary_vertices": int((degrees > 2).sum()),
            "nonmanifold_edges": int((counts > 2).sum())}


def _unit(array):
    array = np.asarray(array, dtype=np.float64)
    return array / np.maximum(np.linalg.norm(array, axis=-1, keepdims=True), 1e-30)


def _angle(first, second):
    first, second = _unit(first), _unit(second)
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(first, second), axis=-1),
                                 np.sum(first * second, axis=-1)))


def _distribution(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return {"count": 0, "min": None, "mean": None, "p50": None, "p95": None, "p99": None, "max": None}
    return {"count": len(values), "min": float(values.min()), "mean": float(values.mean()),
            "p50": float(np.quantile(values, .5)), "p95": float(np.quantile(values, .95)),
            "p99": float(np.quantile(values, .99)), "max": float(values.max())}


def edge_normal_metrics(path, inventory, scale_mm):
    """D's edge endpoint jump and unnormalized interpolated-field slope metric."""
    _, _, _, attributes, indices = body(path)
    records = json.loads(Path(inventory).read_text())["objects"]
    world = np.asarray(next(record["source_matrix_world"] for record in records
                            if record["name"] == "Controller Body"), dtype=float)
    yup_to_zup = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)
    transform = world[:3, :3] @ yup_to_zup
    positions = (attributes["POSITION"] @ transform.T + world[:3, 3]) * scale_mm
    normal_transform = np.linalg.inv(transform).T
    normals = _unit(attributes["NORMAL"] @ normal_transform.T)
    triangles, corner_normals = positions[indices], normals[indices]
    geometric = _unit(np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]))
    centers = triangles.mean(axis=1)
    x = np.transpose(triangles[:, 1:] - triangles[:, :1], (0, 2, 1))
    dn = np.transpose(corner_normals[:, 1:] - corner_normals[:, :1], (0, 2, 1))
    gradients = dn @ np.linalg.pinv(x)
    edges = defaultdict(list)
    for triangle_index, triangle in enumerate(triangles):
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = tuple(sorted((tuple(triangle[a]), tuple(triangle[b]))))
            edges[key].append((triangle_index, a, b))
    rows = []
    for key, members in edges.items():
        if len(members) < 2:
            continue
        points = np.asarray(key)
        length = np.linalg.norm(points[1] - points[0])
        if length < 1e-10:
            continue
        tangent = (points[1] - points[0]) / length
        midpoint = points.mean(axis=0)
        for first, second in itertools.combinations(members, 2):
            endpoint_normals, inward = [], []
            for triangle_index, a, b in (first, second):
                aligned = [a, b] if tuple(triangles[triangle_index, a]) == key[0] else [b, a]
                endpoint_normals.append(corner_normals[triangle_index, aligned])
                vector = centers[triangle_index] - midpoint
                vector -= tangent * np.dot(tangent, vector)
                inward.append(vector / max(np.linalg.norm(vector), 1e-30))
            angles = _angle(endpoint_normals[0], endpoint_normals[1])
            dihedral = float(_angle(geometric[first[0]], geometric[second[0]]))
            mismatch = np.linalg.norm(gradients[first[0]] @ inward[0] + gradients[second[0]] @ inward[1])
            rows.append({"triangle_a": first[0], "triangle_b": second[0],
                         "position0_mm": points[0].tolist(), "position1_mm": points[1].tolist(),
                         "geometric_dihedral_degrees": dihedral,
                         "normal_endpoint_jump_max_degrees": float(angles.max()),
                         "normal_endpoint_jump_mean_degrees": float(angles.mean()),
                         "normal_endpoint_jump_degrees": angles.tolist(),
                         "normal_gradient_mismatch_per_mm": float(mismatch),
                         "endpoint_normals_world": [value.tolist() for value in endpoint_normals]})
    selected = [row for row in rows if row["geometric_dihedral_degrees"] < 20]
    def maximum_handle(domain):
        if not domain:
            return None
        row = max(domain, key=lambda item: item["normal_gradient_mismatch_per_mm"])
        return {key: value for key, value in row.items() if key != "endpoint_normals_world"} | {
            "midpoint_mm": ((np.asarray(row["position0_mm"]) + row["position1_mm"]) / 2).tolist()}

    return {"path": str(path), "scale_mm_per_native_unit": scale_mm,
            "edge_pair_count": len(rows), "smooth_candidate_edge_pairs": len(selected),
            "selection": "all exact-coincident geometric edge pairs with oriented geometric dihedral <20 degrees",
            "endpoint_jump_degrees": _distribution([angle for row in selected for angle in row["normal_endpoint_jump_degrees"]]),
            "edge_max_jump_degrees": _distribution([row["normal_endpoint_jump_max_degrees"] for row in selected]),
            "gradient_mismatch_per_mm": _distribution([row["normal_gradient_mismatch_per_mm"] for row in selected]),
            "all_edge_gradient_mismatch_per_mm": _distribution([row["normal_gradient_mismatch_per_mm"] for row in rows]),
            "gradient_max_location_low_dihedral": maximum_handle(selected),
            "gradient_max_location_all_edges": maximum_handle(rows),
            "rows": rows}


def match_handle_edge(edge_report, point0, point1, tolerance_mm=1e-4):
    """Match a D segment to a containing collinear edge; report failed nearest match."""
    query = np.asarray([point0, point1], dtype=float)
    rows = edge_report["rows"]
    if not rows:
        return {"geometric_match_tolerance_mm": tolerance_mm, "matches": [],
                "nearest_edge_error_mm": None, "nearest_edge_triangle_pair": None,
                "limit": "No edge pairs exist."}
    endpoints = np.asarray([[row["position0_mm"], row["position1_mm"]] for row in rows])
    direction = endpoints[:, 1] - endpoints[:, 0]
    fractions = np.einsum("eqc,ec->eq", query[None] - endpoints[:, :1], direction) / np.sum(direction * direction, axis=1)[:, None]
    clipped = np.clip(fractions, 0, 1)
    nearest = endpoints[:, :1] + clipped[:, :, None] * direction[:, None]
    errors = np.linalg.norm(nearest - query[None], axis=2).max(axis=1)
    nearest_index = int(errors.argmin())
    matches = []
    for index in np.flatnonzero(errors <= tolerance_mm):
            row = rows[index]
            # Evaluate the existing corner field at the same physical segment.
            sides = np.asarray(row["endpoint_normals_world"])
            evaluated = sides[:, :1] * (1 - clipped[index][None, :, None]) + sides[:, 1:] * clipped[index][None, :, None]
            jumps = _angle(evaluated[0], evaluated[1])
            item = {key: value for key, value in row.items() if key != "endpoint_normals_world"}
            item.update(query_match_error_mm=float(errors[index]), query_fractions=fractions[index].tolist(),
                        query_endpoint_jump_max_degrees=float(jumps.max()),
                        query_midpoint_jump_degrees=float(_angle(evaluated[0].mean(axis=0), evaluated[1].mean(axis=0))))
            matches.append(item)
    return {"geometric_match_tolerance_mm": tolerance_mm, "matches": matches,
            "nearest_edge_error_mm": float(errors[nearest_index]),
            "nearest_edge_triangle_pair": [rows[nearest_index]["triangle_a"], rows[nearest_index]["triangle_b"]],
            "limit": "A failed spatial match is not a source-feature correspondence."}


def residual_handle_metrics(mode_reports, residual_csv, counterpart_json=None):
    handles = []
    with Path(residual_csv).open(newline="") as stream:
        for row in csv.DictReader(stream):
            point0, point1 = json.loads(row["position0_mm"]), json.loads(row["position1_mm"])
            handles.append({"D_edge_handle": int(row["edge_handle"]), "source": str(residual_csv),
                            "position0_mm": point0, "position1_mm": point1,
                            "D_geometric_dihedral_degrees": float(row["geometric_dihedral_degrees"]),
                            "D_custom_jump_max_degrees": float(row["custom_endpoint_jump_max_degrees"]),
                            "D_custom_gradient_mismatch_per_mm": float(row["custom_gradient_mismatch_per_mm"]),
                            "modes": {name: match_handle_edge(report, point0, point1)
                                      for name, report in mode_reports.items()}})
    counterparts = []
    if counterpart_json:
        for row in json.loads(Path(counterpart_json).read_text()):
            names = ["upstream"] if row["mesh"] == "upstream" else [name for name in mode_reports if name != "upstream"]
            counterparts.append({"D_mesh": row["mesh"], "D_spot": row["spot"], "source": str(counterpart_json),
                                 "edge_world_mm": row["edge_world_mm"],
                                 "modes": {name: match_handle_edge(mode_reports[name], *row["edge_world_mm"])
                                           for name in names}})
    return {"D_edges": handles, "D_upstream_counterpart_handles": counterparts}


def source_correspondence_handle_metrics(n0, upstream, correspondence, inventory, scale_mm, handles):
    """Measure corresponding original fields through the recorded source points.

    Exact replay/source-face matching and source-simplex checks use the N1
    correspondence rules. Unsupported source points stay null with a reason;
    no spatial nearest-surface association is introduced.
    """
    try:
        from .test_shell_correction_normals_legacy import triangle_key
    except ImportError:
        from test_shell_correction_normals_legacy import triangle_key
    _, _, _, target, target_faces = body(n0)
    _, _, _, source, source_faces = body(upstream)
    with np.load(correspondence, allow_pickle=False) as archive:
        replay_positions = archive["positions"].copy()
        replay_source = archive["source_positions"].copy()
        replay_faces = archive["source_faces"].copy()
        originals = archive["original_triangles"].copy()
    replay_lookup, source_lookup = defaultdict(list), defaultdict(list)
    for index, triangle in enumerate(replay_positions):
        replay_lookup[triangle_key(triangle)].append(index)
    for index, triangle in enumerate(source_faces):
        source_lookup[triangle_key(source["POSITION"][triangle])].append(index)
    source_map = {}
    for index, triangle in enumerate(originals):
        matches = []
        for source_index in source_lookup.get(triangle_key(triangle), []):
            for shift in range(3):
                aligned = np.roll(source_faces[source_index], -shift)
                if np.array_equal(source["POSITION"][aligned], triangle):
                    matches.append((source_index, aligned))
        if len(matches) == 1:
            source_map[index] = matches[0]
    parts = json.loads(Path(inventory).read_text())["objects"]
    world = np.asarray(next(part["source_matrix_world"] for part in parts if part["name"] == "Controller Body"))
    transform = world[:3, :3] @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    normal_transform = np.linalg.inv(transform).T
    target_world = (target["POSITION"] @ transform.T + world[:3, 3]) * scale_mm
    mappings = []
    for triangle in target_faces:
        p = target["POSITION"][triangle]
        matches = []
        for replay_index in replay_lookup.get(triangle_key(p), []):
            for shift in range(3):
                if np.array_equal(np.roll(replay_positions[replay_index], -shift, axis=0), p):
                    matches.append((replay_index, shift))
        row = {"reason": None}
        if len(matches) != 1:
            row["reason"] = "replay_triangle_correspondence_unavailable_or_ambiguous"
        else:
            replay_index, shift = matches[0]
            match = source_map.get(int(replay_faces[replay_index]))
            if match is None:
                row["reason"] = "recorded_source_face_has_no_exact_upstream_triangle"
            else:
                source_index, original = match
                q = np.roll(replay_source[replay_index], -shift, axis=0).astype(float)
                original_positions = source["POSITION"][original].astype(float)
                original_edges = (original_positions[1:] - original_positions[0]).T
                if np.linalg.matrix_rank(original_edges) < 2 or np.linalg.matrix_rank((q[1:] - q[0]).T) < 2:
                    row["reason"] = "degenerate_source_or_correspondence_frame"
                else:
                    bary = np.linalg.lstsq(original_edges, (q - original_positions[0]).T, rcond=None)[0].T
                    bary = np.c_[1 - bary.sum(axis=1), bary]
                    residual = float(np.linalg.norm(bary @ original_positions - q, axis=1).max())
                    if residual > 1e-7 or np.any(bary < -1e-7) or np.any(bary > 1 + 1e-7):
                        row["reason"] = "recorded_point_outside_source_triangle_or_off_surface"
                    else:
                        source_world = (original_positions @ transform.T + world[:3, 3]) * scale_mm
                        original_normals = _unit(source["NORMAL"][original] @ normal_transform.T)
                        gradient = (original_normals[1:] - original_normals[0]).T @ np.linalg.pinv((source_world[1:] - source_world[0]).T)
                        row.update(source_triangle=int(source_index),
                                   source_points_world_mm=(q @ transform.T + world[:3, 3]) * scale_mm,
                                   sampled_normals_world=bary @ original_normals,
                                   gradient=gradient, residual_native=residual)
        mappings.append(row)

    target_handles = list(handles["D_edges"])
    target_handles.extend(handle for handle in handles["D_upstream_counterpart_handles"]
                          if handle["D_mesh"] == "current")
    for handle in target_handles:
        results = []
        for edge in handle["modes"]["N0"]["matches"]:
            triangle_ids = [edge["triangle_a"], edge["triangle_b"]]
            records = [mappings[index] for index in triangle_ids]
            reasons = [record["reason"] for record in records if record["reason"]]
            item = {"target_triangles": triangle_ids, "source": str(correspondence)}
            if reasons:
                item.update(available=False, reason=reasons)
                results.append(item)
                continue
            positions = np.asarray([edge["position0_mm"], edge["position1_mm"]])
            aligned_positions, aligned_normals = [], []
            for triangle_index, record in zip(triangle_ids, records):
                target_points = target_world[target_faces[triangle_index]]
                order = [int(np.argmin(np.linalg.norm(target_points - point, axis=1))) for point in positions]
                aligned_positions.append(record["source_points_world_mm"][order])
                aligned_normals.append(record["sampled_normals_world"][order])
            fractions = np.clip(edge["query_fractions"], 0, 1)
            normals = np.asarray(aligned_normals)
            evaluated = normals[:, :1] * (1 - fractions[None, :, None]) + normals[:, 1:] * fractions[None, :, None]
            jumps = _angle(evaluated[0], evaluated[1])
            inside = []
            for record, points in zip(records, aligned_positions):
                tangent = _unit(points[1] - points[0])
                vector = record["source_points_world_mm"].mean(axis=0) - points.mean(axis=0)
                vector -= tangent * np.dot(tangent, vector)
                inside.append(_unit(vector))
            gradient_mismatch = np.linalg.norm(records[0]["gradient"] @ inside[0] + records[1]["gradient"] @ inside[1])
            item.update(available=True, source_triangles=[record["source_triangle"] for record in records],
                        source_endpoint_coordinates_mm=[points.tolist() for points in aligned_positions],
                        source_endpoint_separation_max_mm=float(np.linalg.norm(aligned_positions[0] - aligned_positions[1], axis=1).max()),
                        endpoint_normal_jump_max_degrees=float(jumps.max()),
                        midpoint_normal_jump_degrees=float(_angle(evaluated[0].mean(axis=0), evaluated[1].mean(axis=0))),
                        gradient_mismatch_per_mm=float(gradient_mismatch),
                        max_source_residual_native=max(record["residual_native"] for record in records))
            results.append(item)
        handle["upstream_source_correspondence"] = results
    return handles


def proxy_handle_label_context(n0, upstream, inventory, scale_mm, handles, proxy_metadata):
    """Look up actual proxy/upstream edge keys; never infer labels by proximity."""
    _, _, _, baseline, baseline_faces = body(n0)
    _, _, _, authored, authored_faces = body(upstream)
    parts = json.loads(Path(inventory).read_text())["objects"]
    world = np.asarray(next(part["source_matrix_world"] for part in parts if part["name"] == "Controller Body"))
    conversion = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    local = baseline["POSITION"] @ conversion.T
    # Match edge_normal_metrics' arithmetic order for exact raw-record lookup.
    pad = (baseline["POSITION"] @ (world[:3, :3] @ conversion).T + world[:3, 3]) * scale_mm
    pad_lookup = {tuple(point): index for index, point in enumerate(pad)}
    source_local = authored["POSITION"] @ conversion.T
    source_edges = defaultdict(list)
    for triangle_index, triangle in enumerate(authored_faces):
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = tuple(sorted((tuple(source_local[triangle[a]]), tuple(source_local[triangle[b]]))))
            source_edges[key].append(triangle_index)
    proxy_edges = {name: {tuple(tuple(point) for point in edge["local_endpoint_positions"]): edge
                          for edge in metadata["edges"]}
                   for name, metadata in proxy_metadata.items()}
    result = []
    target_handles = list(handles["D_edges"])
    target_handles.extend(handle for handle in handles["D_upstream_counterpart_handles"]
                          if handle["D_mesh"] == "current")
    for handle in target_handles:
        identity = {key: handle[key] for key in ("D_edge_handle", "D_mesh", "D_spot") if key in handle}
        rows = []
        for match in handle["modes"]["N0"]["matches"]:
            pad_points = [tuple(match["position0_mm"]), tuple(match["position1_mm"])]
            if any(point not in pad_lookup for point in pad_points):
                rows.append({"available": False, "reason": "N0 edge endpoints lack exact raw-position identity"})
                continue
            key = tuple(sorted(tuple(local[pad_lookup[point]]) for point in pad_points))
            source_uses = source_edges.get(key, [])
            context = {"available": True, "target_triangles": [match["triangle_a"], match["triangle_b"]],
                       "working_local_endpoint_pair": [list(point) for point in key],
                       "geometric_dihedral_degrees": match["geometric_dihedral_degrees"],
                       "upstream_exact_geometric_endpoint_pair_present": bool(source_uses),
                       "upstream_edge_triangle_uses": source_uses, "modes": {}}
            for name, metadata in proxy_metadata.items():
                edge = proxy_edges[name].get(key)
                if edge is None:
                    context["modes"][name] = {"actual_working_proxy_edge_present": False,
                        "reason": "No exact working-proxy edge key; may be a triangulation-only diagnostic diagonal"}
                    continue
                record = {key: edge[key] for key in ("proxy_edge", "domain", "incident_polygons",
                                                       "theta_sharp", "final_sharp", "rule")}
                record["actual_working_proxy_edge_present"] = True
                record["theta_degrees"] = metadata["angle_degrees"]
                record["upstream_label_present"] = "upstream" in edge
                if "upstream" in edge:
                    record["upstream"] = edge["upstream"]
                if edge["domain"] != "interior":
                    record["label_context"] = "No two-sided interior proxy edge; upstream override is not applied"
                elif edge["rule"] == "upstream_authored_continuity":
                    record["label_context"] = "Exact upstream label overrides theta"
                elif name == "N2w":
                    record["label_context"] = "Pure theta proxy mode does not request upstream labels"
                elif not source_uses:
                    record["label_context"] = "Exact endpoint pair is absent upstream; theta fallback is applied"
                else:
                    record["label_context"] = "Upstream geometric edge exists but has no usable two-sided continuity label"
                context["modes"][name] = record
            rows.append(context)
        result.append(identity | {"edge_contexts": rows})
    return {"definition": "N0 raw POSITION to Blender local (x,-z,y); exact proxy/upstream endpoint tuple identity",
            "no_coordinate_tolerance_or_nearest_label_assignment": True, "handles": result}


class NormalFieldMathTests(unittest.TestCase):
    def test_legacy_proxy_current_mode_is_a_no_op_without_a_mesh(self):
        try:
            from .test_shell_correction_normals_legacy import proxy_corner_normals
        except ImportError:
            from test_shell_correction_normals_legacy import proxy_corner_normals
        normals, metadata = proxy_corner_normals(None)
        self.assertIsNone(normals)
        self.assertEqual(metadata, {"mode": "current", "changed": False})

    @staticmethod
    def write_fixture(path, document, binary):
        payload = json.dumps(document, separators=(",", ":")).encode()
        payload += b" " * (-len(payload) % 4)
        binary = bytes(binary) + b"\0" * (-len(binary) % 4)
        Path(path).write_bytes(struct.pack("<III", 0x46546C67, 2, 28 + len(payload) + len(binary))
                              + struct.pack("<II", len(payload), 0x4E4F534A) + payload
                              + struct.pack("<II", len(binary), 0x004E4942) + binary)

    def test_untouched_gate_does_not_normalize_or_ignore_normal_bits(self):
        try:
            from .test_shell_correction_transplant import synthetic_glb
        except ImportError:
            from test_shell_correction_transplant import synthetic_glb
        with tempfile.TemporaryDirectory() as directory:
            upstream, candidate = Path(directory) / "up.glb", Path(directory) / "candidate.glb"
            synthetic_glb(upstream)
            document, binary, _, attributes, _ = body(upstream)
            self.assertTrue(untouched_normal_identity(upstream, upstream)["passed"])
            primitive = document["meshes"][0]["primitives"][0]
            accessor = document["accessors"][primitive["attributes"]["NORMAL"]]
            view = document["bufferViews"][accessor["bufferView"]]
            normals = attributes["NORMAL"].copy()
            normals[0, 0] = np.float32(-0.0)
            changed = bytearray(binary)
            offset = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
            changed[offset:offset + normals.nbytes] = normals.tobytes()
            self.write_fixture(candidate, document, changed)
            result = untouched_normal_identity(upstream, candidate)
            self.assertFalse(result["passed"])
            self.assertEqual(result["untouched_triangles"], 1)
            self.assertEqual(len(result["mismatching_untouched_triangles"]), 1)

    def test_normal_only_gate_accepts_append_and_rejects_uv_change(self):
        try:
            from .test_shell_correction_transplant import synthetic_glb
        except ImportError:
            from test_shell_correction_transplant import synthetic_glb
        with tempfile.TemporaryDirectory() as directory:
            baseline, candidate = Path(directory) / "baseline.glb", Path(directory) / "candidate.glb"
            synthetic_glb(baseline, include_other=True)
            document, binary = read(baseline)
            for index in range(14):
                mesh = copy.deepcopy(document["meshes"][1])
                mesh["name"] = f"Other part {index}"
                document["meshes"].append(mesh)
            self.write_fixture(baseline, document, binary)
            changed = copy.deepcopy(document)
            normals = np.array([[1., 0., 0.]] * 3, dtype=np.float32)
            changed["bufferViews"].append({"buffer": 0, "byteOffset": len(binary), "byteLength": normals.nbytes})
            changed["accessors"].append({"bufferView": len(changed["bufferViews"]) - 1,
                                         "componentType": 5126, "count": 3, "type": "VEC3"})
            changed["meshes"][0]["primitives"][0]["attributes"]["NORMAL"] = len(changed["accessors"]) - 1
            changed["buffers"][0]["byteLength"] = len(binary) + normals.nbytes
            self.write_fixture(candidate, changed, binary + normals.tobytes())
            self.assertTrue(normal_only_invariants(baseline, candidate)["passed"])
            self.assertTrue(lossless_record_split_invariants(baseline, candidate)["passed"])
            uv = changed["accessors"][changed["meshes"][0]["primitives"][0]["attributes"]["TEXCOORD_0"]]
            view = changed["bufferViews"][uv["bufferView"]]
            binary_bad = bytearray(binary + normals.tobytes())
            offset = view.get("byteOffset", 0) + uv.get("byteOffset", 0)
            binary_bad[offset:offset + 4] = np.float32(.5).tobytes()
            self.write_fixture(candidate, changed, binary_bad)
            self.assertFalse(normal_only_invariants(baseline, candidate)["passed"])

    def test_lossless_split_gate_rejects_corner_reordering(self):
        try:
            from .test_shell_correction_transplant import synthetic_glb
        except ImportError:
            from test_shell_correction_transplant import synthetic_glb
        try:
            from .test_shell_correction_normals_legacy import write_corner_normal_candidate
        except ImportError:
            from test_shell_correction_normals_legacy import write_corner_normal_candidate
        with tempfile.TemporaryDirectory() as directory:
            source, candidate = Path(directory) / "source.glb", Path(directory) / "candidate.glb"
            synthetic_glb(source, include_other=True)
            document, binary = read(source)
            for index in range(14):
                mesh = copy.deepcopy(document["meshes"][1])
                mesh["name"] = f"Other part {index}"
                document["meshes"].append(mesh)
            repeated_indices = np.array([0, 1, 2, 0, 1, 2], dtype=np.uint32)
            document["bufferViews"].append({"buffer": 0, "byteOffset": len(binary), "byteLength": repeated_indices.nbytes})
            document["accessors"].append({"bufferView": len(document["bufferViews"]) - 1,
                                          "componentType": 5125, "count": 6, "type": "SCALAR"})
            document["meshes"][0]["primitives"][0]["indices"] = len(document["accessors"]) - 1
            document["buffers"][0]["byteLength"] = len(binary) + repeated_indices.nbytes
            self.write_fixture(source, document, binary + repeated_indices.tobytes())
            corners = np.array([[0., 0., 1.]] * 3 + [[1., 0., 0.]] * 3, dtype=np.float32)
            encoding = write_corner_normal_candidate(source, candidate, corners, mode="geometric")
            self.assertEqual(encoding["duplicated_vertex_records"], 3)
            gate = lossless_record_split_invariants(source, candidate)
            self.assertTrue(gate["passed"], gate)
            self.assertFalse(gate["raw_append_only_passed"])
            self.assertEqual(gate["added_vertex_records"], 3)
            changed, data = read(candidate)
            primitive = changed["meshes"][0]["primitives"][0]
            accessor = changed["accessors"][primitive["indices"]]
            view = changed["bufferViews"][accessor["bufferView"]]
            # Cyclically rotating each triangle keeps the oriented multiset,
            # but C3-2 requires the exact original corner order as well.
            original = np.frombuffer(data, dtype=np.uint32, count=6,
                                     offset=view["byteOffset"]).copy().reshape(-1, 3)
            rotated = np.roll(original, 1, axis=1).astype(np.uint32)
            replaced = bytearray(data)
            replaced[view["byteOffset"]:view["byteOffset"] + rotated.nbytes] = rotated.tobytes()
            self.write_fixture(candidate, changed, replaced)
            gate = lossless_record_split_invariants(source, candidate)
            self.assertTrue(gate["oriented_non_normal_corner_triangle_multisets_equal"])
            self.assertFalse(gate["ordered_non_normal_corner_attributes_identical"]["POSITION"])
            self.assertFalse(gate["passed"])

    def test_legacy_current_writer_is_a_bit_exact_clone(self):
        try:
            from .test_shell_correction_transplant import synthetic_glb
        except ImportError:
            from test_shell_correction_transplant import synthetic_glb
        try:
            from .test_shell_correction_normals_legacy import write_normal_candidate
        except ImportError:
            from test_shell_correction_normals_legacy import write_normal_candidate
        with tempfile.TemporaryDirectory() as directory:
            source, candidate = Path(directory) / "source.glb", Path(directory) / "candidate.glb"
            synthetic_glb(source)
            write_normal_candidate(source, candidate)
            self.assertEqual(source.read_bytes(), candidate.read_bytes())

    def test_legacy_correspondence_transports_a_translated_triangle(self):
        try:
            from .test_shell_correction_transplant import synthetic_glb
        except ImportError:
            from test_shell_correction_transplant import synthetic_glb
        try:
            from .test_shell_correction_normals_legacy import transport_normals
        except ImportError:
            from test_shell_correction_normals_legacy import transport_normals
        with tempfile.TemporaryDirectory() as directory:
            source, candidate, mapping = (Path(directory) / name for name in ("source.glb", "candidate.glb", "mapping.npz"))
            synthetic_glb(source)
            synthetic_glb(candidate, offset=.25)
            _, _, _, upstream, source_faces = body(source)
            _, _, _, current, current_faces = body(candidate)
            np.savez(mapping, positions=current["POSITION"][current_faces],
                     source_positions=upstream["POSITION"][source_faces], source_faces=np.array([0]),
                     original_triangles=upstream["POSITION"][source_faces])
            fallback = np.tile(np.array([1, 0, 0], dtype=np.float32), (len(current["POSITION"]), 1))
            normals, metadata = transport_normals(source, candidate, mapping, fallback, mode="correspondence")
            np.testing.assert_array_equal(normals, upstream["NORMAL"][source_faces])
            self.assertEqual(metadata["transported_triangles"], [0])
            self.assertEqual(metadata["untouched_triangles"], [])
            self.assertEqual(metadata["fallback_faces"], [])

    def test_legacy_correspondence_keeps_untouched_negative_zero(self):
        try:
            from .test_shell_correction_transplant import synthetic_glb
        except ImportError:
            from test_shell_correction_transplant import synthetic_glb
        try:
            from .test_shell_correction_normals_legacy import transport_normals
        except ImportError:
            from test_shell_correction_normals_legacy import transport_normals
        with tempfile.TemporaryDirectory() as directory:
            source, candidate, mapping = (Path(directory) / name for name in ("source.glb", "candidate.glb", "mapping.npz"))
            synthetic_glb(source)
            document, binary, _, upstream, source_faces = body(source)
            upstream["NORMAL"][0, 0] = np.float32(-0.0)
            primitive = document["meshes"][0]["primitives"][0]
            accessor = document["accessors"][primitive["attributes"]["NORMAL"]]
            view = document["bufferViews"][accessor["bufferView"]]
            offset = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
            changed = bytearray(binary)
            changed[offset:offset + upstream["NORMAL"].nbytes] = upstream["NORMAL"].tobytes()
            self.write_fixture(source, document, changed)
            candidate.write_bytes(source.read_bytes())
            np.savez(mapping, positions=upstream["POSITION"][source_faces],
                     source_positions=upstream["POSITION"][source_faces], source_faces=np.array([0]),
                     original_triangles=upstream["POSITION"][source_faces])
            fallback = np.tile(np.array([1, 0, 0], dtype=np.float32), (len(upstream["POSITION"]), 1))
            normals, metadata = transport_normals(source, candidate, mapping, fallback, mode="correspondence")
            self.assertEqual(normals.tobytes(), upstream["NORMAL"].tobytes())
            self.assertEqual(metadata["untouched_triangles"], [0])
            self.assertEqual(metadata["transported_triangles"], [])
            self.assertEqual(metadata["fallback_faces"], [])

    def test_oriented_geometry_signature_ignores_normals_but_not_winding(self):
        attributes = {"POSITION": np.eye(3, dtype=np.float32),
                      "TEXCOORD_0": np.array([[0, 0], [1, 0], [0, 1]], dtype=np.float32)}
        records = corner_records(attributes, ["POSITION", "TEXCOORD_0"])
        self.assertEqual(oriented_multiset(records, np.array([[0, 1, 2]])),
                         oriented_multiset(records, np.array([[2, 0, 1]])))
        self.assertNotEqual(oriented_multiset(records, np.array([[0, 1, 2]])),
                            oriented_multiset(records, np.array([[0, 2, 1]])))


@unittest.skipUnless(os.environ.get("XGP_NORMALS_REPORT"), "XGP_NORMALS_REPORT not set; node mode audit required")
class NormalFieldAcceptance(unittest.TestCase):
    def test_only_normal_and_tangent_data_changed(self):
        report = json.loads(Path(os.environ["XGP_NORMALS_REPORT"]).read_text())
        for mode in report["normal_only"]:
            with self.subTest(mode=mode):
                invariant = report["normal_only"][mode]
                self.assertTrue(invariant["passed"], invariant)
                self.assertEqual(invariant["body_triangle_counts"][0], invariant["body_triangle_counts"][1])
                self.assertEqual(len(invariant["other_parts_byte_identical"]), 15)

    def test_record_splits_keep_ordered_corner_geometry_and_unique_position_topology(self):
        report = json.loads(Path(os.environ["XGP_NORMALS_REPORT"]).read_text())
        for mode in report["normal_only"]:
            with self.subTest(mode=mode):
                invariant = report["normal_only"][mode]
                self.assertTrue(all(invariant["ordered_non_normal_corner_attributes_identical"].values()))
                self.assertTrue(invariant["distinct_old_records_never_merged"])
                self.assertTrue(invariant["original_record_ids_not_reassigned"])
                topology = invariant["unique_position_topology_after"]
                self.assertEqual(topology["triangles"], 4858)
                self.assertEqual(topology["boundary_edges"], 160)
                self.assertEqual(topology["branched_boundary_vertices"], 0)

    def test_n1_untouched_normal_bytes_are_original(self):
        report = json.loads(Path(os.environ["XGP_NORMALS_REPORT"]).read_text())
        if "N1" not in report["paths"]:
            self.assertIsNone(report.get("untouched_N1"))
            return
        self.assertTrue(report["untouched_N1"]["passed"], report["untouched_N1"])
        self.assertGreater(report["untouched_N1"]["untouched_triangles"], 0)
        self.assertEqual(report["untouched_N1"]["mismatching_untouched_triangles"], [])

    def test_proxy_regression_when_proxy_candidates_are_requested(self):
        report = json.loads(Path(os.environ["XGP_NORMALS_REPORT"]).read_text())
        if not {"N2w", "N2wu"}.intersection(report["paths"]):
            return
        regression = report["proxy_regression"]
        self.assertTrue(regression["all_checks_passed"])
        for case in regression["cases"].values():
            self.assertTrue(case["working_mesh_unchanged"])
        self.assertLess(regression["cases"]["fold18_theta"]["endpoint_jump_degrees"], .01)
        self.assertLess(regression["cases"]["fold70_upstream_smooth"]["endpoint_jump_degrees"], .01)
        self.assertEqual(regression["cases"]["fold70_upstream_smooth"]["overrides_differing_from_theta"], 1)


def run_proxy_checks(destination):
    """Frozen historical proxy regressions; no production modes or scene render."""
    import bpy
    import math
    try:
        from .test_shell_correction_normals_legacy import proxy_corner_normals
    except ImportError:
        from test_shell_correction_normals_legacy import proxy_corner_normals
    bpy.ops.wm.read_factory_settings(use_empty=True)
    theta = 0.9355205297470093
    meshes = []

    def folded_mesh(degrees, label):
        angle = math.radians(degrees)
        mesh = bpy.data.meshes.new(label)
        vertices = [(0, 0, 0), (1, 0, 0), (0, 1, 0),
                    (0, 0, 0), (1, 0, 0), (0, -math.cos(angle), math.sin(angle))]
        faces = [(0, 1, 2), (4, 3, 5)]
        mesh.from_pydata(vertices, [], faces)
        for polygon in mesh.polygons:
            polygon.use_smooth = True
        mesh.update()
        mesh.normals_split_custom_set([(1., 0., 0.)] * len(mesh.loops))
        meshes.append(mesh)
        return mesh

    def snapshot(mesh):
        return {"positions": np.array([tuple(vertex.co) for vertex in mesh.vertices], dtype=np.float32).tobytes(),
                "faces": tuple(tuple(polygon.vertices) for polygon in mesh.polygons),
                "smooth": tuple(polygon.use_smooth for polygon in mesh.polygons),
                "sharp": tuple(edge.use_edge_sharp for edge in mesh.edges),
                "has_custom_normals": mesh.has_custom_normals,
                "normals": np.array([tuple(corner.vector) for corner in mesh.corner_normals], dtype=np.float32).tobytes()}

    def seam_jump(normals):
        return float(_angle(normals[[0, 1]], normals[[4, 3]]).max())

    def exercise(mesh, mode, upstream=None):
        before = snapshot(mesh)
        upstream_before = snapshot(upstream) if upstream is not None else None
        normals, metadata = proxy_corner_normals(mesh, mode=mode, upstream_mesh=upstream, angle_radians=theta)
        assert snapshot(mesh) == before
        if upstream is not None:
            assert snapshot(upstream) == upstream_before
        assert len(mesh.vertices) == 6
        assert tuple(mesh.polygons[0].vertices) == (0, 1, 2)
        assert tuple(mesh.polygons[1].vertices) == (4, 3, 5)
        assert metadata["original"]["components"] == 2
        assert metadata["proxy"]["vertices"] == 4
        assert metadata["proxy"]["components"] == 1
        assert metadata["proxy"]["interior_edges"] == 1
        assert metadata["proxy"]["has_custom_normals"] is False
        return {"mode": mode, "working_mesh_unchanged": True,
                "endpoint_jump_degrees": seam_jump(normals),
                "overrides_differing_from_theta": metadata["edge_rule_counts"]["overrides_differing_from_theta"],
                "upstream_matched_smooth": metadata["edge_rule_counts"]["upstream_matched_smooth"],
                "upstream_matched_sharp": metadata["edge_rule_counts"]["upstream_matched_sharp"],
                "original_components": metadata["original"]["components"],
                "proxy_components": metadata["proxy"]["components"],
                "metadata": metadata}

    try:
        working18 = folded_mesh(18, "ProxyRegression18")
        working70 = folded_mesh(70, "ProxyRegression70")
        upstream70 = folded_mesh(70, "ProxyRegressionUpstreamSmooth70")
        upstream70.normals_split_custom_set([(0., 0., 1.)] * 6)
        upstream70.update()
        upstream18 = folded_mesh(18, "ProxyRegressionUpstreamSplit18")
        normals = []
        for polygon in upstream18.polygons:
            normals.extend([tuple(polygon.normal)] * 3)
        upstream18.normals_split_custom_set(normals)
        upstream18.update()
        cases = {"fold18_theta": exercise(working18, "geometric_proxy"),
                 "fold70_theta": exercise(working70, "geometric_proxy"),
                 "fold70_upstream_smooth": exercise(working70, "upstream_proxy", upstream70),
                 "fold18_upstream_sharp": exercise(working18, "upstream_proxy", upstream18)}
        assert cases["fold18_theta"]["endpoint_jump_degrees"] < .01
        assert abs(cases["fold70_theta"]["endpoint_jump_degrees"] - 70) < .01
        assert cases["fold70_upstream_smooth"]["endpoint_jump_degrees"] < .01
        assert cases["fold70_upstream_smooth"]["upstream_matched_smooth"] == 1
        assert cases["fold70_upstream_smooth"]["overrides_differing_from_theta"] == 1
        assert abs(cases["fold18_upstream_sharp"]["endpoint_jump_degrees"] - 18) < .01
        assert cases["fold18_upstream_sharp"]["upstream_matched_sharp"] == 1
        assert cases["fold18_upstream_sharp"]["overrides_differing_from_theta"] == 1
        result = {"blender": bpy.app.version_string, "theta_radians": theta,
                  "geometry": "two disjoint triangle records sharing exactly duplicated boundary positions",
                  "all_checks_passed": True, "cases": cases}
        Path(destination).write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps({"all_checks_passed": True, "jumps": {key: value["endpoint_jump_degrees"]
                                                                  for key, value in cases.items()}}))
        return result
    finally:
        for mesh in meshes:
            bpy.data.meshes.remove(mesh)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", action="store_true", required=True)
    parser.add_argument("--n0", type=Path, required=True)
    parser.add_argument("--n1", type=Path)
    parser.add_argument("--n2", type=Path, required=True)
    parser.add_argument("--n2w", type=Path)
    parser.add_argument("--n2wu", type=Path)
    parser.add_argument("--n2w-metadata", type=Path)
    parser.add_argument("--n2wu-metadata", type=Path)
    parser.add_argument("--proxy-check-report", type=Path)
    parser.add_argument("--upstream", type=Path, required=True)
    parser.add_argument("--inventory", type=Path, required=True)
    parser.add_argument("--residual-csv", type=Path, required=True)
    parser.add_argument("--counterpart-json", type=Path)
    parser.add_argument("--correspondence", type=Path)
    parser.add_argument("--scale-mm", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    paths = {"upstream": args.upstream, "N0": args.n0}
    paths.update({name: path for name, path in (("N1", args.n1), ("N2", args.n2),
                                               ("N2w", args.n2w), ("N2wu", args.n2wu)) if path})
    candidate_names = set(paths) - {"upstream", "N0"}
    metrics = {name: edge_normal_metrics(path, args.inventory, args.scale_mm) for name, path in paths.items()}
    handles = residual_handle_metrics(metrics, args.residual_csv, args.counterpart_json)
    if args.correspondence:
        handles = source_correspondence_handle_metrics(args.n0, args.upstream, args.correspondence,
                                                       args.inventory, args.scale_mm, handles)
    result = {"paths": {name: str(path) for name, path in paths.items()},
              "normal_only": {name: lossless_record_split_invariants(args.n0, path) for name, path in paths.items() if name in candidate_names},
              "untouched_N1": untouched_normal_identity(args.upstream, args.n1) if args.n1 else None,
              "edge_metrics": {name: {key: value for key, value in report.items() if key != "rows"}
                               for name, report in metrics.items()}, "residual_handles": handles}
    result["proxy_metadata"] = {name: json.loads(path.read_text()) for name, path in
                                (("N2w", args.n2w_metadata), ("N2wu", args.n2wu_metadata)) if path}
    result["proxy_label_comparison"] = {}
    for name, metadata in result["proxy_metadata"].items():
        interior = [edge for edge in metadata["edges"] if edge["domain"] == "interior"]
        matched = [edge for edge in interior if edge["rule"] == "upstream_authored_continuity"]
        result["proxy_label_comparison"][name] = {
            "interior_edges": len(interior),
            "theta_sharp": sum(edge["theta_sharp"] for edge in interior),
            "theta_smooth": sum(not edge["theta_sharp"] for edge in interior),
            "final_sharp": sum(edge["final_sharp"] for edge in interior),
            "final_smooth": sum(not edge["final_sharp"] for edge in interior),
            "upstream_matched": len(matched),
            "theta_sharp_within_upstream_matched": sum(edge["theta_sharp"] for edge in matched),
            "theta_smooth_within_upstream_matched": sum(not edge["theta_sharp"] for edge in matched),
            "upstream_changed_theta_smooth_to_sharp": sum(not edge["theta_sharp"] and edge["final_sharp"] for edge in matched),
            "upstream_changed_theta_sharp_to_smooth": sum(edge["theta_sharp"] and not edge["final_sharp"] for edge in matched),
            "theta_unmatched_fallback": len(interior) - len(matched)}
    result["proxy_regression"] = json.loads(args.proxy_check_report.read_text()) if args.proxy_check_report else None
    if result["proxy_metadata"]:
        result["proxy_handle_label_context"] = proxy_handle_label_context(
            args.n0, args.upstream, args.inventory, args.scale_mm, handles, result["proxy_metadata"])
    result["critical_passed"] = (all(row["passed"] for row in result["normal_only"].values())
        and (result["untouched_N1"] is None or result["untouched_N1"]["passed"])
        and all(row["unique_position_topology_after"]["triangles"] == 4858
                and row["unique_position_topology_after"]["boundary_edges"] == 160
                and row["unique_position_topology_after"]["branched_boundary_vertices"] == 0
                for row in result["normal_only"].values()))
    (args.output / "normals-audit.json").write_text(json.dumps(result, indent=2) + "\n")
    for name, metric in metrics.items():
        (args.output / f"{name}-edges.json").write_text(json.dumps(metric, indent=2) + "\n")
    print(json.dumps({"critical_passed": result["critical_passed"],
                      "untouched_N1_triangles": result["untouched_N1"]["untouched_triangles"] if result["untouched_N1"] else None,
                      "modes": result["edge_metrics"]}))
    raise SystemExit(0 if result["critical_passed"] else 1)


if __name__ == "__main__":
    if "--proxy-checks" in os.sys.argv:
        start = os.sys.argv.index("--proxy-checks")
        run_proxy_checks(Path(os.sys.argv[start + 1]))
    elif "--audit" in os.sys.argv:
        main()
    else:
        unittest.main()
