# SPDX-License-Identifier: MIT
"""P1e: minimum-area hole filling and bounded SAT repair on quantized input.

Original MIT-compatible probe code. Generation reads only the supplied mesh.
The dynamic program minimizes summed 3D triangle area over index-compatible
triangulations of each cyclic boundary. It is not Liepa's full angle-weighted,
refined and faired pipeline. No geometric coordinates are moved or inserted.
Derived from Task A's original P1d/P1e project code. The caller performs the
unchanged weld/cleanup followed by scalar Python round before piece selection.
"""
from __future__ import annotations

import numpy as np
import trimesh

from .geometry import boundary_loops, WELD_M
from .validity import self_crossings
from .boundary import split_pinches

MAX_SAT_PASSES = 6
ADJACENCY_RINGS = (1, 2, 3, 3, 3, 3)


def minimum_area_triangulation(vertices, ring, retained_edges):
    """Return a minimum-area triangulation, or None when none is admissible.

    The ring is already oriented in the desired patch direction. An interior
    chord must not be an existing retained-surface edge. Triangle corners must
    have distinct IDs and exact coordinate tuples, and strictly positive area.
    No planar projection/angle/epsilon/quality penalty is used. Exact equal
    costs select the lowest split index, by stable argmin order.
    """
    ring = np.asarray(ring, dtype=np.int64)
    points = np.asarray(vertices)[ring]
    count = len(ring)
    record = {
        "boundary_vertex_ids": ring.tolist(),
        "boundary_coordinates_m": points.tolist(),
        "vertex_count": count,
        "objective": "sum of 3D triangle areas, m^2",
        "tie_break": "lowest split index on exact equal float64 cost",
        "projected_polygon_test": None,
        "geometric_tolerance": None,
    }
    if count < 3:
        return None, {**record, "failure": "boundary has fewer than three vertices"}

    allowed = np.ones((count, count), dtype=bool)
    blocked = 0
    for first in range(count):
        for second in range(first + 1, count):
            boundary_edge = second == first + 1 or (first == 0 and second == count - 1)
            same_corner = ring[first] == ring[second] or np.array_equal(points[first], points[second])
            existing = tuple(sorted((int(ring[first]), int(ring[second])))) in retained_edges
            ok = not same_corner and (boundary_edge or not existing)
            allowed[first, second] = allowed[second, first] = ok
            blocked += int(not boundary_edge and not ok)
    record["blocked_interior_chords"] = blocked

    cost = np.full((count, count), np.inf)
    split = np.full((count, count), -1, dtype=np.int64)
    for first in range(count - 1):
        if allowed[first, first + 1]:
            cost[first, first + 1] = 0.0
    for span in range(2, count):
        for first in range(count - span):
            last = first + span
            if not allowed[first, last]:
                continue
            middle = np.arange(first + 1, last)
            cross = np.cross(points[middle] - points[first], points[last] - points[first])
            areas = np.linalg.norm(cross, axis=1) * 0.5
            candidate = cost[first, middle] + cost[middle, last] + areas
            valid = (areas > 0) & allowed[first, middle] & allowed[middle, last]
            candidate[~valid] = np.inf
            best = int(np.argmin(candidate))
            if np.isfinite(candidate[best]):
                cost[first, last] = candidate[best]
                split[first, last] = middle[best]
    if not np.isfinite(cost[0, count - 1]):
        record["failure"] = "no positive-area triangulation with admissible retained-surface chords"
        record["minimum_area_m2"] = None
        return None, record

    pending = [(0, count - 1)]
    faces = []
    while pending:
        first, last = pending.pop()
        if last - first < 2:
            continue
        middle = int(split[first, last])
        faces.append([int(ring[first]), int(ring[middle]), int(ring[last])])
        # Root, then left interval, then right interval is deterministic.
        pending.append((middle, last))
        pending.append((first, middle))
    faces = np.asarray(faces, dtype=np.int64)
    triangles = np.asarray(vertices)[faces]
    areas = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                    triangles[:, 2] - triangles[:, 0]), axis=1) * 0.5
    record.update(minimum_area_m2=float(cost[0, count - 1]),
                  patch_triangle_area_sum_m2=float(areas.sum()),
                  patch_face_count=len(faces),
                  triangle_areas_m2=areas.tolist())
    return faces, record


def split_and_cap(mesh):
    """Split pinches, then fill all feasible loops without a centroid fallback."""
    mesh, split = split_pinches(mesh)
    record = {"pinch_split": split, "loops": [], "failure": None}
    try:
        rings = boundary_loops(mesh)
    except ValueError as exc:
        record["failure"] = str(exc)
        return mesh, record
    faces = mesh.faces.tolist()
    existing_edges = {tuple(map(int, edge)) for edge in np.sort(mesh.edges, axis=1)}
    for index, loop in enumerate(rings):
        # The retained boundary follows a->b. The patch must follow b->a;
        # preserve the minimum-ID start while reversing the remaining ring.
        ring = np.r_[loop[0], loop[:0:-1]]
        patch, info = minimum_area_triangulation(mesh.vertices, ring, existing_edges)
        info["loop"] = index
        if patch is None:
            record["loops"].append(info)
            record["failure"] = "minimum-area fill infeasible for one or more loops"
            continue
        info["patch_first_output_face"] = len(faces)
        faces.extend(patch.tolist())
        for triangle in patch:
            for first, second in zip(triangle, np.roll(triangle, -1)):
                existing_edges.add(tuple(sorted((int(first), int(second)))))
        record["loops"].append(info)
    output = trimesh.Trimesh(mesh.vertices.copy(), faces, process=False)
    output.remove_unreferenced_vertices()
    trimesh.repair.fix_normals(output, multibody=True)
    record["boundary_loop_count"] = len(rings)
    record["filled_loop_count"] = sum("failure" not in row for row in record["loops"])
    return output, record


def repair(mesh):
    """Run the bounded P1d repair on caller-quantized P1e input."""
    mesh = mesh.copy()
    history = []
    metadata = {
        "algorithm": "P1e recurring pinch split, minimum-area DP fill, growing-ring SAT deletion",
        "license": "MIT",
        "max_sat_passes": MAX_SAT_PASSES,
        "adjacency_rings_by_remaining_pair_pass": list(ADJACENCY_RINGS),
        "coordinate_displacement_m": 0.0,
        "steiner_vertices": 0,
        "weld_m": WELD_M,
        "passes": history,
    }
    source_faces = np.arange(len(mesh.faces), dtype=np.int64)
    patch_ids = np.full(len(mesh.faces), -1, dtype=np.int64)
    patch_records = []

    def cap_with_provenance(value, source, patches, pass_number, phase):
        output, info = split_and_cap(value)
        sources = source.tolist()
        labels = patches.tolist()
        for loop in info["loops"]:
            if "failure" in loop:
                continue
            patch_id = len(patch_records)
            loop["patch_id"] = patch_id
            count = loop["patch_face_count"]
            sources.extend([-1] * count)
            labels.extend([patch_id] * count)
            patch_records.append({"patch_id": patch_id, "pass": pass_number,
                                  "phase": phase, "loop": loop["loop"],
                                  "boundary_coordinates_m": loop["boundary_coordinates_m"],
                                  "minimum_area_m2": loop["minimum_area_m2"],
                                  "generated_face_count": count})
        return output, info, np.asarray(sources), np.asarray(labels)

    repair_count = 0
    for iteration in range(MAX_SAT_PASSES):
        mesh, cap_record, source_faces, patch_ids = cap_with_provenance(
            mesh, source_faces, patch_ids, iteration + 1, "before SAT")
        record = {"pass": iteration + 1, "before_cap": cap_record,
                  "input_faces_after_cap": len(mesh.faces)}
        history.append(record)
        if cap_record["failure"]:
            record["stop_reason"] = "minimum-area cap precondition failed"
            break
        pairs = self_crossings(mesh.vertices, mesh.faces)
        record["intersection_pairs_before_delete"] = len(pairs)
        if not pairs:
            record["stop_reason"] = "zero SAT pairs"
            break
        ring_count = ADJACENCY_RINGS[repair_count]
        repair_count += 1
        record["adjacency_ring"] = ring_count
        original = set(np.asarray(pairs).reshape(-1).tolist())
        selected = set(original)
        adjacency = np.asarray(mesh.face_adjacency)
        layers = [len(selected)]
        for _ in range(ring_count):
            frontier = set(selected)
            selected.update(int(second) for first, second in adjacency if int(first) in frontier)
            selected.update(int(first) for first, second in adjacency if int(second) in frontier)
            layers.append(len(selected))
        record["intersecting_faces"] = len(original)
        record["delete_face_counts_by_ring"] = layers
        record["deleted_faces"] = len(selected)
        keep = np.ones(len(mesh.faces), dtype=bool)
        keep[list(selected)] = False
        mesh.update_faces(keep)
        mesh.remove_unreferenced_vertices()
        source_faces = source_faces[keep]
        patch_ids = patch_ids[keep]
        mesh, cap_record, source_faces, patch_ids = cap_with_provenance(
            mesh, source_faces, patch_ids, iteration + 1, "after SAT deletion")
        record["after_cap"] = cap_record
        record["output_faces_after_refill"] = len(mesh.faces)
        if cap_record["failure"]:
            record["stop_reason"] = "minimum-area refill precondition failed"
            break
        after_pairs = self_crossings(mesh.vertices, mesh.faces)
        record["intersection_pairs_after_refill"] = len(after_pairs)
        if not after_pairs:
            record["stop_reason"] = "zero SAT pairs after refill"
            break
    metadata["repair_passes_used"] = repair_count
    metadata["patch_registry"] = patch_records
    metadata["final_face_input_source"] = source_faces.tolist()
    metadata["final_face_patch_id"] = patch_ids.tolist()
    return mesh, metadata
