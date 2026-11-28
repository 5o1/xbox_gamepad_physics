"""Deterministic NumPy shell-normal computation and append-only GLB encoding.

Original polygon provenance, when supplied, is producer output in the same raw
local coordinate frame as the GLB. It is never loaded from a reference asset.
"""
from collections import defaultdict
import copy
import json
from pathlib import Path
import struct

import numpy as np


def _normalize(values):
    values = np.asarray(values)
    length = np.sqrt(np.sum(values*values, axis=-1, keepdims=True))
    return np.divide(values, length, out=np.zeros_like(values), where=length != 0)


def _angles(a, b):
    a, b = _normalize(np.asarray(a, dtype=np.float64)), _normalize(np.asarray(b, dtype=np.float64))
    return np.arctan2(np.linalg.norm(np.cross(a, b), axis=-1), np.sum(a*b, axis=-1))


def _arithmetic_basis(values):
    """Exact raw glTF Y-up to the pinned Blender local Z-up axis convention."""
    values = np.asarray(values, dtype=np.float32)
    return values[..., [0, 2, 1]]*np.asarray([1, -1, 1], dtype=np.float32)


def _raw_basis(values):
    return values[..., [0, 2, 1]]*np.asarray([1, 1, -1], dtype=np.float32)


def _polygon_normals(points, offsets):
    """Sequential float32 Newell arithmetic, as Blender 4.5.9 normals_calc_faces.

    This preserves the producer's polygon corners, including nonplanar ngons.
    The supported source is mesh_normals.cc at Blender tag v4.5.9.
    """
    result = np.empty((len(offsets)-1, 3), dtype=np.float32)
    for face, (start, end) in enumerate(zip(offsets[:-1], offsets[1:])):
        polygon = points[start:end]
        total = np.zeros(3, dtype=np.float32)
        previous = polygon[-1]
        for current in polygon:
            difference, pair_sum = previous-current, previous+current
            term = difference[[1, 2, 0]]*pair_sum[[2, 0, 1]]
            total = total+term
            previous = current
        normal = _normalize(total)
        if not np.any(normal) or not np.isfinite(normal).all():
            raise ValueError(f"Undefined geometric normal for polygon {face}")
        result[face] = normal
    return result


def _safe_acos_approx(values):
    """Blender 4.5.9's published float32 approximation, not a fitted recipe.

    Source: BLI_math_base.hh safe_acos_approx, v4.5.9. Preserving its weights
    avoids silently substituting a different estimator for the validated field.
    """
    x = np.asarray(values, dtype=np.float32)
    one = np.float32(1)
    absolute = np.abs(x)
    m = np.where(absolute < one, one-(one-absolute), one)
    polynomial = np.float32(1.5707963267)+m*(np.float32(-0.213300989)+m*(
        np.float32(0.077980478)+m*np.float32(-0.02164095)))
    angle = np.sqrt(one-m)*polynomial
    return np.where(x < 0, np.float32(np.pi)-angle, angle)


def _domain(points, offsets):
    unique, vertex = np.unique(points, axis=0, return_inverse=True)
    count = len(points)
    previous, following = np.empty(count, dtype=np.int64), np.empty(count, dtype=np.int64)
    face_index = np.empty(count, dtype=np.int64)
    edges = defaultdict(list)
    for face, (start, end) in enumerate(zip(offsets[:-1], offsets[1:])):
        loops = np.arange(start, end)
        previous[loops] = np.roll(loops, 1)
        following[loops] = np.roll(loops, -1)
        face_index[loops] = face
        for a, b in zip(loops, following[loops]):
            va, vb = int(vertex[a]), int(vertex[b])
            edges[tuple(sorted((va, vb)))].append((face, int(a), int(b)))
    return unique, vertex, previous, following, face_index, edges


def derive_smoothing_angle(positions, normals, triangles, continuity_tolerance_degrees=0.01):
    """Fit C3-1's unweighted edge-label classifier from raw upstream arrays."""
    positions = np.asarray(positions, dtype=np.float32)
    normals = np.asarray(normals, dtype=np.float32)
    triangles = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if positions.shape != normals.shape or positions.ndim != 2 or positions.shape[1] != 3:
        raise ValueError("Upstream POSITION/NORMAL arrays must have matching (N,3) shapes")
    tolerance = float(continuity_tolerance_degrees)
    if not 0 < tolerance < 180 or not np.isfinite(positions).all() or not np.isfinite(normals).all():
        raise ValueError("Finite upstream data and a continuity tolerance in (0,180) are required")
    points = _arithmetic_basis(positions[triangles]).reshape(-1, 3)
    corners = _arithmetic_basis(normals[triangles]).reshape(-1, 3)
    offsets = np.arange(0, len(points)+1, 3, dtype=np.int64)
    # RNA MeshPolygon.normal uses face_normal_calc/normal_tri for triangles,
    # unlike the Newell cache used by automatic corner normals.
    tri_points = points.reshape(-1, 3, 3)
    face_normals = _normalize(np.cross(tri_points[:, 0]-tri_points[:, 1],
                                      tri_points[:, 1]-tri_points[:, 2]))
    _, vertex, _, _, _, edges = _domain(points, offsets)
    observations = []
    for key, incident in edges.items():
        if len(incident) != 2 or incident[0][0] == incident[1][0]:
            continue
        left, right = incident
        normal_pairs = []
        for v in key:
            a = left[1] if vertex[left[1]] == v else left[2]
            b = right[1] if vertex[right[1]] == v else right[2]
            normal_pairs.append(float(_angles(corners[a], corners[b])))
        if any(np.linalg.norm(corners[loop]) == 0 for item in incident for loop in item[1:]):
            raise ValueError("An upstream authored edge has an undefined normal")
        mismatch = np.degrees(max(normal_pairs))
        dihedral = float(_angles(face_normals[left[0]], face_normals[right[0]]))
        observations.append((dihedral, mismatch < tolerance))
    if not observations:
        raise ValueError("No upstream geometric interior edges can define the smoothing fit")
    observations.sort()
    d = np.asarray([item[0] for item in observations])
    labels = np.asarray([item[1] for item in observations])
    prefix = np.r_[0, np.cumsum(labels)]
    candidate = d.astype(np.float32)
    candidate = np.where(candidate.astype(float) <= d,
                         np.nextafter(candidate, np.float32(np.inf)), candidate)
    candidates = sorted({0.0, *(float(value) for value in candidate if value <= np.pi)})
    best = None
    for angle in candidates:
        below = int(np.searchsorted(d, angle, side="left"))
        false_split = int(labels.sum()-prefix[below])
        false_smooth = int(below-prefix[below])
        value = (false_split+false_smooth, angle, false_split, false_smooth)
        if best is None or value < best:
            best = value
    total, angle, false_split, false_smooth = best
    return angle, {"angle_radians": angle, "angle_degrees": float(np.degrees(angle)),
                   "continuity_tolerance_degrees": tolerance,
                   "upstream_interior_edges": len(labels), "authored_continuous_edges": int(labels.sum()),
                   "authored_split_edges": int((~labels).sum()),
                   "false_split": false_split, "false_smooth": false_smooth, "total_errors": total,
                   "derivation": "minimize split(d<theta)+continuous(d>=theta); smallest float32 threshold on ties"}


def compute_corner_normals(upstream_positions, upstream_normals, upstream_triangles,
                           positions, triangles, *, polygon_provenance=None,
                           continuity_tolerance_degrees=0.01, method="N2t"):
    """Return normals in exported triangle/corner order, without changing inputs.

    Optional provenance keys: polygon_corner_positions (K,3), polygon_offsets
    (F+1,), triangle_corner_to_polygon_corner (T,3), all in exported local basis.
    The N2t default explicitly ignores polygon provenance and uses exact float64
    triangle geometry/angles. N2w is retained as an explicit comparison method.
    """
    if method not in ("N2w", "N2t"):
        raise ValueError("Normal method must be N2w or N2t")
    angle, fit = derive_smoothing_angle(upstream_positions, upstream_normals,
                                       upstream_triangles, continuity_tolerance_degrees)
    positions = np.asarray(positions, dtype=np.float32)
    triangles = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    target = positions[triangles]
    if method == "N2t" or polygon_provenance is None:
        points = target.reshape(-1, 3)
        offsets = np.arange(0, len(points)+1, 3, dtype=np.int64)
        corner_map = np.arange(len(points)).reshape(-1, 3)
        source_kind = "exported_triangles"
    else:
        points = np.asarray(polygon_provenance["polygon_corner_positions"], dtype=np.float32)
        offsets = np.asarray(polygon_provenance["polygon_offsets"], dtype=np.int64)
        corner_map = np.asarray(polygon_provenance["triangle_corner_to_polygon_corner"], dtype=np.int64)
        source_kind = "producer_original_polygons"
        if offsets.ndim != 1 or offsets[0] != 0 or offsets[-1] != len(points) or np.any(np.diff(offsets) < 3):
            raise ValueError("Original polygon provenance has invalid offsets")
        if corner_map.shape != triangles.shape or np.any(corner_map < 0) or np.any(corner_map >= len(points)):
            raise ValueError("Original polygon provenance has an invalid triangle-corner map")
        if not np.array_equal(points[corner_map], target):
            raise ValueError("Original polygon provenance does not match exported triangle positions exactly")
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("Finite polygon corner positions are required")
    if method == "N2t":
        points = points.astype(np.float64)
        face_points = points.reshape(-1, 3, 3)
        face_normals = _normalize(np.cross(face_points[:, 1]-face_points[:, 0],
                                          face_points[:, 2]-face_points[:, 0]))
        invalid_faces = np.flatnonzero(np.linalg.norm(face_normals, axis=1) == 0)
        if len(invalid_faces):
            raise ValueError(f"Undefined N2t geometric normal at triangle {int(invalid_faces[0])}")
    else:
        points = _arithmetic_basis(points)
        face_normals = _polygon_normals(points, offsets)
    unique, vertex, previous, following, face_index, edges = _domain(points, offsets)
    parent = np.arange(len(points), dtype=np.int64)

    def root(loop):
        while parent[loop] != loop:
            parent[loop] = parent[parent[loop]]
            loop = int(parent[loop])
        return loop

    def union(a, b):
        a, b = root(a), root(b)
        parent[max(a, b)] = min(a, b)

    sharp = interior = nonmanifold = boundary = orientation_conflicts = 0
    cosine = np.cos(np.float32(angle))
    for incident in edges.values():
        if len(incident) == 1:
            boundary += 1
            continue
        if len(incident) != 2 or incident[0][0] == incident[1][0]:
            nonmanifold += 1
            continue
        interior += 1
        left, right = incident
        reversed_winding = vertex[left[1]] == vertex[right[2]] and vertex[left[2]] == vertex[right[1]]
        orientation_conflicts += int(not reversed_winding)
        if method == "N2t":
            edge_sharp = float(_angles(face_normals[left[0]], face_normals[right[0]])) >= angle
        else:
            dot = np.sum(face_normals[left[0]]*face_normals[right[0]], dtype=np.float32)
            edge_sharp = dot < cosine or not reversed_winding
        if edge_sharp:
            sharp += 1
            continue
        if reversed_winding:
            union(left[1], right[2])
            union(left[2], right[1])
        else:
            for v in (vertex[left[1]], vertex[left[2]]):
                a = left[1] if vertex[left[1]] == v else left[2]
                b = right[1] if vertex[right[1]] == v else right[2]
                union(a, b)
    direction0 = _normalize(points[previous]-points)
    direction1 = _normalize(points[following]-points)
    if method == "N2t":
        weights = _angles(direction0, direction1)
    else:
        weights = _safe_acos_approx(np.sum(direction0*direction1, axis=1, dtype=np.float32))
    fans = defaultdict(list)
    for loop in range(len(points)):
        fans[root(loop)].append(loop)
    normals = np.empty((len(points), 3), dtype=np.float32)
    fallback = []
    for loops in fans.values():
        if len(loops) == 1:
            normals[loops[0]] = face_normals[face_index[loops[0]]]
            continue
        # Canonical geometry ordering and float64 accumulation remove arbitrary
        # polygon-index summation order while preserving angle-weighted normals.
        loops = sorted(loops, key=lambda loop: (
            tuple(points[previous[loop]]), tuple(points[following[loop]]),
            tuple(face_normals[face_index[loop]]), float(weights[loop])))
        total = np.sum(face_normals[face_index[loops]].astype(np.float64)*weights[loops, None], axis=0)
        normal = _normalize(total)
        if not np.isfinite(normal).all() or not np.any(normal):
            for loop in loops:
                normals[loop] = face_normals[face_index[loop]]
                fallback.append(int(loop))
        else:
            normals[loops] = normal.astype(np.float32)
    output = normals[corner_map] if method == "N2t" else _raw_basis(normals[corner_map])
    return output, {"method": "numpy_exact_position_proxy_angle_weighted_normals",
                    "normal_method": method,
                    "polygon_domain": source_kind, "angle_evidence": fit,
                    "polygon_count": len(offsets)-1, "polygon_corner_count": len(points),
                    "exact_position_proxy_vertices": len(unique), "interior_edges": interior,
                    "open_edges": boundary, "nonmanifold_edges": nonmanifold,
                    "sharp_edges": sharp, "smooth_fans": len(fans),
                    "orientation_conflicting_interior_edges": orientation_conflicts,
                    "fallback_corner_count": len(fallback), "fallback_polygon_corners": fallback,
                    "output_triangle_count": len(triangles),
                    "polygon_provenance_policy": "ignored by N2t" if method == "N2t" else "original polygons when supplied; legacy triangle fallback otherwise",
                    "arithmetic_basis": "raw glTF local float64" if method == "N2t" else "exact glTF Y-up to Blender Z-up sign/permutation; output remains raw glTF local",
                    "normal_arithmetic": "float64 unit triangle cross products, exact atan2 corner angles and dihedral>=theta; canonical float64 fan accumulation, float32 output" if method == "N2t" else "float32 Newell face normals and Blender 4.5.9 approximate corner angles; canonical float64 fan accumulation"}


def transport_tangents(normals, tangents):
    """Project authored-convention tangents onto new normal planes, retaining W.

    This transports the existing field; it is not a MikkTSpace reconstruction.
    Undefined projected directions use a least-aligned X/Y/Z axis, in that tie
    order. Only this source-independent geometric rule supplies a fallback.
    """
    normals = np.asarray(normals, dtype=np.float32).reshape(-1, 3)
    tangents = np.asarray(tangents, dtype=np.float32).reshape(-1, 4)
    if len(normals) != len(tangents) or not np.isfinite(normals).all() or not np.isfinite(tangents).all():
        raise ValueError("Finite matching normal/tangent corner arrays are required")
    unit_normal = _normalize(normals.astype(np.float64))
    if np.any(np.linalg.norm(unit_normal, axis=1) == 0):
        raise ValueError("Tangent transport requires a nonzero corner normal")
    original = tangents[:, :3].astype(np.float64)
    original_length = np.linalg.norm(original, axis=1)
    projected = original-np.sum(original*unit_normal, axis=1, keepdims=True)*unit_normal
    fallback = np.flatnonzero(np.linalg.norm(projected, axis=1) == 0)
    if len(fallback):
        axes = np.zeros((len(fallback), 3), dtype=np.float64)
        axes[np.arange(len(fallback)), np.argmin(np.abs(unit_normal[fallback]), axis=1)] = 1
        projected[fallback] = axes-np.sum(axes*unit_normal[fallback], axis=1, keepdims=True)*unit_normal[fallback]
    result = tangents.copy()
    result[:, :3] = _normalize(projected).astype(np.float32)
    old_valid = original_length > 0
    before = np.sum(_normalize(original[old_valid])*unit_normal[old_valid], axis=1)
    after = np.sum(_normalize(result[:, :3].astype(np.float64))*unit_normal, axis=1)
    return result, {
        "method": "authored_tangent_plane_projection; not a MikkTSpace reconstruction",
        "maximum_original_abs_normal_dot_unit_tangent": float(np.abs(before).max()) if len(before) else None,
        "maximum_corrected_abs_normal_dot_unit_tangent": float(np.abs(after).max()) if len(after) else None,
        "original_zero_length_tangent_corners": int(np.count_nonzero(~old_valid)),
        "fallback_corner_count": len(fallback), "fallback_indexed_corners": fallback.tolist(),
        "fallback_rule": "least-aligned unit X/Y/Z axis projected onto the normal plane; X then Y then Z on exact ties",
        "handedness_policy": "retain the source TANGENT.w bits and author bitangent convention",
        "maximum_corrected_tangent_unit_length_error": float(np.abs(np.linalg.norm(result[:, :3].astype(float), axis=1)-1).max()),
    }


def export_normals(source_glb, upstream_glb, output_glb, *, polygon_provenance=None,
                   continuity_tolerance_degrees=0.01, method="N2t"):
    """Append only normal/split records, preserving the source BIN byte prefix.

    Other body attributes are duplicated losslessly when a corner needs a new
    normal/tangent record. Existing distinct records are never merged. Tangent
    XYZ follows the normal plane; source handedness remains unchanged.
    N2t is the default; N2w requires an explicit comparison-method selection.
    """
    from .glb import primitive_arrays, read

    if method not in ("N2w", "N2t"):
        raise ValueError("Normal method must be N2w or N2t")
    output = Path(output_glb)
    if output.exists():
        raise FileExistsError(output)
    document, binary = read(source_glb)
    upstream_document, upstream_binary = read(upstream_glb)
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    upstream_body = next(mesh for mesh in upstream_document["meshes"] if mesh["name"].startswith("Controller Body"))
    primitive = body["primitives"][0]
    arrays, indices = primitive_arrays(document, binary, primitive)
    upstream, upstream_indices = primitive_arrays(upstream_document, upstream_binary, upstream_body["primitives"][0])
    provenance = None if method == "N2t" else polygon_provenance
    if isinstance(provenance, (str, Path)):
        with np.load(provenance, allow_pickle=False) as data:
            provenance = {key: data[key].copy() for key in data.files}
    corner_normals, report = compute_corner_normals(
        upstream["POSITION"], upstream["NORMAL"], upstream_indices,
        arrays["POSITION"], indices, polygon_provenance=provenance,
        continuity_tolerance_degrees=continuity_tolerance_degrees, method=method)
    flat = corner_normals.reshape(-1, 3)
    source_indices = indices.reshape(-1)
    tangent_field = tangent_report = None
    if "TANGENT" in arrays:
        tangent_field, tangent_report = transport_tangents(flat, arrays["TANGENT"][source_indices])
    rows = list(range(len(arrays["POSITION"])))
    normal_rows = [value.copy() for value in arrays["NORMAL"]]
    tangent_rows = [value.copy() for value in arrays["TANGENT"]] if tangent_field is not None else None
    lookup, assigned = {}, set()
    target_indices = []
    for corner, (record, normal) in enumerate(zip(source_indices, flat)):
        record = int(record)
        tangent = tangent_field[corner] if tangent_field is not None else None
        key = (record, normal.tobytes(), tangent.tobytes() if tangent is not None else None)
        if key not in lookup:
            if record not in assigned:
                assigned.add(record)
                target = record
                normal_rows[target] = normal.copy()
                if tangent is not None:
                    tangent_rows[target] = tangent.copy()
            else:
                target = len(rows)
                rows.append(record)
                normal_rows.append(normal.copy())
                if tangent is not None:
                    tangent_rows.append(tangent.copy())
            lookup[key] = target
        target_indices.append(lookup[key])
    changed = {key: np.ascontiguousarray(value[rows]) for key, value in arrays.items()}
    changed["NORMAL"] = np.asarray(normal_rows, dtype="<f4")
    if tangent_field is not None:
        changed["TANGENT"] = np.asarray(tangent_rows, dtype="<f4")
    changed["indices"] = np.asarray(target_indices, dtype="<u4").reshape(-1, 1)
    result = copy.deepcopy(document)
    data = bytearray(binary)
    references = {}
    for key, values in changed.items():
        data.extend(b"\0"*((-len(data)) % 4))
        offset = len(data)
        data.extend(values.tobytes())
        result["bufferViews"].append({"buffer": 0, "byteOffset": offset,
                                      "byteLength": values.nbytes,
                                      "target": 34963 if key == "indices" else 34962})
        old = primitive["indices"] if key == "indices" else primitive["attributes"][key]
        accessor = copy.deepcopy(document["accessors"][old])
        accessor.update(bufferView=len(result["bufferViews"])-1, count=len(values))
        accessor.pop("byteOffset", None)
        if key == "indices":
            accessor["componentType"] = 5125
        if key in ("NORMAL", "TANGENT", "indices"):
            if "min" in accessor:
                accessor["min"] = values.min(axis=0).tolist()
            if "max" in accessor:
                accessor["max"] = values.max(axis=0).tolist()
        result["accessors"].append(accessor)
        references[key] = len(result["accessors"])-1
    target_primitive = next(mesh for mesh in result["meshes"] if mesh["name"].startswith("Controller Body"))["primitives"][0]
    target_primitive["attributes"] = {key: references[key] for key in primitive["attributes"]}
    target_primitive["indices"] = references["indices"]
    data.extend(b"\0"*((-len(data)) % 4))
    result["buffers"][0]["byteLength"] = len(data)
    encoded = json.dumps(result, separators=(",", ":")).encode()
    encoded += b" "*((-len(encoded)) % 4)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(struct.pack("<III", 0x46546C67, 2, 28+len(encoded)+len(data))
                       +struct.pack("<II", len(encoded), 0x4E4F534A)+encoded
                       +struct.pack("<II", len(data), 0x004E4942)+data)
    report.update({"source_vertex_records": len(arrays["POSITION"]),
                   "output_vertex_records": len(rows), "added_vertex_records": len(rows)-len(arrays["POSITION"]),
                   "source_bin_prefix_bytes": len(binary),
                   "tangent_policy": "project authored XYZ onto new normal planes, normalize, preserve W; not a Mikk rebuild"})
    if tangent_report is not None:
        report["tangent_compatibility"] = tangent_report
    return report
