"""Frozen retired normal-method implementations used only by regression tests.

Preserved before the final N2w-only production adoption. Original algorithms are
unchanged; relative imports are redirected to the retained GLB reader and this
fixture module. Nothing under src/ imports this test fixture. These functions
are historical experiments, not supported production modes or build inputs.
"""

# Preserved from src/xbox_gamepad_physics/builders/shell_correction/normals_geometric.py
"""Opt-in geometric shading baseline; never changes the mesh's geometry or UVs.

The smoothing threshold is measured from upstream authored-normal continuity.
This is an alternative shading field, not preservation of authored normals.
"""
import math


def _angle(a, b):
    """Return an unsigned angle in radians, evaluating float32 inputs in float64."""
    import numpy as np

    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    length = float(np.linalg.norm(a) * np.linalg.norm(b))
    if not length:
        return None
    return math.atan2(float(np.linalg.norm(np.cross(a, b))), float(np.dot(a, b)))


def measure_authored_edge_continuity(upstream_mesh, continuity_tolerance_degrees=0.01,
                                     *, edge_domain="geometric"):
    """Measure authored continuity without fitting a smoothing threshold.

    Geometric interior edges pair exactly identical endpoint positions across
    imported split records; no welding, rounding, or geometry mutation occurs.
    An all-sharp source is valid and needs no continuous reference edge.
    """
    tolerance = float(continuity_tolerance_degrees)
    if not math.isfinite(tolerance) or not 0 < tolerance < 180:
        raise ValueError("Authored-normal continuity tolerance must be in (0,180) degrees")
    if not upstream_mesh.has_custom_normals:
        raise ValueError("Authored continuity measurement requires upstream custom normals")
    upstream_mesh.update()
    normals = [tuple(corner.vector) for corner in upstream_mesh.corner_normals]
    adjacency = [[] for _ in upstream_mesh.edges]
    geometric = {}
    corner_by_face_vertex = {}
    for polygon in upstream_mesh.polygons:
        for loop_index in polygon.loop_indices:
            loop = upstream_mesh.loops[loop_index]
            adjacency[loop.edge_index].append(polygon.index)
            corner_by_face_vertex[(polygon.index, loop.vertex_index)] = loop_index
            next_index = polygon.loop_start + ((loop_index - polygon.loop_start + 1) % polygon.loop_total)
            next_vertex = upstream_mesh.loops[next_index].vertex_index
            endpoints = [(tuple(upstream_mesh.vertices[v].co), v) for v in (loop.vertex_index, next_vertex)]
            endpoints.sort()
            geometric.setdefault(tuple(point for point, _ in endpoints), []).append(
                (polygon.index, [vertex for _, vertex in endpoints], loop.edge_index))
    if edge_domain == "geometric":
        groups = list(geometric.values())
    elif edge_domain == "topological":
        groups = [[(face, list(edge.vertices), edge.index) for face in adjacency[edge.index]]
                  for edge in upstream_mesh.edges]
    else:
        raise ValueError("Edge domain must be 'geometric' or 'topological'")
    records = []
    for group in groups:
        if len(group) != 2 or group[0][0] == group[1][0]:
            continue
        faces = [item[0] for item in group]
        dihedral = _angle(upstream_mesh.polygons[faces[0]].normal,
                          upstream_mesh.polygons[faces[1]].normal)
        mismatch = []
        for endpoint in range(2):
            corner0 = corner_by_face_vertex[(faces[0], group[0][1][endpoint])]
            corner1 = corner_by_face_vertex[(faces[1], group[1][1][endpoint])]
            mismatch.append(_angle(normals[corner0], normals[corner1]))
        if dihedral is None or any(angle is None for angle in mismatch):
            continue
        mismatch_degrees = max(math.degrees(angle) for angle in mismatch)
        records.append({"edge": group[0][2], "partner_edge": group[1][2], "vertices": group[0][1],
                        "partner_vertices": group[1][1],
                        "polygons": list(faces), "dihedral_radians": dihedral,
                        "dihedral_degrees": math.degrees(dihedral),
                        "maximum_endpoint_authored_mismatch_degrees": mismatch_degrees,
                        "authored_continuous": mismatch_degrees < tolerance})
    continuous = sum(record["authored_continuous"] for record in records)
    metadata = {
        "schema_version": 1,
        "method": "authored_edge_continuity_measurement",
        "edge_domain": edge_domain,
        "continuity_tolerance_degrees": tolerance,
        "upstream_counts": {
            "vertices": len(upstream_mesh.vertices), "polygons": len(upstream_mesh.polygons),
            "edges": len(upstream_mesh.edges), "measured_shared_edges": len(records),
            "authored_continuous_edges": continuous,
            "authored_split_edges": len(records)-continuous,
            "nonmanifold_or_open_edges": sum(len(faces) != 2 for faces in adjacency),
            "domain_edge_groups": len(groups),
            "domain_open_groups": sum(len(group) == 1 for group in groups),
            "domain_nonmanifold_groups": sum(len(group) > 2 or (len(group) == 2 and group[0][0] == group[1][0]) for group in groups),
            "domain_undefined_measurement_groups": sum(len(group) == 2 and group[0][0] != group[1][0] for group in groups)-len(records),
        },
    }
    return metadata, records


def derive_smoothing_angle(upstream_mesh, continuity_tolerance_degrees=0.01,
                           *, edge_domain="geometric"):
    """Fit a smoothing threshold to measured upstream continuity labels.

    The error is authored-split edges with dihedral < angle plus authored-
    continuous edges with dihedral >= angle. Ties use the smallest angle.
    """
    import numpy as np

    measurement, records = measure_authored_edge_continuity(
        upstream_mesh, continuity_tolerance_degrees, edge_domain=edge_domain)
    tolerance = float(continuity_tolerance_degrees)
    selected = [record for record in records if record["authored_continuous"]]
    if not selected:
        raise ValueError("No upstream shared edges satisfy authored-normal continuity")
    # Blender's angle argument is float32. Consider the smallest representable
    # float32 angle strictly above each observed dihedral, plus zero. This visits
    # every classification state without an arbitrary grid or fixed angle.
    candidates = {0.0}
    for record in records:
        dihedral = record["dihedral_radians"]
        candidate = np.float32(dihedral)
        if float(candidate) <= dihedral:
            candidate = np.nextafter(candidate, np.float32(math.inf))
        if float(candidate) <= math.pi:
            candidates.add(float(candidate))
    ordered = sorted(records, key=lambda record: record["dihedral_radians"])
    observed = np.array([record["dihedral_radians"] for record in ordered])
    continuous_prefix = np.r_[0, np.cumsum([record["authored_continuous"] for record in ordered])]
    def errors(candidate):
        count_below = int(np.searchsorted(observed, candidate, side="left"))
        false_split = len(selected)-int(continuous_prefix[count_below])
        false_smooth = count_below-int(continuous_prefix[count_below])
        return false_split + false_smooth, false_split, false_smooth
    total_error, angle = min((errors(candidate)[0], candidate) for candidate in candidates)
    _, false_split, false_smooth = errors(angle)

    def distribution(values):
        if not values:
            return None
        return {name: float(value) for name, value in zip(
            ("min", "p25", "p50", "p75", "p90", "p95", "p99", "max"),
            np.percentile(values, [0, 25, 50, 75, 90, 95, 99, 100]))}

    metadata = {
        "schema_version": 1,
        "mode": "geometric",
        "method": "true_clear_then_smooth_by_upstream_continuity_angle",
        "angle_radians": angle,
        "angle_degrees": math.degrees(angle),
        "angle_derivation": "minimize false-split continuous edges (d>=theta) plus false-smooth authored-split edges (d<theta); ties choose smallest theta",
        "threshold_candidates": "zero plus smallest float32 representable angle strictly above every observed float64 dihedral; no arbitrary grid",
        "edge_domain": edge_domain,
        "continuity_tolerance_degrees": tolerance,
        "units": {"angle": "radians", "distribution": "degrees"},
        "selection": "all interior edges in the stated domain; no region mask, outlier trimming, welding, or hand-picked face indices",
        "upstream_counts": measurement["upstream_counts"],
        "all_shared_dihedral_degrees": distribution([record["dihedral_degrees"] for record in records]),
        "continuous_shared_dihedral_degrees": distribution([record["dihedral_degrees"] for record in selected]),
        "discontinuous_shared_dihedral_degrees": distribution([record["dihedral_degrees"] for record in records if not record["authored_continuous"]]),
        "maximum_endpoint_authored_mismatch_degrees": distribution([record["maximum_endpoint_authored_mismatch_degrees"] for record in records]),
        "classification_errors": {"false_split": false_split, "false_smooth": false_smooth,
            "total": total_error, "false_split_fraction_of_continuous": false_split/len(selected),
            "false_smooth_fraction_of_split": false_smooth/(len(records)-len(selected)) if len(records)>len(selected) else None,
            "total_fraction_of_edges": total_error/len(records)},
        "continuous_outliers_over_90_degrees": [record for record in selected if record["dihedral_degrees"] > 90],
        "limitation": "A single dihedral threshold cannot reproduce arbitrary authored corner normals or smooth across unwelded seams. It changes shading everywhere; untouched-region authored-normal equality is not claimed.",
    }
    return metadata, records


def clear_custom_normals(mesh):
    """Remove the layer with Blender's public operator, without a mesh rebuild.

    Zero vectors passed to normals_split_custom_set do not delete custom data.
    A temporary object supplies the required operator context for this Mesh API.
    """
    import bpy

    before = bool(mesh.has_custom_normals)
    if not before:
        return {"had_custom_normals": False, "has_custom_normals": False,
                "operator": None}
    if bpy.context.mode != "OBJECT":
        raise ValueError("Geometric normal clearing requires Blender Object Mode")
    temporary = bpy.data.objects.new("ShellNormalClearTemporary", mesh)
    bpy.context.scene.collection.objects.link(temporary)
    previous_active = bpy.context.view_layer.objects.active
    try:
        bpy.context.view_layer.objects.active = temporary
        with bpy.context.temp_override(object=temporary, active_object=temporary,
                                       selected_objects=[temporary], selected_editable_objects=[temporary]):
            result = bpy.ops.mesh.customdata_custom_splitnormals_clear()
        mesh.update()
        if result != {"FINISHED"} or mesh.has_custom_normals:
            raise RuntimeError("Blender did not remove the mesh's custom-normal layer")
    finally:
        bpy.context.view_layer.objects.active = previous_active
        bpy.data.objects.remove(temporary, do_unlink=True)
    return {"had_custom_normals": before, "has_custom_normals": False,
            "operator": "bpy.ops.mesh.customdata_custom_splitnormals_clear"}


def geometric_corner_normals(mesh):
    """Read automatic normals, replacing only undefined corners by face normals.

    The returned float64 array is suitable for a raw-attribute writer. Reading
    this array leaves Blender's truly cleared mesh free of custom-normal data;
    it avoids quantizing all other corners through Blender's custom-normal API.
    """
    import numpy as np

    normals = np.array([tuple(corner.vector) for corner in mesh.corner_normals], dtype=float)
    invalid = ~np.isfinite(normals).all(axis=1) | (np.linalg.norm(normals, axis=1) == 0)
    fallback = []
    for polygon in mesh.polygons:
        for loop_index in polygon.loop_indices:
            if not invalid[loop_index]:
                continue
            normal = np.array(polygon.normal, dtype=float)
            if not np.isfinite(normal).all() or np.linalg.norm(normal) == 0:
                raise ValueError("Undefined geometric corner also has undefined incident face normal")
            normals[loop_index] = normal/np.linalg.norm(normal)
            fallback.append({"loop": loop_index, "polygon": polygon.index,
                             "vertex": mesh.loops[loop_index].vertex_index})
    return normals, {"fallback_corner_count": len(fallback), "fallback_corners": fallback,
                     "fallback_rule": "only zero or nonfinite automatic corner normals use their incident polygon's normalized geometric normal",
                     "mesh_custom_normal_layer_recreated": False}


def apply_geometric_normals(mesh, *, mode="current", angle_radians=None,
                            upstream_mesh=None, continuity_tolerance_degrees=0.01):
    """Select unchanged current shading or the explicitly requested N2 field.

    Pass the derived angle directly, or provide the upstream authored Mesh. This
    changes only custom normals, face smoothness, and sharp-edge flags. Blender's
    automatic corner normals are angle-weighted within each resulting smooth fan.
    """
    if mode == "current":
        return {"mode": "current", "changed": False}
    if mode != "geometric":
        raise ValueError("Normal mode must be 'current' or 'geometric'")
    metadata = None
    if angle_radians is None:
        if upstream_mesh is None:
            raise ValueError("Geometric normal mode needs a measured angle or upstream authored mesh")
        metadata, _ = derive_smoothing_angle(upstream_mesh, continuity_tolerance_degrees)
        angle_radians = metadata["angle_radians"]
    angle = float(angle_radians)
    if not math.isfinite(angle) or not 0 <= angle <= math.pi:
        raise ValueError("Geometric smoothing angle must be finite and within [0,pi]")
    cleared = clear_custom_normals(mesh)
    mesh.shade_smooth()
    mesh.set_sharp_from_angle(angle=angle)
    mesh.update()
    _, fallback = geometric_corner_normals(mesh)
    return {"mode": mode, "changed": True, "angle_radians": angle,
            "angle_degrees": math.degrees(angle), "clear": cleared,
            "sharp_edges": sum(bool(edge.use_edge_sharp) for edge in mesh.edges),
            "corner_normal_output": fallback,
            "derivation": metadata}

# Preserved from src/xbox_gamepad_physics/builders/shell_correction/normals_correspondence.py
"""Opt-in source-coordinate capture and authored-normal frame transport.

Capture follows the existing correction's own deformation/cut interpolation.
It does not infer source points by spatially projecting the corrected surface.
Default mode remains current; candidate fields never modify asset geometry.
"""
from collections import defaultdict
import numpy as np

SOURCE_POSITION = "normal_source_position"
SOURCE_FACE = "normal_source_face"


def capture_source_coordinates(mesh):
    """Initialize a source parameter point for every corner before deformation."""
    points = np.asarray([tuple(mesh.vertices[loop.vertex_index].co) for loop in mesh.loops],
                        dtype=np.float32)
    position = mesh.attributes.new(SOURCE_POSITION, "FLOAT_VECTOR", "CORNER")
    position.data.foreach_set("vector", points.reshape(-1))
    face = mesh.attributes.new(SOURCE_FACE, "INT", "FACE")
    face.data.foreach_set("value", np.arange(len(mesh.polygons), dtype=np.int32))


def triangle_key(points):
    return min(tuple(np.roll(points, -shift, axis=0).reshape(-1)) for shift in range(3))


def body_arrays(path):
    from xbox_gamepad_physics.builders.shell_correction.glb import read, primitive_arrays
    document, binary = read(path)
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    attributes, indices = primitive_arrays(document, binary, body["primitives"][0])
    return attributes, indices.reshape(-1, 3)


def transport_normals(upstream, current, correspondence, geometric_normals, *, mode="current",
                      return_corners=True):
    """Return the exact corner field for lossless C3-2 normal encoding.

    Source tangent = longest edge of the recorded original triangle. Its image
    is derived from the affine surface correspondence; target bitangent and
    geometric normal complete a right-handed orthonormal frame. This transports
    an artistic shading direction without inventing normal-direction stretch.
    """
    baseline, indices = body_arrays(current)
    if mode == "current":
        return baseline["NORMAL"].copy(), {"mode": "current"}
    if mode != "correspondence":
        raise ValueError(f"Unknown correspondence-normal mode: {mode}")
    if not return_corners:
        raise ValueError("C3-2 correspondence normals require lossless corner encoding, not averaging")
    authored, source_indices = body_arrays(upstream)
    fallback = np.asarray(geometric_normals, dtype=np.float32)
    if fallback.shape == baseline["NORMAL"].shape:
        fallback_corners = fallback[indices]
    elif fallback.shape in ((indices.size, 3), (*indices.shape, 3)):
        fallback_corners = fallback.reshape(*indices.shape, 3)
    else:
        raise ValueError("Geometric fallback must use the current vertex or triangle-corner domain")
    with np.load(correspondence, allow_pickle=False) as archive:
        replay_positions = archive["positions"]
        replay_source = archive["source_positions"]
        replay_faces = archive["source_faces"]
        source_triangles = archive["original_triangles"]
    # Match the replay to the current geometry, never by NORMAL/TANGENT.
    replay = defaultdict(list)
    for index, triangle in enumerate(replay_positions):
        replay[triangle_key(triangle)].append(index)
    upstream_faces = defaultdict(list)
    for index, triangle in enumerate(source_indices):
        upstream_faces[triangle_key(authored["POSITION"][triangle])].append(index)
    source_face_map = {}
    for index, triangle in enumerate(source_triangles):
        candidates = upstream_faces.get(triangle_key(triangle), [])
        choices = []
        for source_index in candidates:
            original = source_indices[source_index]
            for shift in range(3):
                aligned = np.roll(original, -shift)
                if np.array_equal(authored["POSITION"][aligned], triangle):
                    choices.append(aligned)
        if len(choices) == 1:
            source_face_map[index] = choices[0]

    pins = defaultdict(set)
    untouched = []
    fallback_faces = []
    transported_faces = []
    source_residuals = []
    corner_field = []
    for triangle_index, triangle in enumerate(indices):
        target = baseline["POSITION"][triangle].astype(np.float64)
        authored_matches = []
        for source_index in upstream_faces.get(triangle_key(target), []):
            for shift in range(3):
                old = np.roll(source_indices[source_index], -shift)
                if np.array_equal(authored["POSITION"][old], target):
                    authored_matches.append(old)
        if len(authored_matches) == 1:
            untouched.append(triangle_index)
            directions = authored["NORMAL"][authored_matches[0]].copy()
            for vertex, normal in zip(triangle, directions):
                pins[int(vertex)].add(normal.tobytes())
        else:
            reason = None
            matches = []
            for replay_index in replay.get(triangle_key(target), []):
                for shift in range(3):
                    if np.array_equal(np.roll(replay_positions[replay_index], -shift, axis=0), target):
                        matches.append((replay_index, shift))
            if len(matches) != 1:
                reason = "replay_triangle_correspondence_unavailable_or_ambiguous"
            else:
                replay_index, shift = matches[0]
                source_face = int(replay_faces[replay_index])
                original = source_face_map.get(source_face)
                if original is None:
                    reason = "recorded_source_face_has_no_exact_upstream_triangle"
                else:
                    q = np.roll(replay_source[replay_index], -shift, axis=0).astype(np.float64)
                    source = authored["POSITION"][original].astype(np.float64)
                    source_edges = np.column_stack((source[1]-source[0], source[2]-source[0]))
                    normal0 = np.cross(source_edges[:, 0], source_edges[:, 1])
                    source_length = np.linalg.norm(normal0)
                    normal1 = np.cross(target[1]-target[0], target[2]-target[0])
                    target_length = np.linalg.norm(normal1)
                    mapped = np.column_stack((q[1]-q[0], q[2]-q[0]))
                    if source_length == 0 or target_length == 0 or np.linalg.matrix_rank(mapped) < 2:
                        reason = "degenerate_source_or_correspondence_frame"
                    else:
                        normal0 /= source_length
                        normal1 /= target_length
                        sides = [(source[(k+1)%3]-source[k]) for k in range(3)]
                        tangent0 = max(sides, key=lambda value: np.linalg.norm(value))
                        tangent0 = tangent0 / np.linalg.norm(tangent0)
                        bitangent0 = np.cross(normal0, tangent0)
                        source_frame = np.column_stack((tangent0, bitangent0, normal0))
                        parameter_edges = source_frame[:, :2].T @ mapped
                        if np.linalg.matrix_rank(parameter_edges) < 2:
                            reason = "degenerate_parameter_frame"
                        else:
                            deformation = np.column_stack((target[1]-target[0], target[2]-target[0])) @ np.linalg.inv(parameter_edges)
                            tangent1 = deformation[:, 0]
                            tangent1 = tangent1 - normal1 * np.dot(normal1, tangent1)
                            tangent1 /= np.linalg.norm(tangent1)
                            bitangent1 = np.cross(normal1, tangent1)
                            target_frame = np.column_stack((tangent1, bitangent1, normal1))
                            bary = np.linalg.lstsq(source_edges, (q-source[0]).T, rcond=None)[0].T
                            bary = np.column_stack((1-bary.sum(axis=1), bary))
                            projected = bary @ source
                            residual = float(np.linalg.norm(projected-q, axis=1).max())
                            source_residuals.append(residual)
                            # This is the existing 1e-7 native-coordinate geometry
                            # comparison tolerance, not a new physical distance.
                            if residual > 1e-7 or np.any(bary < -1e-7) or np.any(bary > 1+1e-7):
                                reason = "recorded_point_outside_source_triangle_or_off_surface"
                            else:
                                sampled = bary @ authored["NORMAL"][original].astype(np.float64)
                                directions = sampled @ source_frame @ target_frame.T
                                lengths = np.linalg.norm(directions, axis=1)
                                if np.any(lengths == 0) or not np.isfinite(directions).all():
                                    reason = "undefined_transported_direction"
                                else:
                                    directions = directions / lengths[:, None]
                                    transported_faces.append(triangle_index)
            if reason is not None:
                directions = fallback_corners[triangle_index]
                fallback_faces.append({"triangle": triangle_index, "reason": reason})

        # C3-2 preserves these directions per corner. The writer duplicates
        # records instead of averaging directions at a preexisting index.
        corner_field.append(np.asarray(directions, dtype=np.float32))
    metadata = {"mode": mode, "untouched_triangles": untouched, "pinned_vertex_records": len(pins),
        "transported_triangles": transported_faces, "fallback_faces": fallback_faces,
        "fallback_reason_counts": {reason: sum(face["reason"] == reason for face in fallback_faces)
                                   for reason in sorted({face["reason"] for face in fallback_faces})},
        "source_face_exact_matches": len(source_face_map),
        "max_correspondence_source_residual_native": max(source_residuals, default=0.0),
        "untouched_record_normal_conflict_count": sum(len(values) > 1 for values in pins.values()),
        "returned_domain": "triangle_corners", "shared_record_projection_applied": False}
    returned = np.asarray(corner_field, dtype=np.float32)
    metadata["zero_result_corners"] = np.argwhere(np.linalg.norm(returned, axis=2) == 0).tolist()
    return returned, metadata

# Preserved from src/xbox_gamepad_physics/builders/shell_correction/normal_variants.py
"""Append a diagnostic NORMAL field without changing source geometry or defaults."""
import copy
import json
from pathlib import Path
import struct
import numpy as np

from xbox_gamepad_physics.builders.shell_correction.glb import read


def write_normal_candidate(source, output, normals=None, *, mode="current"):
    source, output = Path(source), Path(output)
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    if mode == "current":
        output.write_bytes(source.read_bytes())
        return output
    if mode not in ("correspondence", "geometric"):
        raise ValueError(f"Unknown normal candidate mode: {mode}")
    document, binary = read(source)
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    primitive = body["primitives"][0]
    count = document["accessors"][primitive["attributes"]["POSITION"]]["count"]
    values = np.asarray(normals, dtype="<f4")
    if values.shape != (count,3) or not np.isfinite(values).all():
        raise ValueError("Candidate NORMAL array must be finite and match the existing vertex-record domain")
    document = copy.deepcopy(document)
    data = bytearray(binary)
    while len(data)%4:
        data.append(0)
    offset = len(data)
    data.extend(np.ascontiguousarray(values).tobytes())
    document["bufferViews"].append({"buffer":0,"byteOffset":offset,"byteLength":values.nbytes,"target":34962})
    document["accessors"].append({"bufferView":len(document["bufferViews"])-1,"componentType":5126,
                                  "count":count,"type":"VEC3"})
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    body["primitives"][0]["attributes"]["NORMAL"] = len(document["accessors"])-1
    document["buffers"][0]["byteLength"] = len(data)
    encoded = json.dumps(document,separators=(",",":")).encode()
    encoded += b" "*((-len(encoded))%4)
    output.write_bytes(struct.pack("<III",0x46546C67,2,28+len(encoded)+len(data))
        +struct.pack("<II",len(encoded),0x4E4F534A)+encoded
        +struct.pack("<II",len(data),0x004E4942)+data)
    return output


def write_corner_normal_candidate(source, output, corner_normals, *, mode):
    """Encode a split corner field losslessly by duplicating attribute records.

    This is opt-in and must only be used when a caller's geometry gate explicitly
    permits representation changes with exact oriented-corner equivalence.
    Existing distinct records are never merged, and the original BIN is retained.
    """
    if mode not in ("correspondence", "geometric"):
        raise ValueError("Corner normal encoding requires an explicit candidate mode")
    from xbox_gamepad_physics.builders.shell_correction.glb import primitive_arrays
    source, output = Path(source), Path(output)
    if output.exists():
        raise FileExistsError(output)
    document, binary = read(source)
    body_index = next(index for index, mesh in enumerate(document["meshes"])
                      if mesh["name"].startswith("Controller Body"))
    primitive = document["meshes"][body_index]["primitives"][0]
    arrays, original_indices = primitive_arrays(document, binary, primitive)
    indices = original_indices.reshape(-1)
    values = np.asarray(corner_normals, dtype="<f4").reshape(-1, 3)
    if len(values) != len(indices) or not np.isfinite(values).all():
        raise ValueError("A finite candidate normal is required for each original indexed corner")
    rows = list(range(len(arrays["POSITION"])))
    normal_rows = [normal.copy() for normal in arrays["NORMAL"]]
    assigned = set()
    lookup = {}
    new_indices = []
    for old_index, normal in zip(indices, values):
        old_index = int(old_index)
        key = (old_index, normal.tobytes())
        if key not in lookup:
            if old_index not in assigned:
                assigned.add(old_index)
                target = old_index
                normal_rows[target] = normal.copy()
            else:
                target = len(rows)
                rows.append(old_index)
                normal_rows.append(normal.copy())
            lookup[key] = target
        new_indices.append(lookup[key])
    changed = {key: np.ascontiguousarray(value[rows]) for key, value in arrays.items()}
    changed["NORMAL"] = np.asarray(normal_rows, dtype="<f4")
    changed["indices"] = np.asarray(new_indices, dtype="<u4").reshape(-1, 1)
    document = copy.deepcopy(document)
    data = bytearray(binary)
    references = {}
    for key, array in changed.items():
        while len(data)%4:
            data.append(0)
        offset = len(data)
        data.extend(array.tobytes())
        document["bufferViews"].append({"buffer":0,"byteOffset":offset,"byteLength":array.nbytes,
                                        "target":34963 if key=="indices" else 34962})
        old_reference = primitive["indices"] if key=="indices" else primitive["attributes"][key]
        accessor = copy.deepcopy(document["accessors"][old_reference])
        accessor["bufferView"] = len(document["bufferViews"])-1
        accessor.pop("byteOffset",None)
        accessor["count"] = len(array)
        if key=="indices":
            accessor["componentType"] = 5125
        document["accessors"].append(accessor)
        references[key] = len(document["accessors"])-1
    result = document["meshes"][body_index]["primitives"][0]
    result["attributes"] = {key:references[key] for key in arrays}
    result["indices"] = references["indices"]
    while len(data)%4:
        data.append(0)
    document["buffers"][0]["byteLength"] = len(data)
    encoded = json.dumps(document,separators=(",",":")).encode()
    encoded += b" "*((-len(encoded))%4)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_bytes(struct.pack("<III",0x46546C67,2,28+len(encoded)+len(data))
        +struct.pack("<II",len(encoded),0x4E4F534A)+encoded
        +struct.pack("<II",len(data),0x004E4942)+data)
    return {"original_vertex_records":len(arrays["POSITION"]),"candidate_vertex_records":len(rows),
            "duplicated_vertex_records":len(rows)-len(arrays["POSITION"]),
            "encoding":"lossless corner-normal record splits; no old-record merging"}

# Preserved from src/xbox_gamepad_physics/builders/shell_correction/normals_proxy.py
"""Opt-in exact-position proxy normal fields for C3-3.

Only a temporary geometry-only mesh is welded. Original polygons, corner data,
positions, UVs, material bindings, and normal data are never changed here.
"""
import math


def _edge_key(mesh, vertices):
    return tuple(sorted(tuple(mesh.vertices[index].co) for index in vertices))


def _component_count(mesh):
    parent = list(range(len(mesh.vertices)))

    def root(vertex):
        while parent[vertex] != vertex:
            parent[vertex] = parent[parent[vertex]]
            vertex = parent[vertex]
        return vertex

    for edge in mesh.edges:
        a, b = edge.vertices
        parent[root(a)] = root(b)
    return len({root(vertex) for vertex in range(len(parent))})


def proxy_corner_normals(working_mesh, *, mode="current", upstream_mesh=None,
                         angle_radians=0.9355205297470093,
                         continuity_tolerance_degrees=0.01):
    """Return (corner normals, metadata), without modifying the supplied mesh.

    ``current`` returns (None, no-op metadata). ``geometric_proxy`` computes N2w
    on a fresh mesh with exactly equal local vertex-position tuples identified.
    ``upstream_proxy`` computes N2wu: on unambiguous two-face proxy edges, exact
    upstream endpoint matches override the angle rule with authored continuity.
    All other edges retain Blender's angle-rule result. The input meshes must
    already use the same object-local basis; no transforms or snapping occur.
    """
    if mode == "current":
        return None, {"mode": mode, "changed": False}
    if mode not in ("geometric_proxy", "upstream_proxy"):
        raise ValueError("Proxy normal mode must be current, geometric_proxy, or upstream_proxy")
    angle = float(angle_radians)
    if not math.isfinite(angle) or not 0 <= angle <= math.pi:
        raise ValueError("Proxy smoothing angle must be finite and within [0,pi]")
    if mode == "upstream_proxy" and upstream_mesh is None:
        raise ValueError("Upstream proxy mode needs the upstream authored mesh")

    import bpy
    import numpy as np

    try:
        from .test_shell_correction_normals_legacy import (apply_geometric_normals, measure_authored_edge_continuity,
                                        geometric_corner_normals)
    except ImportError:
        from test_shell_correction_normals_legacy import (apply_geometric_normals, measure_authored_edge_continuity,
                                        geometric_corner_normals)

    positions = {}
    unique = []
    original_to_proxy = []
    for vertex in working_mesh.vertices:
        point = tuple(vertex.co)
        if point not in positions:
            positions[point] = len(unique)
            unique.append(point)
        original_to_proxy.append(positions[point])
    faces = [[original_to_proxy[index] for index in polygon.vertices]
             for polygon in working_mesh.polygons]
    proxy = bpy.data.meshes.new("ShellExactPositionNormalProxy")
    try:
        proxy.from_pydata(unique, [], faces)
        proxy.update()
        if len(proxy.polygons) != len(working_mesh.polygons) or len(proxy.loops) != len(working_mesh.loops):
            raise ValueError("Exact-position proxy could not preserve the input polygon/corner domain")
        operation = apply_geometric_normals(proxy, mode="geometric", angle_radians=angle)
        edge_faces = [[] for _ in proxy.edges]
        for polygon in proxy.polygons:
            for loop_index in polygon.loop_indices:
                edge_faces[proxy.loops[loop_index].edge_index].append(polygon.index)

        labels = {}
        upstream_report = None
        if mode == "upstream_proxy":
            upstream_report, records = measure_authored_edge_continuity(
                upstream_mesh, continuity_tolerance_degrees, edge_domain="geometric")
            for record in records:
                key = _edge_key(upstream_mesh, record["vertices"])
                if key in labels:
                    raise ValueError("Upstream geometric edge has ambiguous authored continuity labels")
                labels[key] = record

        matched_smooth = matched_sharp = overridden = 0
        records = []
        for edge in proxy.edges:
            incident = edge_faces[edge.index]
            theta_sharp = bool(edge.use_edge_sharp)
            interior = len(incident) == 2 and incident[0] != incident[1]
            upstream = labels.get(_edge_key(proxy, edge.vertices)) if interior else None
            if upstream is not None:
                edge.use_edge_sharp = not upstream["authored_continuous"]
                matched_smooth += int(upstream["authored_continuous"])
                matched_sharp += int(not upstream["authored_continuous"])
                overridden += int(bool(edge.use_edge_sharp) != theta_sharp)
            record = {
                "proxy_edge": edge.index, "proxy_vertices": list(edge.vertices),
                "local_endpoint_positions": [list(point) for point in _edge_key(proxy, edge.vertices)],
                "incident_polygons": incident,
                "domain": "interior" if interior else ("open" if len(incident) == 1 else "nonmanifold"),
                "theta_sharp": theta_sharp,
                "final_sharp": bool(edge.use_edge_sharp),
                "rule": "upstream_authored_continuity" if upstream is not None else "theta",
            }
            if upstream is not None:
                record["upstream"] = upstream
            records.append(record)
        proxy.update()
        field, fallback = geometric_corner_normals(proxy)
        output = np.empty((len(working_mesh.loops), 3), dtype=np.float32)
        for original_polygon, proxy_polygon in zip(working_mesh.polygons, proxy.polygons):
            if tuple(proxy_polygon.vertices) != tuple(original_to_proxy[index] for index in original_polygon.vertices):
                raise ValueError("Exact-position proxy changed polygon corner order")
            for original_loop, proxy_loop in zip(original_polygon.loop_indices, proxy_polygon.loop_indices):
                output[original_loop] = field[proxy_loop]

        interior_count = sum(record["domain"] == "interior" for record in records)
        report = {
            "schema_version": 1, "mode": mode, "changed": True,
            "definition": "temporary geometry-only proxy welded by exact float position tuple; automatic angle-weighted normals transferred by polygon/corner identity; input mesh is never changed",
            "coordinate_basis": "supplied object-local coordinates, unchanged between upstream and working mesh",
            "weld_tolerance": None,
            "weld_tolerance_reason": "No tolerance, rounding, or distance-based merge; exact tuple equality only",
            "angle_radians": angle, "angle_degrees": math.degrees(angle),
            "continuity_tolerance_degrees": float(continuity_tolerance_degrees),
            "original": {"vertices": len(working_mesh.vertices), "edges": len(working_mesh.edges),
                         "polygons": len(working_mesh.polygons), "corners": len(working_mesh.loops),
                         "components": _component_count(working_mesh)},
            "proxy": {"vertices": len(proxy.vertices), "edges": len(proxy.edges),
                      "polygons": len(proxy.polygons), "corners": len(proxy.loops),
                      "components": _component_count(proxy),
                      "vertices_identified_by_exact_position": len(working_mesh.vertices)-len(proxy.vertices),
                      "interior_edges": interior_count,
                      "open_edges": sum(record["domain"] == "open" for record in records),
                      "nonmanifold_edges": sum(record["domain"] == "nonmanifold" for record in records),
                      "theta_sharp_edges": sum(record["theta_sharp"] for record in records),
                      "final_sharp_edges": sum(record["final_sharp"] for record in records),
                      "has_custom_normals": bool(proxy.has_custom_normals)},
            "edge_rule_counts": {
                "upstream_matched_smooth": matched_smooth,
                "upstream_matched_sharp": matched_sharp,
                "upstream_matched_total": matched_smooth+matched_sharp,
                "theta_unmatched_interior": interior_count-matched_smooth-matched_sharp,
                "overrides_differing_from_theta": overridden,
            },
            "upstream_label_domain": upstream_report,
            "geometric_operation": operation, "fallback": fallback,
            "edges": records,
            "output_domain": "input polygon/corner order; no projection into a shared vertex-record normal",
            "limitations": "Proxy welding is a temporary shading-domain hypothesis, not an adopted physical weld. Boundary/nonmanifold edges receive no invented two-sided upstream label. No geometry or normal values are filled by proximity.",
        }
        return output, report
    finally:
        bpy.data.meshes.remove(proxy)
