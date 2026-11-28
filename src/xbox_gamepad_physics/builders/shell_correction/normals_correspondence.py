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
    from .glb import read, primitive_arrays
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
