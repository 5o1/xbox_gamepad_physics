# SPDX-License-Identifier: MIT
"""Zero-displacement boundary pinch splitting from Task A original MIT code."""
import numpy as np
import trimesh

def boundary_data(mesh):
    edges = np.asarray(mesh.edges)
    unique, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0,
                                        return_inverse=True, return_counts=True)
    boundary = edges[counts[inverse] == 1]
    vertices, degree = np.unique(boundary, return_counts=True)
    return boundary, vertices, degree, counts


def incident_fans(faces, vertex):
    """Connected components of incident faces through edges containing vertex."""
    incident = np.flatnonzero(np.any(faces == vertex, axis=1))
    adjacent = {int(i): set() for i in incident}
    neighbour_faces = {}
    for index in incident:
        for neighbour in faces[index]:
            if neighbour != vertex:
                neighbour_faces.setdefault(int(neighbour), []).append(int(index))
    for uses in neighbour_faces.values():
        for first in uses:
            adjacent[first].update(uses)
    pending = set(adjacent)
    fans = []
    while pending:
        stack = [min(pending)]
        fan = []
        while stack:
            index = stack.pop()
            if index in pending:
                pending.remove(index)
                fan.append(index)
                stack.extend(sorted(adjacent[index], reverse=True))
        fans.append(sorted(fan))
    return sorted(fans, key=lambda fan: fan[0])


def split_pinches(mesh):
    """Duplicate each branched-boundary vertex per disconnected incident fan.

    The first fan keeps the old vertex. Other fans receive exact coordinate
    copies. Face order and coordinate positions are unchanged. A connected
    incident fan with a still-branched boundary is reported, not edited further.
    """
    faces = np.asarray(mesh.faces).copy()
    vertices = mesh.vertices.tolist()
    _, boundary_vertices, degree, counts = boundary_data(mesh)
    records = []
    for vertex in sorted(boundary_vertices[degree > 2].tolist()):
        fans = incident_fans(np.asarray(mesh.faces), vertex)
        copies = []
        for fan_index, fan in enumerate(fans):
            if fan_index == 0:
                new_vertex = vertex
            else:
                new_vertex = len(vertices)
                vertices.append(mesh.vertices[vertex].tolist())
                selected = faces[fan].copy()
                selected[selected == vertex] = new_vertex
                faces[fan] = selected
            copies.append({"vertex": int(new_vertex), "incident_faces": fan})
        records.append({"original_vertex": int(vertex),
                        "coordinate_m": mesh.vertices[vertex].tolist(),
                        "incident_fan_count": len(fans), "copies": copies})
    result = trimesh.Trimesh(vertices, faces, process=False)
    _, after_vertices, after_degree, after_counts = boundary_data(result)
    metadata = {
        "algorithm": "split branched-boundary vertex by disconnected incident face fans",
        "tie_order": "original vertex ascending; fans by minimum incident face",
        "geometry_threshold": None,
        "coordinate_displacement_m": 0.0,
        "input_faces": len(mesh.faces), "output_faces": len(result.faces),
        "vertices_duplicated": len(result.vertices) - len(mesh.vertices),
        "split_vertices": records,
        "input_nonmanifold_edges": int(np.count_nonzero(counts > 2)),
        "remaining_branched_vertices": after_vertices[after_degree > 2].tolist(),
        "output_nonmanifold_edges": int(np.count_nonzero(after_counts > 2)),
    }
    return result, metadata

