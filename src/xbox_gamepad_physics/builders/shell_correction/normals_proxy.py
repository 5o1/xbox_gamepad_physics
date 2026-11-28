"""Compute shell normals on an exact-position geometric proxy.

The proxy is temporary. Input polygons, positions, UVs, materials, flags, and
normal data remain unchanged; only the returned corner field is consumed.
"""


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


def compute_proxy_normals(working_mesh, upstream_mesh, *, continuity_tolerance_degrees=0.01):
    """Return float32 corner normals and their input-derived smoothing evidence.

    The smoothing angle is fitted from direct upstream authored edge continuity.
    Equal local position tuples identify proxy vertices, without a tolerance or
    snapping. The proxy preserves polygon/corner order, and Blender computes its
    angle-weighted automatic normals after sharpness is set by the fitted angle.
    Both inputs must use the same object-local basis.
    """
    import bpy
    import numpy as np

    from .normals_geometric import (apply_geometric_normals, derive_smoothing_angle,
                                    geometric_corner_normals)

    angle_evidence, _ = derive_smoothing_angle(upstream_mesh, continuity_tolerance_degrees)
    angle = angle_evidence["angle_radians"]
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
        operation = apply_geometric_normals(proxy, angle_radians=angle)
        field, fallback = geometric_corner_normals(proxy)
        output = np.empty((len(working_mesh.loops), 3), dtype=np.float32)
        for original_polygon, proxy_polygon in zip(working_mesh.polygons, proxy.polygons):
            if tuple(proxy_polygon.vertices) != tuple(original_to_proxy[index] for index in original_polygon.vertices):
                raise ValueError("Exact-position proxy changed polygon corner order")
            for original_loop, proxy_loop in zip(original_polygon.loop_indices, proxy_polygon.loop_indices):
                output[original_loop] = field[proxy_loop]
        incidence = [[] for _ in proxy.edges]
        for polygon in proxy.polygons:
            for loop_index in polygon.loop_indices:
                incidence[proxy.loops[loop_index].edge_index].append(polygon.index)
        return output, {
            "schema_version": 1,
            "method": "exact_position_proxy_angle_weighted_normals",
            "coordinate_basis": "supplied object-local coordinates shared by upstream and working mesh",
            "weld_tolerance": None,
            "weld_tolerance_reason": "Exact float position tuple equality only; no rounding or distance-based merge",
            "angle_radians": angle,
            "angle_degrees": angle_evidence["angle_degrees"],
            "angle_evidence": angle_evidence,
            "original": {"vertices": len(working_mesh.vertices), "edges": len(working_mesh.edges),
                         "polygons": len(working_mesh.polygons), "corners": len(working_mesh.loops),
                         "components": _component_count(working_mesh)},
            "proxy": {"vertices": len(proxy.vertices), "edges": len(proxy.edges),
                      "polygons": len(proxy.polygons), "corners": len(proxy.loops),
                      "components": _component_count(proxy),
                      "vertices_identified_by_exact_position": len(working_mesh.vertices)-len(proxy.vertices),
                      "interior_edges": sum(len(faces) == 2 and faces[0] != faces[1] for faces in incidence),
                      "open_edges": sum(len(faces) == 1 for faces in incidence),
                      "nonmanifold_edges": sum(len(faces) > 2 or (len(faces) == 2 and faces[0] == faces[1]) for faces in incidence),
                      "sharp_edges": sum(bool(edge.use_edge_sharp) for edge in proxy.edges),
                      "has_custom_normals": bool(proxy.has_custom_normals)},
            "geometric_operation": operation,
            "fallback": fallback,
            "output_domain": "input polygon/corner order, without averaging into vertex records",
        }
    finally:
        bpy.data.meshes.remove(proxy)
