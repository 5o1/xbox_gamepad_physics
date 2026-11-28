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

    from .normals_geometric import (apply_geometric_normals, measure_authored_edge_continuity,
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
