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
