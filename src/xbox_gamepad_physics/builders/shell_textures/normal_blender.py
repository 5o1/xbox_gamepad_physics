"""Bake-only bend weights and explicit rank-one source tangent frames."""
import math

import numpy as np


def _correction_curve(values):
    """Reconstruct only the data-bound design curve, not the correction stage.

    Coefficient names retain the correction-data schema's historical literal
    handles. The operation order matches the reviewed `_bend_curve` exactly.
    This local implementation participates in this stage's own fingerprint.
    """
    start, length, alpha = values['BEND_S0'], values['BEND_L'], values['BEND_ALPHA']
    count = values['literal_L125_C18']
    angle = math.pi / values['literal_L126_C18'] - alpha
    curvature = angle * math.pi / (values['literal_L126_C54'] * length)
    points, angles = [start], [values['literal_L126_C91']]
    y, z = start
    for i in range(values['literal_L127_C19'], count):
        s0 = length * (i - values['literal_L128_C31']) / (count - values['literal_L128_C41'])
        s1 = length * i / (count - values['literal_L128_C63'])
        t0 = curvature * length / math.pi * (values['literal_L129_C36'] - math.cos(math.pi * s0 / length))
        t1 = curvature * length / math.pi * (values['literal_L129_C98'] - math.cos(math.pi * s1 / length))
        distance = s1 - s0
        y += distance * (math.sin(t0) + math.sin(t1)) / values['literal_L130_C60']
        z -= distance * (math.cos(t0) + math.cos(t1)) / values['literal_L130_C101']
        points.append((y, z))
        angles.append(t1)
    y, z = points[-values['literal_L131_C16']]
    for i in range(values['literal_L132_C19'], values['literal_L132_C22']):
        yy = y + values['literal_L133_C17'] * i / values['literal_L133_C28']
        points.append((yy, z - (yy - y) * math.tan(alpha)))
        angles.append(angles[-values['literal_L133_C102']])
    return points, angles


def current_profile(values, settings):
    """Reproduce the prototype profile using version-resolved correction values."""
    curve, _ = _correction_curve(values)
    points = np.array(curve)
    cumulative = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    polyline = np.array(values['BEND_POLY'], float)
    feather = settings['normal_filter']['feather_mm']
    lengths = np.linalg.norm(np.diff(polyline, axis=0), axis=1)
    polyline_arc = np.r_[0, np.cumsum(lengths)]
    end = polyline_arc[-1]
    start_arc = cumulative[np.argmin(np.sum((points - polyline[0]) ** 2, axis=1))]
    end_arc = cumulative[np.argmin(np.sum((points - polyline[-1]) ** 2, axis=1))]

    def curve_at(station):
        return np.stack([np.interp(station, cumulative, points[:, k]) for k in (0, 1)], axis=-1)

    knots = np.array([0, polyline_arc[1], end])
    pin = curve_at(start_arc + knots / end * (end_arc - start_arc)) - polyline[[0, 1, -1]]
    # This is the prototype's normal-filter profile sampling, not a correction
    # parameter or new measured physical quantity.
    stations = np.unique(np.r_[np.linspace(-feather, end + feather, 6001),
                                polyline_arc[1], end])
    clipped = np.clip(stations, 0, end)
    profile = curve_at(start_arc + clipped / end * (end_arc - start_arc)) - np.stack(
        [np.interp(clipped, knots, pin[:, k]) for k in (0, 1)], axis=-1)
    core = (stations >= 0) & (stations <= end)
    core_ids = np.flatnonzero(core)
    tangent = np.gradient(profile[core], stations[core], axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    for mask, endpoint in ((stations < 0, 0), (stations > end, -1)):
        if np.any(mask):
            profile[mask] = (profile[core_ids[endpoint]] +
                             (stations[mask] - (0 if endpoint == 0 else end))[:, None] *
                             tangent[endpoint])
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(profile, axis=0), axis=1))]
    r_arc = np.interp(polyline_arc[1], stations, arc)
    q_arc = np.interp(end, stations, arc)
    tangent = np.gradient(profile, arc, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    return profile, arc, tangent, float(r_arc), float(q_arc)


def _cosine_gate(value, full, zero):
    if value <= full:
        return 1.
    if value >= zero:
        return 0.
    return .5 * (1 + math.cos(math.pi * (value - full) / (zero - full)))


def apply_bend_weight(ob, values, settings, scale_mm, attribute_name='BendWeight'):
    from mathutils import Vector

    mesh = ob.data
    profile, arc, tangent, r_arc, q_arc = current_profile(values, settings)
    feather = settings['normal_filter']['feather_mm']
    # These values are the correction function's actual data-bound defaults.
    distance_full = values['literal_L156_C35']
    alignment_degrees = values['literal_L156_C44']
    x_full = values['literal_L156_C56']
    rotation = ob.matrix_world.to_3x3()
    positions = [scale_mm * (ob.matrix_world @ vertex.co) for vertex in mesh.vertices]
    attribute = mesh.attributes.get(attribute_name) or mesh.attributes.new(attribute_name, 'FLOAT', 'CORNER')
    weights = []
    for polygon in mesh.polygons:
        face_normal = (rotation @ polygon.normal).normalized()
        for loop in polygon.loop_indices:
            point = positions[mesh.loops[loop].vertex_index]
            yz = np.array([point.y, point.z])
            nearest = int(np.argmin(np.sum((profile - yz) ** 2, axis=1)))
            distance = float(np.linalg.norm(profile[nearest] - yz))
            normal = Vector((0., float(tangent[nearest, 1]), float(-tangent[nearest, 0])))
            aligned = face_normal.dot(normal) >= math.cos(math.radians(alignment_degrees))
            axial = max(r_arc - arc[nearest], arc[nearest] - q_arc, 0.)
            weight = (_cosine_gate(axial, 0., feather) *
                      _cosine_gate(abs(point.x), x_full, x_full + feather) *
                      _cosine_gate(distance, distance_full, distance_full + feather)) if aligned else 0.
            attribute.data[loop].value = float(weight)
            weights.append(weight)
    return {
        'attribute': attribute_name, 'domain': 'CORNER',
        'positive_corners': sum(weight > 0 for weight in weights),
        'full_weight_corners': sum(weight >= 1 - 1e-7 for weight in weights),
        'total_corners': len(weights), 'maximum_weight': max(weights, default=0.),
        'feather_mm': feather, 'profile_R_arc_mm': r_arc, 'profile_Q_arc_mm': q_arc,
        'band_arc_length_mm': q_arc - r_arc, 'x_full_mm': x_full,
        'profile_distance_full_mm': distance_full,
        'face_alignment_degrees': alignment_degrees,
    }


def attach_bake_attributes(ob, values, settings, scale_mm):
    """Add the exact reviewed source-frame continuation without changing inputs."""
    from mathutils import Vector, kdtree

    mesh = ob.data
    mesh.calc_loop_triangles()
    mesh.calc_tangents(uvmap=settings['source_uv'])
    uv = np.array([item.uv[:] for item in mesh.uv_layers[settings['source_uv']].data])
    triangles = np.array([triangle.loops[:] for triangle in mesh.loop_triangles])
    loop_vertex = np.array([loop.vertex_index for loop in mesh.loops])
    positions = np.array([tuple(ob.matrix_world @ vertex.co) for vertex in mesh.vertices])
    normal_matrix = ob.matrix_world.to_3x3().inverted().transposed()
    normals = np.array([tuple((normal_matrix @ Vector(item.vector)).normalized())
                        for item in mesh.corner_normals])
    signs = np.array([loop.bitangent_sign for loop in mesh.loops])
    points, triangle_uv = positions[loop_vertex[triangles]], uv[triangles]
    determinant = np.linalg.det(np.stack([triangle_uv[:, 1] - triangle_uv[:, 0],
                                         triangle_uv[:, 2] - triangle_uv[:, 0]], axis=1))
    degenerate = abs(determinant) < 1e-16
    centers = points.mean(1)
    average_normal = normals[triangles].mean(1)
    average_normal /= np.linalg.norm(average_normal, axis=1, keepdims=True)
    valid = np.flatnonzero(~degenerate)
    if not len(valid):
        raise ValueError('Source correspondence has no valid tangent-frame neighbor')
    tree = kdtree.KDTree(len(valid))
    for index in valid:
        tree.insert(Vector(centers[index]), int(index))
    tree.balance()
    tangent = np.zeros((len(mesh.loops), 3))
    bitangent = tangent.copy()
    frame_normal = normals.copy()
    flag = np.zeros(len(mesh.loops))
    rows, unresolved, ambiguities = [], [], []
    # Numeric tie distance is inherited from the correction's seam-repair data.
    tie_mm = values['literal_L887_C64']
    for index in np.flatnonzero(degenerate):
        edges = np.stack([points[index, 1] - points[index, 0],
                          points[index, 2] - points[index, 0]], axis=1)
        gram = edges.T @ edges
        delta_uv = triangle_uv[index, 1:] - triangle_uv[index, 0]
        _, singular, axes = np.linalg.svd(delta_uv)
        axis = axes[0]
        delta = delta_uv @ axis
        if np.linalg.det(gram) <= 1e-24 or singular[0] <= 1e-12:
            unresolved.append({'triangle': int(index), 'reason': 'Rank-zero source UV or degenerate geometry'})
            continue
        gradient = edges @ np.linalg.solve(gram, delta)
        neighbors = tree.find_n(Vector(centers[index]), min(64, len(valid)))
        same = [item for item in neighbors if float(average_normal[item[1]] @ average_normal[index]) > 0]
        if not same:
            unresolved.append({'triangle': int(index), 'reason': 'No same-normal-hemisphere source neighbor'})
            continue
        same.sort(key=lambda item: (item[2], item[1]))
        neighbor = int(same[0][1])
        sign = float(np.sign(np.median(signs[triangles[neighbor]])))
        if sign == 0:
            unresolved.append({'triangle': int(index), 'reason': 'Neighbor has ambiguous Mikk sign'})
            continue
        ties = [item for item in same if abs(item[2] - same[0][2]) * scale_mm <= tie_mm]
        tie_signs = {float(np.sign(np.median(signs[triangles[item[1]]]))) for item in ties}
        if len(tie_signs) > 1:
            ambiguities.append({'triangle': int(index), 'nearest_distance_mm': float(same[0][2] * scale_mm),
                                'candidate_signs': sorted(tie_signs)})
        for loop in triangles[index]:
            direction = gradient - frame_normal[loop] * (gradient @ frame_normal[loop])
            length = np.linalg.norm(direction)
            if length <= 1e-12:
                unresolved.append({'triangle': int(index), 'reason': 'Zero tangent-plane projected source gradient'})
                continue
            direction /= length
            orthogonal = np.cross(frame_normal[loop], direction) * sign
            tangent[loop] = axis[0] * direction - axis[1] * orthogonal
            bitangent[loop] = axis[1] * direction + axis[0] * orthogonal
            flag[loop] = 1
        rows.append({
            'triangle': int(index), 'source_neighbor_triangle': neighbor,
            'source_neighbor_distance_mm': float(same[0][2] * scale_mm),
            'source_neighbor_mikk_sign': sign,
            'source_U_range': float(np.ptp(triangle_uv[index, :, 0])),
            'source_V_range': float(np.ptp(triangle_uv[index, :, 1])),
            'source_principal_UV_direction': axis.tolist(),
            'source_UV_singular_values': singular.tolist(),
        })
    if unresolved:
        raise ValueError(f'Unresolved source-UV rank-one frames: {unresolved}')
    # Capture arrays before adding attributes: RNA layer storage may reallocate.
    for name, kind, array in [('SourceUVDegenerate', 'FLOAT', flag),
                              ('SourceFallbackT', 'FLOAT_VECTOR', tangent),
                              ('SourceFallbackB', 'FLOAT_VECTOR', bitangent),
                              ('SourceFallbackN', 'FLOAT_VECTOR', frame_normal)]:
        old = mesh.attributes.get(name)
        if old:
            mesh.attributes.remove(old)
        attribute = mesh.attributes.new(name, kind, 'CORNER')
        if kind == 'FLOAT':
            for item, value in zip(attribute.data, array):
                item.value = float(value)
        else:
            for item, value in zip(attribute.data, array):
                item.vector = tuple(value)
    return {
        'bend_weight': apply_bend_weight(ob, values, settings, scale_mm),
        'source_uv_degenerate_triangles': int(degenerate.sum()),
        'rank_one_frames_resolved': len(rows), 'frame_rows': rows,
        'frame_sign_tie_ambiguities': ambiguities, 'unresolved': [],
        'fallback_definition': 'SVD rank-one source direction, custom normal and nearest same-hemisphere valid Mikk sign; a continuation convention, not recovered unique 2D correspondence.',
        'source_sign_tie_tolerance_mm': tie_mm,
    }
