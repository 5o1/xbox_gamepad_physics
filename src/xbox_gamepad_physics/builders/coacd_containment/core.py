# SPDX-License-Identifier: MIT
"""Accepted A-6 H1: deterministic nearest-hull insertion of missed vertices."""
from __future__ import annotations

import numpy as np
import trimesh
from scipy.spatial import ConvexHull

from .proximity import robust_closest_point

TOLERANCE_M = 1e-5
CONVEXITY_RELATIVE_TOLERANCE = 1e-6


def signed_volume(vertices, faces):
    triangles = np.asarray(vertices)[faces] - np.asarray(vertices).mean(0)
    return float(np.einsum('ij,ij->i', triangles[:, 0],
                          np.cross(triangles[:, 1], triangles[:, 2])).sum() / 6)


def oriented_faces(points, convex):
    faces = convex.simplices.copy()
    triangles = points[faces]
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    flip = np.einsum('ij,ij->i', normal, convex.equations[:, :3]) < 0
    faces[flip] = faces[flip][:, [0, 2, 1]]
    return faces


class Hull:
    def __init__(self, vertices, faces, name='hull'):
        self.v = np.asarray(vertices, np.float64)
        self.f = np.asarray(faces, np.int64)
        self.name = name
        if (self.v.ndim != 2 or self.v.shape[1] != 3 or not np.isfinite(self.v).all()
                or self.f.ndim != 2 or self.f.shape[1] != 3 or not len(self.f)
                or np.any(self.f < 0) or np.any(self.f >= len(self.v))):
            raise ValueError('H1 requires finite hull vertices and valid triangular faces')
        self.q = ConvexHull(self.v)
        self.planes = self.q.equations.copy()
        self.volume = float(self.q.volume)
        self.stored_volume = signed_volume(self.v, self.f)
        self.extreme = self.v[self.q.vertices]
        self.distance_mesh = trimesh.Trimesh(self.v, oriented_faces(self.v, self.q), process=False)

    def residuals(self, points):
        return np.max(np.asarray(points) @ self.planes[:, :3].T + self.planes[:, 3], axis=1)

    def distances(self, points):
        points = np.atleast_2d(np.asarray(points, np.float64))
        result = np.zeros(len(points))
        outside = self.residuals(points) > 0
        if np.any(outside):
            result[outside] = robust_closest_point(self.distance_mesh, points[outside], chunk_size=1000)[1]
        return result

    def rebuild(self, extra_points):
        points = np.unique(np.vstack([self.v, np.atleast_2d(extra_points)]), axis=0)
        convex = ConvexHull(points)
        faces = oriented_faces(points, convex)
        used = np.sort(convex.vertices)
        remap = np.full(len(points), -1, int)
        remap[used] = np.arange(len(used))
        faces = remap[faces]
        faces = np.asarray([np.roll(face, -int(np.argmin(face))) for face in faces])
        faces = faces[np.lexsort((faces[:, 2], faces[:, 1], faces[:, 0]))]
        return Hull(points[used], faces, self.name)


def read_hulls(payload):
    """Read the shipped OBJ object order and exact float64 text coordinates."""
    vertices, groups = [], []
    current = {'name': 'hull_0', 'vertices': [], 'faces': []}
    for line in payload.decode('ascii').splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == 'o':
            if current['vertices'] or current['faces']:
                groups.append(current)
            current = {'name': line[2:].strip(), 'vertices': [], 'faces': []}
        elif fields[0] == 'v':
            current['vertices'].append(len(vertices))
            vertices.append([float(x) for x in fields[1:4]])
        elif fields[0] == 'f':
            if len(fields) != 4:
                raise ValueError('H1 supports only triangular OBJ faces')
            face = []
            for token in fields[1:]:
                index = int(token.split('/')[0])
                face.append(index - 1 if index > 0 else len(vertices) + index)
            current['faces'].append(face)
    if current['vertices'] or current['faces']:
        groups.append(current)
    if not groups:
        raise ValueError('H1 input OBJ contains no hulls')
    vertices = np.asarray(vertices, np.float64)
    hulls = []
    for group in groups:
        if not group['faces']:
            raise ValueError('H1 input OBJ object has no triangles')
        faces = np.asarray(group['faces'], np.int64)
        if np.any(faces < 0) or np.any(faces >= len(vertices)):
            raise ValueError('H1 input OBJ face index is out of range')
        used = np.unique(np.r_[group['vertices'], faces.reshape(-1)]).astype(np.int64)
        remap = np.full(len(vertices), -1, int)
        remap[used] = np.arange(len(used))
        hulls.append(Hull(vertices[used], remap[faces], group['name']))
    return hulls


def obj_bytes(hulls):
    """A-6 changed-row serialization; no-op rows bypass this function."""
    lines = ['# Xbox One S containment probe; metres; source model BatonyRobson CC BY 4.0\n']
    offset = 0
    for hull in hulls:
        lines.append('o ' + hull.name + '\n')
        lines.extend('v ' + ' '.join(format(float(x), '.17g') for x in row) + '\n' for row in hull.v)
        lines.extend('f ' + ' '.join(str(int(x) + offset + 1) for x in row) + '\n' for row in hull.f)
        offset += len(hull.v)
    return ''.join(lines).encode('ascii')


def vertex_residuals(vertices, hulls):
    values = np.column_stack([hull.residuals(vertices) for hull in hulls])
    nearest = np.argmin(values, axis=1)
    return values[np.arange(len(vertices)), nearest], nearest


def closest_hull(points, hulls):
    points = np.atleast_2d(points)
    lower = np.array([np.maximum(hull.residuals(points), 0).max() for hull in hulls])
    order = np.lexsort((np.arange(len(hulls)), lower))
    best_index, best = -1, float('inf')
    for index in order:
        if lower[index] > best:
            break
        distance = float(hulls[index].distances(points).max())
        if distance < best or (distance == best and int(index) < best_index):
            best, best_index = distance, int(index)
    return best_index, best


def gate(vertices, hulls):
    residual, nearest = vertex_residuals(vertices, hulls)
    missed = np.flatnonzero(residual > TOLERANCE_M)
    convexity = [abs(hull.stored_volume - hull.volume) / hull.volume for hull in hulls]
    return {
        'containment_pass': len(missed) == 0, 'coverage_pass': len(missed) == 0,
        'tolerance_m': TOLERANCE_M, 'max_union_halfspace_residual_m': float(residual.max()),
        'outside_count': len(missed), 'outside_vertex_ids': missed.tolist(),
        'outside_vertex_positions_m': np.asarray(vertices)[missed].tolist(),
        'nearest_hulls_by_plane_rule': nearest[missed].tolist(),
        'convexity_pass': all(error <= CONVEXITY_RELATIVE_TOLERANCE for error in convexity),
        'convexity_relative_errors': convexity, 'max_convexity_relative_error': float(max(convexity)),
        'hull_count': len(hulls),
    }


def repair_hulls(vertices, hulls):
    """Batch each iteration against its start state; never grow passing rows."""
    current, inserted, events = list(hulls), set(), []
    for iteration in range(len(vertices) + 1):
        residual, _ = vertex_residuals(vertices, current)
        missed = np.flatnonzero(residual > TOLERANCE_M)
        if not len(missed):
            return current, {
                'method': 'H1', 'events': events,
                'iterations': 0 if not events else 1 + max(event['iteration'] for event in events),
                'changed_hulls': sorted({event['hull'] for event in events}), 'no_op': not events,
            }
        if not (set(map(int, missed)) - inserted):
            raise RuntimeError('H1: no new missed-vertex progress')
        assignments = {}
        for source in missed:
            hull, distance = closest_hull(vertices[int(source)], current)
            assignments.setdefault(hull, []).append({
                'source_vertex': int(source), 'euclidean_assignment_distance_m': distance,
                'union_plane_residual_m': float(residual[source]),
            })
        replacements = {}
        for index, items in sorted(assignments.items()):
            ids = [item['source_vertex'] for item in items]
            replacements[index] = current[index].rebuild(vertices[ids])
            events.append({'iteration': iteration, 'hull': index, 'assignments': items})
        for index, hull in replacements.items():
            current[index] = hull
        inserted.update(map(int, missed))
    raise RuntimeError('H1: finite new-source-vertex iteration budget exhausted')


def hull_changes(old, new):
    rows = []
    for index, (before, after) in enumerate(zip(old, new)):
        same = np.array_equal(before.v, after.v) and np.array_equal(before.f, after.f)
        outward = 0. if same else float(before.distances(after.extreme).max())
        reverse = 0. if same else float(after.distances(before.extreme).max())
        delta = 0. if same else after.volume - before.volume
        rows.append({
            'hull': index, 'name': before.name, 'changed': not same,
            'old_vertices': len(before.v), 'new_vertices': len(after.v),
            'old_faces': len(before.f), 'new_faces': len(after.f),
            'old_volume_m3': before.volume, 'new_volume_m3': after.volume,
            'volume_increase_m3': delta, 'volume_increase_fraction': delta / before.volume,
            'max_outward_growth_m': outward, 'max_reverse_loss_m': reverse,
            'max_surface_displacement_m': max(outward, reverse),
            'max_old_vertex_new_halfspace_residual_m': float(after.residuals(before.v).max()),
        })
    return rows
