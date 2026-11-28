# SPDX-License-Identifier: MIT
"""A-6's stable Euclidean point/triangle minimum, without an absolute epsilon.

Ported from the original MIT stable_proximity.py probe. Trimesh supplies only
the Rtree broad phase; the narrow phase is the exact scaled plane/segment
minimum used by the accepted A-6 H1 assignment and growth measurements.
"""
from __future__ import annotations

import numpy as np
from trimesh.proximity import nearby_faces


def _scaled_triangles(triangles):
    triangles = np.asarray(triangles, dtype=np.float64)
    ab = triangles[:, 1] - triangles[:, 0]
    ac = triangles[:, 2] - triangles[:, 0]
    bc = triangles[:, 2] - triangles[:, 1]
    scale = np.sqrt(np.maximum.reduce([
        np.einsum('ij,ij->i', ab, ab), np.einsum('ij,ij->i', ac, ac),
        np.einsum('ij,ij->i', bc, bc),
    ]))
    divisor = np.where(scale > 0, scale, 1.)
    return triangles[:, 0], ab / divisor[:, None], ac / divisor[:, None], divisor


def corresponding_closest(triangles, points):
    """Return the closest points and squared distances for matched triangles."""
    triangles = np.asarray(triangles, dtype=np.float64)
    points = np.asarray(points, dtype=np.float64)
    if triangles.shape != (len(points), 3, 3) or points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('expected corresponding (n,3,3) triangles and (n,3) points')
    origin, ab, ac, scale = _scaled_triangles(triangles)
    point = (points - origin) / scale[:, None]
    starts = np.stack([np.zeros_like(ab), ab, ac], axis=1)
    edges = np.stack([ab, ac - ab, -ac], axis=1)
    delta = point[:, None] - starts
    length2 = np.einsum('nij,nij->ni', edges, edges)
    parameter = np.zeros_like(length2)
    np.divide(np.einsum('nij,nij->ni', delta, edges), length2,
              out=parameter, where=length2 > 0)
    parameter = np.clip(parameter, 0., 1.)
    edge_close = starts + parameter[:, :, None] * edges
    edge_delta = point[:, None] - edge_close
    edge_distance2 = np.einsum('nij,nij->ni', edge_delta, edge_delta)
    best_edge = np.argmin(edge_distance2, axis=1)
    rows = np.arange(len(points))
    closest = edge_close[rows, best_edge].copy()
    distance2 = edge_distance2[rows, best_edge].copy()
    normal = np.cross(ab, ac)
    normal2 = np.einsum('ij,ij->i', normal, normal)
    plane_parameter = np.zeros(len(points))
    np.divide(np.einsum('ij,ij->i', point, normal), normal2,
              out=plane_parameter, where=normal2 > 0)
    plane_close = point - plane_parameter[:, None] * normal
    sides = np.einsum('nij,nj->ni', np.cross(edges, plane_close[:, None] - starts), normal)
    inside = (normal2 > 0) & np.all(sides >= 0., axis=1)
    plane_delta = point - plane_close
    plane_distance2 = np.einsum('ij,ij->i', plane_delta, plane_delta)
    use_plane = inside & (plane_distance2 < distance2)
    closest[use_plane] = plane_close[use_plane]
    distance2[use_plane] = plane_distance2[use_plane]
    return origin + closest * scale[:, None], distance2 * scale ** 2


def robust_closest_point(mesh, points, chunk_size=1000):
    """Return true nearest points, distances and exact-tie lowest face IDs."""
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('query points must be a finite (n,3) array')
    if not len(mesh.faces):
        raise ValueError('target has no triangles')
    if chunk_size < 1:
        raise ValueError('chunk size must be positive')
    triangles = np.asarray(mesh.triangles)
    close = np.empty_like(points)
    distance = np.empty(len(points))
    face = np.empty(len(points), dtype=np.int64)
    for begin in range(0, len(points), chunk_size):
        sample = points[begin:begin + chunk_size]
        candidates = nearby_faces(mesh, sample)
        counts = np.asarray([len(group) for group in candidates], dtype=np.int64)
        if np.any(counts == 0):
            raise ValueError('broadphase returned no candidate triangle')
        faces = np.concatenate(candidates)
        query = np.repeat(sample, counts, axis=0)
        candidate_close, candidate_distance2 = corresponding_closest(triangles[faces], query)
        offset = 0
        for local, count in enumerate(counts):
            values = candidate_distance2[offset:offset + count]
            minimum = values.min()
            tied = np.flatnonzero(values == minimum)
            chosen = int(tied[np.argmin(faces[offset + tied])]) + offset
            close[begin + local] = candidate_close[chosen]
            distance[begin + local] = np.sqrt(candidate_distance2[chosen])
            face[begin + local] = faces[chosen]
            offset += count
    return close, distance, face
