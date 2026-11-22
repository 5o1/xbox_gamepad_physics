"""V2pre-1 collision surfaces: conv(read-back link-frame vertices), using Qhull.

Raw triangles are used only for the requested historical discrepancy result.
"""
import hashlib
from pathlib import Path
import re
import sys
import numpy as np
import scipy
from scipy.spatial import ConvexHull, _qhull
from .geometry import outward

QHULL_OPTIONS = ''  # SciPy adds Qt; no QJ/joggle, vertex perturbation, or Qx.


def environment():
    library = Path(_qhull.__file__)
    binary = library.read_bytes()
    versions = sorted(set(x.decode('ascii') for x in re.findall(
        rb'Qhull [0-9]{4}\.[0-9][^\x00\n]{0,80}', binary)))
    return dict(interpreter=sys.executable, python=sys.version, numpy=np.__version__,
        scipy=scipy.__version__, qhull_version_strings=versions,
        qhull_version_reason=None if versions else 'Bundled library version is not exposed by this SciPy API',
        qhull_extension=str(library), qhull_extension_sha256=hashlib.sha256(binary).hexdigest(),
        qhull_options_requested=QHULL_OPTIONS, qhull_options_effective='Qt', incremental=False,
        primary_documentation='Installed scipy.spatial.ConvexHull.__doc__: equations, simplices, and Qt behavior')


def surface(vertices):
    v = np.asarray(vertices, dtype=np.float64)
    hull = ConvexHull(v, incremental=False, qhull_options=QHULL_OPTIONS)
    equations = hull.equations.copy()
    residuals = v @ equations[:, :3].T + equations[:, 3]
    return hull, dict(vertex_count=len(v), hull_vertex_count=len(hull.vertices),
        facet_count=len(hull.simplices), max_vertex_halfspace_residual_m=float(residuals.max()),
        normal_max_unit_error=float(np.max(np.abs(np.linalg.norm(equations[:, :3], axis=1)-1))),
        area_mm2=float(hull.area*1e6), volume_mm3=float(hull.volume*1e9))


def raw_triangle_result(vertices, faces):
    """Centroid-oriented raw-triangle planes; diagnostic result only."""
    v = np.asarray(vertices, dtype=np.float64)
    tris = v[faces]
    normals, centers, flip = outward(v, faces)
    residuals = v @ normals.T - np.sum(normals*centers, axis=1)
    vertex, face = np.unravel_index(np.argmax(residuals), residuals.shape)
    tri = tris[face]
    edges = np.linalg.norm(np.roll(tri, -1, axis=0)-tri, axis=1)
    area = np.linalg.norm(np.cross(tri[1]-tri[0], tri[2]-tri[0]))/2
    return dict(max_outward_residual_mm=float(residuals[vertex, face]*1000),
        offending_triangle_index=int(face), offending_vertex_index=int(vertex),
        triangle_area_mm2=float(area*1e6), edge_lengths_mm=(edges*1000).tolist(),
        centroid_orientation_flips=int(flip.sum()), computation_dtype='float64',
        index_base=0, edge_order='0->1, 1->2, 2->0 in saved raw triangle')


def phi_statistics(phi, vertices, faces):
    tri = np.asarray(vertices, dtype=np.float64)[faces]
    areas = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)/2
    return dict(face_count=len(phi), min_deg=float(np.min(phi)), mean_deg=float(np.mean(phi)),
        median_deg=float(np.median(phi)), max_deg=float(np.max(phi)),
        area_weighted_mean_deg=float(np.average(phi, weights=areas)))


def supporting_plane(vertices, equations, direction):
    """Support of the Qhull polytope, reconstructed from its facet equations.

    A support point is a Qhull vertex; use its best-conditioned incident triple
    of equations to reconstruct it. The direction remains the accepted choice.
    """
    from itertools import combinations
    vertices = np.asarray(vertices, dtype=np.float64)
    direction = np.asarray(direction, dtype=np.float64)
    support_vertex = int(np.argmax(vertices @ direction))
    residuals = vertices[support_vertex] @ equations[:, :3].T + equations[:, 3]
    incident = np.flatnonzero(np.abs(residuals)<=1e-10)
    triples = list(combinations(incident, 3))
    selected = max(triples, key=lambda ids: abs(np.linalg.det(equations[list(ids), :3])))
    point = np.linalg.solve(equations[list(selected), :3], -equations[list(selected), 3])
    return float(point@direction), dict(support_vertex_index=support_vertex,
        facet_indices=list(map(int, selected)), support_point_from_equations_m=point.tolist(),
        max_support_point_halfspace_residual_m=float(np.max(equations[:, :3]@point+equations[:, 3])),
        offset_difference_from_vertex_support_m=float(point@direction-np.max(vertices@direction)))
