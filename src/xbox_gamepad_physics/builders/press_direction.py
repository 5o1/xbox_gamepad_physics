"""Geometric press-direction sign for prismatic controls.

Rule: pressing must move the control into the controller shell. For a candidate line ``axis``
(unit vector), rays are cast from a grid of points inside the control's projection on the plane
normal to ``axis``. Each ray starts just beyond the control's extreme vertex on one side and runs
away from the control along that side. A side "meets the shell" when a ray hits a shell triangle.
The press side must meet the shell on at least ``DECISIVE_HIT_FRACTION`` of the rays; the
opposite (exposed) side must be open air on all but ``OPEN_HIT_FRACTION`` of them. Anything else
is ambiguous and raises ``AmbiguousPressDirection``; the caller never falls back to another sign.

Geometry is the static visual export in the source world frame; no physical parameter is derived.
"""
from __future__ import annotations

from pathlib import Path

DECISIVE_HIT_FRACTION = 0.5
OPEN_HIT_FRACTION = 0.1
GRID = 25
RULE = ("Pressing moves the control into the shell: along the press side, rays from the control's "
        f"footprint ({GRID}x{GRID} grid inside its projection) meet the controller-body shell on at least "
        f"{DECISIVE_HIT_FRACTION:.0%} of rays; along the exposed side at most {OPEN_HIT_FRACTION:.0%} meet it.")


class AmbiguousPressDirection(ValueError):
    """The geometry does not decide which way a prismatic control is pressed."""


def read_obj(path: Path):
    """Triangle OBJ (v/f records only) as float64 vertices and int faces; polygons are fanned."""
    import numpy as np
    vertices, faces = [], []
    for line in Path(path).read_text().splitlines():
        if line.startswith('v '):
            vertices.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('f '):
            ids = [int(token.split('/')[0]) for token in line.split()[1:]]
            ids = [i - 1 if i > 0 else len(vertices) + i for i in ids]
            faces.extend([ids[0], ids[k], ids[k + 1]] for k in range(1, len(ids) - 1))
    if not vertices or not faces:
        raise ValueError(f'{path}: no triangle geometry')
    return np.asarray(vertices, float), np.asarray(faces, int)


def _basis(axis):
    import numpy as np
    helper = np.eye(3)[int(np.argmin(np.abs(axis)))]
    u = np.cross(axis, helper)
    u /= np.linalg.norm(u)
    return u, np.cross(axis, u)


def _inside_triangles(points, triangles):
    import numpy as np
    inside = np.zeros(len(points), bool)
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]

    def side(p, q):
        return ((q[None, :, 0] - p[None, :, 0]) * (points[:, None, 1] - p[None, :, 1])
                - (q[None, :, 1] - p[None, :, 1]) * (points[:, None, 0] - p[None, :, 0]))
    s1, s2, s3 = side(a, b), side(b, c), side(c, a)
    inside |= (((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0))).any(1)
    return inside


def _hits(origins, direction, triangles):
    """Boolean per ray: Moller-Trumbore hit with any triangle at positive distance."""
    import numpy as np
    e1, e2 = triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    p = np.cross(direction, e2)
    det = (e1 * p).sum(1)
    ok = np.abs(det) > 1e-20
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    out = np.zeros(len(origins), bool)
    for start in range(0, len(origins), 64):
        s = origins[start:start + 64, None, :] - triangles[None, :, 0]
        u = (s * p[None]).sum(-1) * inv
        q = np.cross(s, e1[None])
        v = (q * direction).sum(-1) * inv
        t = (q * e2[None]).sum(-1) * inv
        out[start:start + 64] = (ok[None] & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)).any(1)
    return out


def press_sign(control_vertices, control_faces, shell_vertices, shell_faces, axis):
    """Return the press-test record for the line ``axis``; ``sign`` is +1 or -1 relative to ``axis``."""
    import numpy as np
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    u, w = _basis(axis)
    control = np.asarray(control_vertices, float)
    triangles2 = np.stack([control[control_faces] @ u, control[control_faces] @ w], -1)
    lo, hi = triangles2.reshape(-1, 2).min(0), triangles2.reshape(-1, 2).max(0)
    gu, gw = np.linspace(lo[0], hi[0], GRID), np.linspace(lo[1], hi[1], GRID)
    grid = np.stack(np.meshgrid(gu, gw, indexing='ij'), -1).reshape(-1, 2)
    points = grid[_inside_triangles(grid, triangles2)]
    if len(points) < 10:
        raise AmbiguousPressDirection('control footprint has fewer than 10 grid points')
    shell = np.asarray(shell_vertices, float)[shell_faces]
    extent = control @ axis
    margin = 1e-6 * max(1.0, float(np.ptp(extent)))
    fractions = {}
    for label, direction, level in (('plus_axis', axis, extent.max() + margin), ('minus_axis', -axis, extent.min() - margin)):
        origins = points[:, :1] * u + points[:, 1:] * w + level * axis
        fractions[label] = float(_hits(origins, direction, shell).mean())
    plus, minus = fractions['plus_axis'], fractions['minus_axis']
    if plus >= DECISIVE_HIT_FRACTION and minus <= OPEN_HIT_FRACTION:
        sign = 1
    elif minus >= DECISIVE_HIT_FRACTION and plus <= OPEN_HIT_FRACTION:
        sign = -1
    else:
        raise AmbiguousPressDirection(
            f'shell hit fraction {plus:.3f} along +axis and {minus:.3f} along -axis; neither side is decisive')
    return {'sign': sign, 'shell_hit_fraction': fractions, 'rays_per_side': int(len(points)), 'rule': RULE}
