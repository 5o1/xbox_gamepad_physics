"""Geometric probe clearance per key (diagnostic): how far the sphere can sink past first cap contact
before it touches controller_body, with the key at rest, along the frozen press line.

For each case the gamepad is loaded exactly as the T4 executor does (case root pose, SDF collision),
the world collision meshes of the pressed link and of controller_body are taken from the native shapes,
and the sphere centre c(s) = start_m(r) + s*direction is swept in 2 um steps. s_cap / s_shell are the
first s where the point-mesh distance falls to r. Clearance = s_shell - s_cap.
Usage (repo root): python clearance.py --resources R --out clearance.json --radius 0.004 [--radius ...] [--case ...]
"""
import argparse
import json
from pathlib import Path

import numpy as np
import sapien

from tests.acceptance import load_suite
from tests.acceptance.robotwin import executor as ex
from tests.acceptance.robotwin import run_suite


def point_triangle_distance(p, a, b, c):
    """Exact distances (P, T) from points p (P,3) to triangles (a, b, c each (T,3)); Ericson's region tests."""
    p = p[:, None, :]
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = (ab * ap).sum(-1), (ac * ap).sum(-1)
    bp = p - b
    d3, d4 = (ab * bp).sum(-1), (ac * bp).sum(-1)
    cp = p - c
    d5, d6 = (ab * cp).sum(-1), (ac * cp).sum(-1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    denom = va + vb + vc
    with np.errstate(divide='ignore', invalid='ignore'):
        v, w = vb / denom, vc / denom
        q = a + ab * v[..., None] + ac * w[..., None]  # interior
        t_ab = d1 / (d1 - d3)
        q = np.where(((vc <= 0) & (d1 >= 0) & (d3 <= 0))[..., None], a + ab * t_ab[..., None], q)
        t_ac = d2 / (d2 - d6)
        q = np.where(((vb <= 0) & (d2 >= 0) & (d6 <= 0))[..., None], a + ac * t_ac[..., None], q)
        t_bc = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        q = np.where(((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0))[..., None], b + (c - b) * t_bc[..., None], q)
    q = np.where(((d1 <= 0) & (d2 <= 0))[..., None], a, q)
    q = np.where(((d3 >= 0) & (d4 <= d3))[..., None], b, q)
    q = np.where(((d6 >= 0) & (d5 <= d6))[..., None], c, q)
    return np.linalg.norm(p - q, axis=-1)


class Mesh:
    def __init__(self, vertices, faces):
        self.vertices, self.faces = vertices, faces


def world_mesh(link):
    vs, fs, off = [], [], 0
    pose = link.entity_pose if hasattr(link, 'entity_pose') else link.pose
    for shape in link.get_collision_shapes():
        if not hasattr(shape, 'get_triangles'):
            raise RuntimeError(f'{link.name}: non-mesh collision shape {type(shape).__name__}')
        v = np.asarray(shape.get_vertices(), float) * np.asarray(shape.get_scale(), float)
        m = (pose * shape.get_local_pose()).to_transformation_matrix()
        vs.append(v @ m[:3, :3].T + m[:3, 3])
        fs.append(np.asarray(shape.get_triangles(), int) + off)
        off += len(v)
    return Mesh(np.vstack(vs), np.vstack(fs))


def first_touch(mesh, start, direction, radius, s_max=.02, step=2e-6):
    tri = mesh.vertices[mesh.faces]  # (T, 3, 3)
    centre = tri.mean(1)
    reach = np.linalg.norm(tri - centre[:, None, :], axis=-1).max(1)
    rel = centre - start
    along = np.clip(rel @ direction, 0., s_max)
    off_line = np.linalg.norm(rel - along[:, None] * direction, axis=1)
    keep = off_line - reach <= radius + 1e-4  # conservative prefilter around the swept segment
    if not keep.any():
        return None
    a, b, c = tri[keep, 0], tri[keep, 1], tri[keep, 2]
    s = np.arange(0., s_max, step)
    for i in range(0, len(s), 500):
        points = start[None, :] + s[i:i+500, None] * direction[None, :]
        dist = point_triangle_distance(points, a, b, c).min(1)
        hit = np.nonzero(dist <= radius)[0]
        if len(hit):
            return float(s[i + hit[0]])
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--radius', type=float, action='append', required=True)
    p.add_argument('--case', action='append', dest='cases')
    a = p.parse_args()
    import os
    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(a.resources.resolve())
    ex.create_scene = run_suite.cpu_scene
    suite = load_suite()
    approach = suite.settings['approach_clearance_m']
    out = {'sapien': sapien.__version__, 'approach_clearance_m': approach, 'cases': {}}
    for case_id in a.cases or [c.case_id for c in suite.cases]:
        case = suite.case(case_id)
        e = ex.RobotwinPressExecutor()
        e.setup([*case.root_pose.position_m, *case.root_pose.orientation_wxyz], suite.fixture['dt_s'])
        key, shell = world_mesh(e.links[case.plan['link']]), world_mesh(e.links['controller_body'])
        direction = np.asarray(case.plan['direction'], float)
        direction /= np.linalg.norm(direction)
        point = np.asarray(case.plan['point_m'], float)
        rows = {}
        for r in a.radius:
            start = point - direction * (r + approach)
            s_cap = first_touch(key, start, direction, r)
            s_shell = first_touch(shell, start, direction, r)
            rows[f'{r*1e3:g}mm'] = {'s_cap_mm': None if s_cap is None else s_cap*1e3,
                                    's_shell_mm': None if s_shell is None else s_shell*1e3,
                                    'clearance_mm': None if None in (s_cap, s_shell) else (s_shell - s_cap)*1e3}
        out['cases'][case_id] = {'link': case.plan['link'], 'joint': case.plan['joint'],
                                 'travel_mm': float(e.joints[case.plan['joint']].get_limits()[0][1]*1e3), 'radii': rows,
                                 'key_triangles': len(key.faces), 'shell_triangles': len(shell.faces)}
        print(case_id, json.dumps(out['cases'][case_id]['radii']), flush=True)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
