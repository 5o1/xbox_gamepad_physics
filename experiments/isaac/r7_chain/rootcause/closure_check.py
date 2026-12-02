"""Verification only: shell collision faces inside button footprints (collision_meshbase P1e provenance).

For each button with a T4 press case, in the collision-meshbase frame (simulation metres):
- footprint = projection of the button's meshbase component (at rest) on the plane normal to the frozen
  T4 press direction, rasterised at --grid; cap top = first button hit along each ray;
- shell hits = meshbase shell / shell_front_plate faces hit at depth (0, travel + 2 mm] below the cap top,
  labelled by the P1e per-face provenance (final_face_patch_id: -1 input face, >= 0 closure patch) and
  cross-checked against the pre-closure input pieces (load_part + pieces, as the meshbase builder does);
- the same rays against the CoACD shell hulls and the sim_visual shell (all primitives);
- travel and the full-travel button from the native joints of the built RoboTwin resources (SAPIEN a5).
Writes closure_check.json and sections.npz (Guide cross-section data).
Usage (repo root): python closure_check.py --resources R --meshbase DIR --coacd DIR --out DIR [--grid 1e-4]
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

CASES = {'A': 'a', 'B': 'b', 'X': 'x', 'Y': 'y', 'Guide': 'guide', 'View': 'view', 'Menu': 'menu', 'Pair': 'pair',
         'Dpad_up': 'dpad', 'Dpad_down': 'dpad', 'Dpad_left': 'dpad', 'Dpad_right': 'dpad', 'L3': 'left_stick',
         'R3': 'right_stick', 'LB': 'left_shoulder', 'RB': 'right_shoulder', 'LT': 'left_trigger', 'RT': 'right_trigger'}
MARGIN = 2e-3


def parse_obj(path):
    v, f = [], []
    for line in Path(path).read_text().splitlines():
        if line.startswith('v '):
            v.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('f '):
            f.append([int(x.split('/')[0]) - 1 for x in line.split()[1:4]])
    return np.asarray(v, float), np.asarray(f, int)


def ray_hits(origins, d, tri, chunk=2000):
    """Moller-Trumbore, rays origins + t*d (shared d) against triangles (T,3,3) -> t (R,T), nan = miss."""
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    p = np.cross(d, e2)
    det = (e1 * p).sum(1)
    ok = np.abs(det) > 1e-20
    inv = np.where(ok, 1. / np.where(ok, det, 1.), 0.)
    out = np.full((len(origins), len(tri)), np.nan)
    for i in range(0, len(origins), chunk):
        s = origins[i:i+chunk, None, :] - tri[None, :, 0]
        u = (s * p[None]).sum(-1) * inv
        q = np.cross(s, e1[None])
        v = (q * d).sum(-1) * inv
        t = (q * e2[None]).sum(-1) * inv
        hit = ok[None] & (u >= -1e-12) & (v >= -1e-12) & (u + v <= 1 + 1e-12) & (t > 0)
        out[i:i+chunk] = np.where(hit, t, np.nan)
    return out


def basis(d):
    a = np.eye(3)[np.argmin(np.abs(d))]
    u = np.cross(d, a)
    u /= np.linalg.norm(u)
    return u, np.cross(d, u)


def in_triangles_2d(points, tri2):
    inside = np.zeros(len(points), bool)
    for i in range(0, len(tri2), 128):
        t = tri2[i:i+128]
        def side(p1, p2):
            return (p2[None, :, 0] - p1[None, :, 0]) * (points[:, None, 1] - p1[None, :, 1]) - \
                   (p2[None, :, 1] - p1[None, :, 1]) * (points[:, None, 0] - p1[None, :, 0])
        s1, s2, s3 = side(t[:, 0], t[:, 1]), side(t[:, 1], t[:, 2]), side(t[:, 2], t[:, 0])
        inside |= (((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0))).any(1)
    return inside


def uv_filter(tri, c, u, v, lo, hi, pad=1e-4):
    pu, pv = (tri - c) @ u, (tri - c) @ v
    return (pu.max(1) >= lo[0] - pad) & (pu.min(1) <= hi[0] + pad) & (pv.max(1) >= lo[1] - pad) & (pv.min(1) <= hi[1] + pad)


def plane_segments(tri, c, n):
    """Intersection segments of triangles (T,3,3) with the plane through c with normal n."""
    s = (tri - c) @ n
    segs, idx = [], []
    for k in range(len(tri)):
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (s[k, i] > 0) != (s[k, j] > 0):
                w = s[k, i] / (s[k, i] - s[k, j])
                pts.append(tri[k, i] + w * (tri[k, j] - tri[k, i]))
        if len(pts) == 2:
            segs.append(pts)
            idx.append(k)
    return np.asarray(segs).reshape(-1, 2, 3), np.asarray(idx, int)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--meshbase', type=Path, required=True)
    p.add_argument('--coacd', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--grid', type=float, default=1e-4)
    a = p.parse_args()
    import os
    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(a.resources.resolve())
    from tests.acceptance import load_suite
    from tests.acceptance.robotwin import executor as ex, run_suite
    from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import load_part, pieces
    ex.create_scene = run_suite.cpu_scene
    a.out.mkdir(parents=True, exist_ok=True)
    details = json.loads((a.meshbase / 'generation_details.json').read_text())
    shells = {}
    for name in ('shell', 'shell_front_plate'):
        v, f = parse_obj(a.meshbase / 'meshes' / f'{name}.obj')
        rep = details['components'][name]['repair'][0]
        pid = np.asarray(rep['final_face_patch_id'])
        carve = details['components'][name].get('swept_carve')
        if carve is not None:  # map through the Guide carve: -2 marks swept-carve closure faces
            source = np.asarray(carve['final_face_source'])
            pid = np.where(source >= 0, pid[np.maximum(source, 0)], -2)
        if len(pid) != len(f):
            raise RuntimeError(f'{name}: provenance length {len(pid)} != faces {len(f)}')
        shells[name] = {'v': v, 'f': f, 'tri': v[f], 'pid': pid, 'reg': {r['patch_id']: r for r in rep['patch_registry']}}
    check = {}
    for name, s in shells.items():
        bad = 0
        for i in np.nonzero(s['pid'] >= 0)[0]:
            if s['reg'].get(int(s['pid'][i])) is None:
                continue
            ring = np.asarray(s['reg'][int(s['pid'][i])]['boundary_coordinates_m'])
            bad += int(cKDTree(ring).query(s['v'][s['f'][i]])[0].max() > 1e-9)
        check[name] = {'faces': int(len(s['f'])), 'patch_faces': int((s['pid'] >= 0).sum()), 'patch_faces_off_recorded_loop': bad}
    visual = a.resources / 'common/xbox_one_s/visual'
    manifest = json.loads((visual / 'manifest.json').read_text())
    part = next(x for x in manifest['parts'] if x['name'] == '05_Controller_Body_VISUAL_UNCALIBRATED')
    raw = load_part(visual, part, manifest['meters_per_native_unit'])
    raw_tri = np.asarray(raw.vertices)[np.asarray(raw.faces)]
    inputs = pieces(raw)

    def keys(v, f):
        return [tuple(sorted(tuple(np.round(v[i], 9)) for i in tri)) for tri in f]
    for (name, s), piece in zip(shells.items(), inputs[:2]):
        input_keys = set(keys(np.asarray(piece.vertices), np.asarray(piece.faces)))
        present = np.array([k in input_keys for k in keys(s['v'], s['f'])])
        s['in_input'] = present
        check[name].update(input_piece_faces=len(input_keys), original_faces_in_input=int(present[s['pid'] == -1].sum()), carve_faces=int((s['pid'] == -2).sum()),
                           original_faces_not_in_input=int((~present[s['pid'] == -1]).sum()),
                           patch_faces_in_input=int(present[s['pid'] >= 0].sum()))
    comps = {name: parse_obj(a.meshbase / 'meshes' / f'{name}.obj') for name in set(CASES.values())}
    hull_tri = []
    for name in ('shell', 'shell_front_plate'):  # every CoACD hull of the component, one OBJ per component
        v, f = parse_obj(a.coacd / 'meshes' / f'{name}.obj')
        hull_tri.append(v[f])
    hull_tri = np.vstack(hull_tri)
    suite = load_suite()
    body_from_mb = None
    frame = {}
    results, sections = {}, {}
    for case_id, comp in CASES.items():
        case = suite.case(case_id)
        e = ex.RobotwinPressExecutor()
        e.setup([*case.root_pose.position_m, *case.root_pose.orientation_wxyz], suite.fixture['dt_s'])
        body = e.links['controller_body']
        world_from_body = body.pose.to_transformation_matrix()
        if body_from_mb is None:  # SDF controller_body vertices <-> meshbase shell + front plate
            wv = []
            for shape in body.get_collision_shapes():
                m = (body.pose * shape.get_local_pose()).to_transformation_matrix()
                wv.append((np.asarray(shape.get_vertices(), float) * np.asarray(shape.get_scale(), float)) @ m[:3, :3].T + m[:3, 3])
            wv = np.vstack(wv)
            mbv = np.vstack([shells['shell']['v'], shells['shell_front_plate']['v']])
            rot = world_from_body[:3, :3]
            t = wv.mean(0) - mbv.mean(0) @ rot.T
            tree = cKDTree(wv)
            for _ in range(6):
                moved = mbv @ rot.T + t
                _, idx = tree.query(moved)
                t = t + (wv[idx] - moved).mean(0)
            residual = tree.query(mbv @ rot.T + t)[0]
            reverse = cKDTree(mbv @ rot.T + t).query(wv)[0]
            world_from_mb = np.eye(4); world_from_mb[:3, :3] = rot; world_from_mb[:3, 3] = t
            body_from_mb = np.linalg.inv(world_from_body) @ world_from_mb
            frame = {'body_from_meshbase': body_from_mb.tolist(), 'sdf_vertices': int(len(wv)), 'meshbase_vertices': int(len(mbv)),
                     'meshbase_to_sdf_max_m': float(residual.max()), 'sdf_to_meshbase_max_m': float(reverse.max())}
        world_from_mb = world_from_body @ body_from_mb
        mb_from_world = np.linalg.inv(world_from_mb)
        to_mb = lambda x: np.asarray(x) @ mb_from_world[:3, :3].T + mb_from_world[:3, 3]
        d = np.asarray(case.plan['direction'], float) @ mb_from_world[:3, :3].T
        d /= np.linalg.norm(d)
        c = to_mb(case.plan['point_m'])
        u, w = basis(d)
        joint, link = e.joints[case.plan['joint']], e.links[case.plan['link']]
        names = [j.name for j in e.art.get_active_joints()]
        k = names.index(joint.name)
        q0 = e.art.get_qpos().copy()
        t0 = link.pose.to_transformation_matrix()
        best = None
        for limit in joint.get_limits()[0]:
            q = q0.copy(); q[k] = limit
            e.art.set_qpos(q)
            t1 = link.pose.to_transformation_matrix()
            motion = mb_from_world @ t1 @ np.linalg.inv(t0) @ world_from_mb
            travel = float((motion[:3, :3] @ c + motion[:3, 3] - c) @ d)
            if best is None or travel > best[0]:
                best = (travel, motion, float(limit))
        e.art.set_qpos(q0)
        travel, motion, limit = best
        bv, bf = comps[comp]
        btri = bv[bf]
        bv_full = bv @ motion[:3, :3].T + motion[:3, 3]
        depth_rest = (bv - c) @ d
        depth_full = (bv_full - c) @ d
        tri2 = np.stack([(btri - c) @ u, (btri - c) @ w], -1)
        lo, hi = tri2.reshape(-1, 2).min(0), tri2.reshape(-1, 2).max(0)
        step = a.grid if (hi - lo).prod() <= 1.5e-4 else 2 * a.grid  # coarser grid for large footprints
        gu = np.arange(lo[0], hi[0] + step, step)
        gw = np.arange(lo[1], hi[1] + step, step)
        grid = np.stack(np.meshgrid(gu, gw, indexing='ij'), -1).reshape(-1, 2)
        grid = np.vstack([[0., 0.], grid])  # index 0 = the frozen press line
        inside = in_triangles_2d(grid, tri2)
        inside[0] = True
        pts = grid[inside]
        origins = c + pts[:, :1] * u + pts[:, 1:] * w - d * .05
        hb = ray_hits(origins, d, btri)
        t_cap = np.nanmin(np.where(np.isnan(hb), np.inf, hb), 1)
        t_bottom = np.nanmax(np.where(np.isnan(hb), -np.inf, hb), 1)  # last button surface along the ray (rest)
        valid = np.isfinite(t_cap)
        swept = {'inside_button_at_rest': {}, 'swept_by_bottom_rest_to_full': {}, 'window_travel_plus_margin_below_cap': {}}
        centre_face = None
        window = travel + MARGIN
        rays = {'n': int(valid.sum()), 'shell_hits': 0, 'faces': {}, 'min_depth_mm': None}
        first_depth = np.full(len(origins), np.inf)
        for name, s in shells.items():
            keep = uv_filter(s['tri'], c, u, w, lo, hi)
            if not keep.any():
                continue
            ids = np.nonzero(keep)[0]
            hraw = ray_hits(origins, d, s['tri'][keep])
            h = hraw - t_cap[:, None]
            inwin = (h > 0) & (h <= window) & valid[:, None]
            band_in = (hraw > t_cap[:, None]) & (hraw < t_bottom[:, None]) & valid[:, None]
            band_sw = (hraw >= t_bottom[:, None]) & (hraw <= t_bottom[:, None] + travel) & valid[:, None]
            for label, band in (('inside_button_at_rest', band_in), ('swept_by_bottom_rest_to_full', band_sw),
                                ('window_travel_plus_margin_below_cap', inwin)):
                for col in np.nonzero(band.any(0))[0]:
                    fid = int(ids[col]); src = 'closure' if s['pid'][fid] >= 0 else 'input'
                    src = 'carve' if s['pid'][fid] == -2 else src
                    rec = swept[label].setdefault(src, {'faces': set(), 'rays': np.zeros(len(origins), bool)})
                    rec['faces'].add(f'{name}:{fid}')
                    rec['rays'] |= band[:, col]
            if np.isfinite(np.nanmin(np.where(inwin[0], h[0], np.nan))) if inwin[0].any() else False:
                col = int(np.nanargmin(np.where(inwin[0], h[0], np.nan)))
                cand = (float(h[0, col]*1e3), name, int(ids[col]), int(s['pid'][ids[col]]), bool(s['in_input'][ids[col]]))
                centre_face = cand if centre_face is None or cand[0] < centre_face[0] else centre_face
            first_depth = np.minimum(first_depth, np.nanmin(np.where(inwin, h, np.inf), 1))
            for col in np.nonzero(inwin.any(0))[0]:
                fid = int(ids[col])
                pid = int(s['pid'][fid])
                rec = rays['faces'].setdefault(f'{name}:{fid}', {
                    'shell': name, 'face': fid, 'patch_id': pid,
                    'source': 'P1e closure patch' if pid >= 0 else ('swept-carve closure' if pid == -2 else 'input shell face'),
                    'in_pre_closure_input': bool(s['in_input'][fid]),
                    'patch': None if pid < 0 else {k: s['reg'][pid][k] for k in ('pass', 'phase', 'loop', 'generated_face_count')},
                    'rays': 0, 'min_depth_mm': None})
                depths = h[inwin[:, col], col]
                rec['rays'] += int(inwin[:, col].sum())
                rec['min_depth_mm'] = float(depths.min()*1e3) if rec['min_depth_mm'] is None else min(rec['min_depth_mm'], float(depths.min()*1e3))
        hit_rays = np.isfinite(first_depth)
        rays['shell_hits'] = int(hit_rays.sum())
        rays['min_depth_mm'] = float(first_depth[hit_rays].min()*1e3) if hit_rays.any() else None
        by_source = {}
        for rec in rays['faces'].values():
            key = rec['source']
            by_source.setdefault(key, {'faces': 0, 'rays': 0})
            by_source[key]['faces'] += 1
            by_source[key]['rays'] += rec['rays']
        centre = {'shell_first_depth_mm': None if not np.isfinite(first_depth[0]) else float(first_depth[0]*1e3),
                  'shell_first_face': None if centre_face is None else {'depth_mm': centre_face[0], 'shell': centre_face[1], 'face': centre_face[2],
                                                                       'patch_id': centre_face[3], 'in_pre_closure_input': centre_face[4]}}
        swept_out = {label: {src: {'faces': len(r['faces']), 'rays': int(r['rays'].sum())} for src, r in bands.items()}
                     for label, bands in swept.items()}
        for label, tri in (('coacd', hull_tri), ('visual', raw_tri)):
            keep = uv_filter(tri, c, u, w, lo, hi)
            if keep.any():
                h = ray_hits(origins, d, tri[keep]) - t_cap[:, None]
                inwin = (h > 0) & (h <= window) & valid[:, None]
                fd = np.nanmin(np.where(inwin, h, np.inf), 1)
            else:
                fd = np.full(len(origins), np.inf)
            centre[f'{label}_first_depth_mm'] = None if not np.isfinite(fd[0]) else float(fd[0]*1e3)
            rays[f'{label}_hit_rays'] = int(np.isfinite(fd).sum())
            rays[f'{label}_min_depth_mm'] = float(fd[np.isfinite(fd)].min()*1e3) if np.isfinite(fd).any() else None
        # current closure loops near this opening (pass-1 'before SAT' patches = the topological openings)
        loops = []
        for name, s in shells.items():
            for pid, reg in s['reg'].items():
                ring = np.asarray(reg['boundary_coordinates_m'])
                r2 = np.stack([(ring - c) @ u, (ring - c) @ w], -1)
                if in_triangles_2d(r2.mean(0, keepdims=True), tri2)[0]:
                    dep = (ring - c) @ d
                    loops.append({'shell': name, 'patch_id': pid, 'pass': reg['pass'], 'phase': reg['phase'],
                                  'loop_depth_mm_min_mean_max': [float(dep.min()*1e3), float(dep.mean()*1e3), float(dep.max()*1e3)],
                                  'final_faces': int((s['pid'] == pid).sum())})
        results[case_id] = {
            'component': comp, 'joint': joint.name, 'press_limit': limit, 'travel_along_press_mm': travel*1e3,
            'window_mm': window*1e3, 'grid_mm': step*1e3, 'footprint_rays': rays['n'], 'footprint_area_mm2': rays['n']*step**2*1e6,
            'cap_top_to_button_bottom_mm_rest': float(depth_rest.max()*1e3),
            'button_thickness_along_rays_mm_median': float(np.median((t_bottom - t_cap)[valid])*1e3),
            'shell_faces_by_band': swept_out,
            'button_bottom_depth_mm_full_travel': float(depth_full.max()*1e3),
            'shell_in_window': {'rays_hit': rays['shell_hits'], 'min_depth_mm': rays['min_depth_mm'], 'by_source': by_source,
                                'faces': sorted(rays['faces'].values(), key=lambda r: r['min_depth_mm'])},
            'coacd_in_window': {'rays_hit': rays['coacd_hit_rays'], 'min_depth_mm': rays['coacd_min_depth_mm']},
            'visual_in_window': {'rays_hit': rays['visual_hit_rays'], 'min_depth_mm': rays['visual_min_depth_mm']},
            'centre_line': centre, 'closure_loops_in_footprint': loops}
        print(case_id, json.dumps({k: results[case_id][k] for k in ('travel_along_press_mm', 'footprint_rays', 'centre_line')}),
              json.dumps(results[case_id]['shell_in_window']['by_source']), flush=True)
        if case_id == 'Guide':
            n = u  # section plane through the press line, spanned by d and w
            segs = {}
            for label, tri in (('visual_shell', raw_tri), ('guide_rest', btri), ('guide_full', bv_full[bf]),
                               ('coacd_shell', hull_tri)):
                sg, _ = plane_segments(tri, c, n)
                segs[label] = np.stack([(sg - c) @ w, (sg - c) @ d], -1)
            for name, s in shells.items():
                sg, idx = plane_segments(s['tri'], c, n)
                xy = np.stack([(sg - c) @ w, (sg - c) @ d], -1)
                segs[f'{name}_input'] = xy[s['pid'][idx] == -1]
                segs[f'{name}_closure'] = xy[s['pid'][idx] >= 0]
                segs[f'{name}_carve'] = xy[s['pid'][idx] == -2]
            sections = {k: v for k, v in segs.items()}
            sections['meta'] = np.array([travel, MARGIN])
    np.savez_compressed(a.out / 'sections.npz', **sections)
    (a.out / 'closure_check.json').write_text(json.dumps({'provenance_check': check, 'frame': frame, 'grid_m': a.grid,
                                                          'margin_m': MARGIN, 'cases': results}, indent=1) + '\n')


if __name__ == '__main__':
    main()
