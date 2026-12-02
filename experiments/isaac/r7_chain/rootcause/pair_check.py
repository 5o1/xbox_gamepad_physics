"""Pair direction diagnosis (diagnostic only): which side is outside, where the contract moves the cap.

Simulation frame (metres, Z up, -y toward the grip ends). Inputs: built resources (sim_visual parts, motion
contract), the collision meshbase meshes and the frozen T4 Pair plan. Writes pair_check.json and pair_section.png.
Usage (repo root): python pair_check.py --resources R --meshbase DIR --out DIR
"""
import argparse
import json
from pathlib import Path

import numpy as np


def parse_obj(path):
    v, f = [], []
    for line in Path(path).read_text().splitlines():
        if line.startswith('v '):
            v.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('f '):
            f.append([int(x.split('/')[0]) - 1 for x in line.split()[1:4]])
    return np.asarray(v, float), np.asarray(f, int)


def ray_first(origin, d, tri):
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    p = np.cross(d, e2)
    det = (e1 * p).sum(1)
    ok = np.abs(det) > 1e-20
    inv = np.where(ok, 1. / np.where(ok, det, 1.), 0.)
    s = origin - tri[:, 0]
    u = (s * p).sum(1) * inv
    q = np.cross(s, e1)
    v = (q * d).sum(1) * inv
    t = (q * e2).sum(1) * inv
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)
    return float(t[hit].min()) if hit.any() else None


def plane_segments(tri, c, n):
    s = (tri - c) @ n
    segs = []
    for k in range(len(tri)):
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (s[k, i] > 0) != (s[k, j] > 0):
                w = s[k, i] / (s[k, i] - s[k, j])
                pts.append(tri[k, i] + w * (tri[k, j] - tri[k, i]))
        if len(pts) == 2:
            segs.append(pts)
    return np.asarray(segs).reshape(-1, 2, 3)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--meshbase', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import load_part
    a.out.mkdir(parents=True, exist_ok=True)
    visual = a.resources / 'common/xbox_one_s/visual'
    manifest = json.loads((visual / 'manifest.json').read_text())
    scale = manifest['meters_per_native_unit']
    part = lambda name: load_part(visual, next(x for x in manifest['parts'] if x['name'] == name), scale)
    vshell = part('05_Controller_Body_VISUAL_UNCALIBRATED')
    vpair = part('04_Connect_Button_VISUAL_UNCALIBRATED')
    vbump = part('02_Bumper_L_VISUAL_UNCALIBRATED')
    vshell_t = np.asarray(vshell.vertices)[np.asarray(vshell.faces)]
    vpair_t = np.asarray(vpair.vertices)[np.asarray(vpair.faces)]
    mshell = np.vstack([(lambda v, f: v[f])(*parse_obj(a.meshbase / 'meshes' / f'{n}.obj')) for n in ('shell', 'shell_front_plate')])
    pv, pf = parse_obj(a.meshbase / 'meshes/pair.obj')
    motion = json.loads((a.resources / 'common/xbox_one_s/motion/full_controls.json').read_text())
    joint = next(j for j in motion['joints'] if j['name'] == 'pair_press')
    bump = next(j for j in motion['joints'] if j['name'] == 'left_shoulder_press')
    suite = json.loads(Path('tests/acceptance/data/ruling20_sdf303_v1.json').read_text())
    plan = next(c for c in suite['cases'] if c['case_id'] == 'Pair')['plan']
    axis = np.asarray(joint['axis'], float)
    centre = (pv.min(0) + pv.max(0)) / 2
    # frozen plan is in world (root rotation identity); shift it into the meshbase/body frame via the joint pivot
    offset = np.asarray(plan['pivot_m']) - np.asarray(joint['origin'])
    plan = {**plan, 'point_m': (np.asarray(plan['point_m']) - offset).tolist(), 'start_m': (np.asarray(plan['start_m']) - offset).tolist()}
    # which side of the cap is outside: first shell hit along +axis / -axis from the cap's extreme faces
    out = {'world_minus_body_offset_m': offset.tolist(), 'pair_joint': joint, 'left_shoulder_joint_axis': bump['axis'], 'plan_direction': plan['direction'],
           'plan_point_m': plan['point_m'], 'plan_start_m': plan['start_m'],
           'pair_meshbase_bbox_m': [pv.min(0).tolist(), pv.max(0).tolist()],
           'visual_pair_bbox_m': [np.asarray(vpair.vertices).min(0).tolist(), np.asarray(vpair.vertices).max(0).tolist()],
           'visual_bumper_L_bbox_m': [np.asarray(vbump.vertices).min(0).tolist(), np.asarray(vbump.vertices).max(0).tolist()],
           'visual_shell_y_max_m': float(np.asarray(vshell.vertices)[:, 1].max())}
    rays = {}
    for label, d in (('plus_axis', axis), ('minus_axis', -axis)):
        face = centre + d * (np.abs((pv - centre) @ d).max() + 1e-6)  # just outside the cap along d
        rays[label] = {'visual_shell_first_hit_mm': None if (t := ray_first(face, d, vshell_t)) is None else t * 1e3,
                       'collision_shell_first_hit_mm': None if (t := ray_first(face, d, mshell)) is None else t * 1e3}
    out['rays_from_cap_faces'] = rays
    # plan point: free space between the T4 start and the cap?
    pt, dirn = np.asarray(plan['point_m']), np.asarray(plan['direction'])
    out['shell_hit_from_start_towards_cap_mm'] = None if (t := ray_first(np.asarray(plan['start_m']), dirn, mshell)) is None else t * 1e3
    out['start_to_point_mm'] = float(np.linalg.norm(np.asarray(plan['start_m']) - pt) * 1e3)
    upper = joint['upper']
    out['cap_displacement_at_upper_along_plan_direction_mm'] = float(axis @ dirn * upper * 1e3)
    (a.out / 'pair_check.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps({k: out[k] for k in ('rays_from_cap_faces', 'shell_hit_from_start_towards_cap_mm', 'start_to_point_mm',
                                          'cap_displacement_at_upper_along_plan_direction_mm', 'visual_shell_y_max_m')}, indent=1))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    n = np.array([1., 0., 0.])  # section plane x = cap centre (y-z view)
    fig, ax = plt.subplots(figsize=(10, 6))
    pf_tri = pv[pf]
    layers = [(vshell_t, 'sim_visual shell', '#9e9e9e', 2.5, '-'), (mshell, 'collision shell (meshbase)', '#257de0', 1.2, '-'),
              (vpair_t, 'visual Pair cap, rest', '#00b894', 2.0, '-'),
              (pf_tri + axis * upper, 'Pair collision at the contract upper limit (q = +1.04 mm)', '#ec4647', 1.5, '--')]
    for tri, label, colour, width, style in layers:
        sg = plane_segments(tri, centre, n)
        xy = np.stack([sg[..., 1] * 1e3, sg[..., 2] * 1e3], -1)
        ax.add_collection(LineCollection(xy, colors=colour, linewidths=width, linestyles=style, label=label))
    s0, p0 = np.asarray(plan['start_m']), pt
    ax.add_patch(plt.Circle((s0[1]*1e3, s0[2]*1e3), 4., fill=False, color='#f47230', lw=1.2, label='T4 probe sphere at start (r 4 mm)'))
    ax.annotate('', xy=(p0[1]*1e3, p0[2]*1e3), xytext=(s0[1]*1e3, s0[2]*1e3),
                arrowprops=dict(arrowstyle='->', color='#f47230', lw=1.5))
    ax.annotate('', xy=((centre[1] + axis[1]*.004)*1e3, centre[2]*1e3 - 2.5), xytext=(centre[1]*1e3, centre[2]*1e3 - 2.5),
                arrowprops=dict(arrowstyle='->', color='#ec4647', lw=1.5))
    ax.text((centre[1] + axis[1]*.004)*1e3 + .3, centre[2]*1e3 - 2.5, 'contract +axis (q > 0)', color='#ec4647', fontsize=8, va='center')
    ax.text(s0[1]*1e3, s0[2]*1e3 + 4.6, 'T4 press direction', color='#f47230', fontsize=8, ha='center')
    ax.set_xlim(centre[1]*1e3 - 10, centre[1]*1e3 + 14)
    ax.set_ylim(centre[2]*1e3 - 8, centre[2]*1e3 + 8)
    ax.set_aspect('equal')
    ax.set_xlabel('y (mm), simulation frame; +y = top edge, -y = toward the grips')
    ax.set_ylabel('z (mm), up')
    ax.set_title('Pair: section x = cap centre (motion contract vs frozen T4 plan)', loc='left')
    ax.legend(frameon=False, fontsize=8, loc='lower left')
    ax.grid(True, color='#e6e6e6', lw=.6)
    fig.tight_layout()
    fig.savefig(a.out / 'pair_section.png', dpi=120)


if __name__ == '__main__':
    main()
