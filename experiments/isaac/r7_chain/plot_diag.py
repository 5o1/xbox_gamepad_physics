"""Three diagnostic figures from t4_contact_diag.py outputs (baseline vs R7).

1. left_stick_well_sections.png: sections of the controller_body and left_stick
   collision triangles through the left click origin (planes normal to body X and
   body Y), stick at rest and translated 0.4 mm along the click axis.
2/3. contacts_T4_L3.png, contacts_T4_R3.png: per set, click travel and every
   reported contact pair's force over the press, and the reported contact points
   in the stick link frame (top view), coloured by sample.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

LABELS = ('baseline', 'r7')


def segments(triangles, origin, normal):
    d = (triangles - origin) @ normal
    out = []
    for tri, dist in zip(triangles, d):
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (dist[i] > 0) != (dist[j] > 0):
                t = dist[i] / (dist[i] - dist[j])
                pts.append(tri[i] + t * (tri[j] - tri[i]))
        if len(pts) == 2:
            out.append(pts)
    return np.asarray(out).reshape(-1, 2, 3)


def short(path):
    return path.rsplit('/', 1)[-1] if '/Links/' in path or path.startswith('/World/') else path


def rotate_inverse(q, v):
    w, x, y, z = q
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return v @ r


def sections(root, out):
    fig, axes = plt.subplots(2, 2, figsize=(13, 10))
    for row, label in enumerate(LABELS):
        base = root / 'output' / f'diag_{label}' / 'T4_L3'
        m = np.load(base / 'diag_meshes.npz')
        g = json.loads((base / 'diag_geometry.json').read_text())['sticks']['left']['clearance']
        o, axis = m['left_click_origin_body_m'], m['left_click_axis_body']
        for col, (normal, h, name) in enumerate(((np.array([0., 1., 0.]), 0, 'x'), (np.array([1., 0., 0.]), 1, 'y'))):
            ax = axes[row, col]
            for tris, colour, style, tag in ((m['left_body_triangles_within_30mm_body_m'], '0.35', '-', 'controller_body'),
                                             (m['left_stick_triangles_body_m'], 'tab:blue', '-', 'left_stick rest'),
                                             (m['left_stick_triangles_body_m'] + .0004 * axis, 'tab:red', '--', 'left_stick +0.4 mm')):
                s = segments(tris, o, normal)
                for k, seg in enumerate(s):
                    ax.plot((seg[:, h] - o[h]) * 1e3, (seg[:, 2] - o[2]) * 1e3, color=colour, ls=style, lw=.8,
                            label=tag if k == 0 else None)
            ax.set_aspect('equal')
            ax.set_xlim(-14, 14)
            ax.set_ylim(-8, 22)
            ax.set_xlabel(f'body {name} - click origin (mm)')
            ax.set_ylabel('body z - click origin (mm)')
            ax.set_title(f'{label}: section through left click origin, plane normal body {"y" if col == 0 else "x"}\n'
                         f'exact min clearance rest {g[0]["exact_min_m"] * 1e3:.3f} mm, at 0.4 mm {g[-1]["exact_min_m"] * 1e3:.3f} mm', fontsize=9)
            ax.legend(fontsize=7, loc='upper right')
    fig.tight_layout()
    fig.savefig(out / 'left_stick_well_sections.png', dpi=110)
    plt.close(fig)


def contacts(root, out, case, side):
    fig, axes = plt.subplots(2, 3, figsize=(17, 9))
    for row, label in enumerate(LABELS):
        base = root / 'output' / f'diag_{label}' / case
        rows = [json.loads(x) for x in (base / 'diag_contacts.jsonl').read_text().splitlines()]
        n = np.arange(len(rows))
        click = np.array([r['q'][side + '_stick_click'] for r in rows]) * 1e3
        ax = axes[row, 0]
        ax.plot(n, click, color='k')
        ax.set_ylabel(f'{side}_stick_click q (mm)')
        ax.set_xlabel('sample (4 ms)')
        ax.set_title(f'{label} {case}: click travel', fontsize=9)
        ax2 = axes[row, 1]
        names = sorted({(e['sensor'], short(p['other'])) for r in rows for e in r['pairs'] for p in e['pairs']})
        for a, b in names:
            f = [sum(p['force_norm_n'] for e in r['pairs'] if e['sensor'] == a for p in e['pairs'] if short(p['other']) == b) for r in rows]
            ax2.plot(n, f, label=f'{a} - {b}')
        for sensor in sorted({e['sensor'] for r in rows for e in r['pairs']}):
            f = [sum(e['net_force_norm_n'] for e in r['pairs'] if e['sensor'] == sensor) for r in rows]
            ax2.plot(n, f, ls=':', color='k', lw=1, label=f'{sensor} unfiltered net')
        ax2.set_ylabel('contact force magnitude (N)')
        ax2.set_xlabel('sample (4 ms)')
        ax2.set_title(f'{label} {case}: every recorded pair ({len(names)}) and unfiltered net', fontsize=9)
        ax2.legend(fontsize=7)
        ax3 = axes[row, 2]
        xs, ys, cs = [], [], []
        for i, r in enumerate(rows):
            pose = r['body_pose_w'][side + '_stick']
            for e in r['pairs']:
                if e['sensor'] != side + '_stick':
                    continue
                for c in (c for p in e['pairs'] for c in p['contacts']):
                    local = rotate_inverse(pose[3:], np.asarray(c['position_m']) - np.asarray(pose[:3]))
                    xs.append(local[0] * 1e3)
                    ys.append(local[1] * 1e3)
                    cs.append(i)
        sc = ax3.scatter(xs, ys, c=cs, s=6, cmap='viridis')
        ax3.set_aspect('equal')
        ax3.set_xlim(-2.5, 2.5)
        ax3.set_ylim(-2.5, 2.5)
        ax3.axhline(0, color='0.8', lw=.5)
        ax3.axvline(0, color='0.8', lw=.5)
        ax3.set_xlabel(f'{side}_stick frame x (mm)')
        ax3.set_ylabel(f'{side}_stick frame y (mm)')
        ax3.set_title(f'{label} {case}: contact points on {side}_stick ({len(xs)} point-samples)', fontsize=9)
        fig.colorbar(sc, ax=ax3, label='sample')
    fig.tight_layout()
    fig.savefig(out / f'contacts_{case}.png', dpi=100)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    sections(a.root, a.out)
    contacts(a.root, a.out, 'T4_L3', 'left')
    contacts(a.root, a.out, 'T4_R3', 'right')


if __name__ == '__main__':
    main()
