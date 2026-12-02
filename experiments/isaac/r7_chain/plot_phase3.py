"""Three phase-3 figures from output/p3 (diagnostic runs only).

1. stall_vs_vmax.png: R7 T4_L3 with the authored 0.2 m/s click velocity limit vs the
   runtime 10 m/s variant: click q, click joint velocity, probe contact force and the
   click joint's axial force on left_stick_x_frame.
2. break_summary.png: force at the first sample with click q > 0.2 mm for every variant
   (or the maximum force reached without a break), with the shaft tilt at that moment.
3. force_paths.png: stick-frame top view of where each path loads left_stick: the T3P
   point, the T4 probe contact centroids (R7, baseline, offset variants).
"""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def t4_rows(d):
    return [json.loads(x) for x in (d / 'diag_contacts.jsonl').read_text().splitlines()]


def stick_force(r, side):
    return sum(p['force_norm_n'] for e in r['pairs'] if e['sensor'] == side + '_stick' for p in e['pairs'])


def stall(root, out):
    fig, axes = plt.subplots(3, 2, figsize=(14, 10), sharex=True)
    for col, (name, title) in enumerate((('stall_r7_L3', 'R7 T4_L3, click max joint velocity 0.2 m/s (authored)'),
                                         ('d_r7_L3_click_vmax10', 'R7 T4_L3, click max joint velocity 10 m/s (runtime variant)'))):
        d = root / name
        st = json.loads((d / 'diag_static.json').read_text())
        rows = t4_rows(d)
        n = np.arange(len(rows))
        rot1 = st['joint_frames']['left_stick_click']['localRot1_wxyz']
        q = np.array([r['q']['left_stick_click'] for r in rows]) * 1e3
        qd = np.array([r['qd']['left_stick_click'] for r in rows])
        f = np.array([stick_force(r, 'left') for r in rows])
        joint = np.array([(R(r['body_pose_w']['left_stick_x_frame'][3:]) @ R(rot1) @ np.array(r['incoming_joint_wrench_raw']['left_stick_x_frame'][:3]))[2] for r in rows])
        axes[0, col].plot(n, q, 'k')
        axes[0, col].set_ylabel('left_stick_click q (mm)\n0 = unpressed lower limit, 0.4 = pressed upper limit')
        axes[0, col].set_title(title, fontsize=10)
        axes[1, col].plot(n, qd, 'tab:purple')
        for v in (.2, -.2):
            axes[1, col].axhline(v, color='0.6', ls='--', lw=.8)
        axes[1, col].set_ylabel('click joint velocity (m/s)\n+ = toward pressed; dashed = +/-0.2')
        axes[2, col].plot(n, f, label='probe contact force on left_stick (N)')
        axes[2, col].plot(n, joint, label='click joint force on left_stick_x_frame, body +Z (N)')
        axes[2, col].axhline(7.4, color='tab:red', ls=':', lw=1, label='click preload 7.4 N')
        axes[2, col].set_ylabel('force (N)')
        axes[2, col].set_xlabel('sample (4 ms)')
        axes[2, col].legend(fontsize=8, loc='upper left')
        axes[2, col].set_xlim(450, 1000)
    fig.tight_layout()
    fig.savefig(out / 'stall_vs_vmax.png', dpi=100)
    plt.close(fig)


def summary(root, out):
    entries = []
    for d in sorted(root.iterdir()):
        r = json.loads((d / 'result.json').read_text())
        if 'break_first_q_over_0p2mm' in r:
            b = r['break_first_q_over_0p2mm']
            rows = [json.loads(x) for x in (d / 'trace.jsonl').read_text().splitlines()]
            if b:
                entries.append((d.name, b['applied_vertical_n'], True, b['shaft_angle_deg']))
            else:
                entries.append((d.name, max(x['applied_vertical_n'] for x in rows), False, max(x['shaft_angle_deg'] for x in rows)))
        else:
            side = 'left' if 'L3' in d.name else 'right'
            rows = t4_rows(d)
            k = next((i for i, x in enumerate(rows) if x['q'][side + '_stick_click'] > 2e-4), None)
            tilt = lambda x: math.degrees(max(abs(x['q'][side + '_stick_x']), abs(x['q'][side + '_stick_y'])))
            if k is not None:
                entries.append((d.name, stick_force(rows[k], side), True, tilt(rows[k])))
            else:
                entries.append((d.name, max(stick_force(x, side) for x in rows), False, max(tilt(x) for x in rows)))
    fig, ax = plt.subplots(figsize=(12, .38 * len(entries) + 1.5))
    for i, (name, force, broke, tilt) in enumerate(entries):
        ax.barh(i, force, color='tab:green' if broke else 'tab:red', hatch=None if broke else '//')
        ax.text(force + .15, i, f'{force:.2f} N, tilt {tilt:.3f} deg' + ('' if broke else ' (no break; max force)'), va='center', fontsize=8)
    ax.axvline(7.4, color='k', ls=':', lw=1)
    ax.set_yticks(range(len(entries)))
    ax.set_yticklabels([e[0] for e in entries], fontsize=8)
    ax.invert_yaxis()
    ax.set_xlim(0, 24)
    ax.set_xlabel('force on the stick at the first sample with click q > 0.2 mm (green) or max force without break (red); dotted = 7.4 N preload')
    ax.set_title('Phase-3 diagnostic variants: point-force path (a_, ac_, h_) and T4 probe path (stall_, b_, c_, d_, e_)', fontsize=10)
    fig.tight_layout()
    fig.savefig(out / 'break_summary.png', dpi=100)
    plt.close(fig)


def paths(root, out):
    fig, ax = plt.subplots(figsize=(8, 8))
    t = np.linspace(0, 2 * np.pi, 200)
    ax.plot(9.5899 * np.cos(t), 9.5899 * np.sin(t), color='0.7', lw=1, label='cap radius 9.59 mm (T3P geometry)')
    ax.plot([4.7949], [0], 'r*', ms=14, label='T3P point (4.79, 0, 17.07) mm: 8.14 N along shell -Z + 1 N along +x')
    for name, colour in (('stall_r7_L3', 'tab:blue'), ('stall_baseline_L3', 'tab:orange'), ('b_r7_L3_probe_x+0.00025', 'tab:green'),
                         ('b_r7_L3_probe_x+0.0005', 'tab:olive'), ('b_r7_L3_probe_x+0.001', 'tab:purple')):
        rows = t4_rows(root / name)
        pts = []
        for r in rows:
            if r['q']['left_stick_click'] > 1e-5:
                continue
            pose = r['body_pose_w']['left_stick']
            rot = R(pose[3:])
            for e in r['pairs']:
                if e['sensor'] != 'left_stick':
                    continue
                for p in e['pairs']:
                    for c in p['contacts']:
                        pts.append(rot.T @ (np.asarray(c['position_m']) - np.asarray(pose[:3])))
        pts = np.asarray(pts) * 1e3
        if len(pts):
            ax.scatter(pts[:, 0], pts[:, 1], s=4, color=colour, alpha=.4, label=f'{name}: T4 probe contact points before break ({len(pts)})')
    ax.set_aspect('equal')
    ax.set_xlim(-6, 6)
    ax.set_ylim(-6, 6)
    ax.axhline(0, color='0.85', lw=.5)
    ax.axvline(0, color='0.85', lw=.5)
    ax.set_xlabel('left_stick frame x (mm)')
    ax.set_ylabel('left_stick frame y (mm)')
    ax.set_title('Where each path loads left_stick (top view, stick frame)', fontsize=10)
    ax.legend(fontsize=7, loc='lower left')
    fig.tight_layout()
    fig.savefig(out / 'force_paths.png', dpi=100)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True, help='output/p3')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    stall(a.root, a.out)
    summary(a.root, a.out)
    paths(a.root, a.out)


if __name__ == '__main__':
    main()
