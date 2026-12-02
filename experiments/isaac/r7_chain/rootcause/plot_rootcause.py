"""Three figures for the stop-oscillation root-cause study (diagnostic data only).

Usage: python plot_rootcause.py --data DIR --out DIR
DIR holds full_model/ (rt_diag runs, sweep663/), minimal/ (minimal_stop.py JSON) and historical/.
"""
import argparse
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

S = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'axes.edgecolor': TEXT2, 'axes.labelcolor': TEXT, 'xtick.color': TEXT2, 'ytick.color': TEXT2,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': .6, 'font.size': 9,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2})


def fig_q1(data, out):
    k = np.arange(17)
    full = [json.loads((data / 'full_model/sweep663' / f'k{i}.json').read_text()) for i in k]
    def force(state):
        return sum(np.linalg.norm(i) for c in state['contacts'] for i in c['impulse_ns']) / .004
    probe_full = [-f['after_sweep_step']['ball_velocity'][2] for f in full]  # press axis ~ world -z
    force_full = [force(f['after_sweep_step']) for f in full]
    dip_full = [f['after_next_step']['q'] * 1e3 for f in full]
    mins = {}
    for flag in (0, 1):
        d = json.loads((data / f'minimal/c_sweep251_ext{flag}_64.json').read_text())
        mins[flag] = d['sweep']
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.9))
    ax = axes[0]
    ax.plot(k, probe_full, '-o', ms=4, color=S[0], label='full model, flag off')
    ax.plot(k, [s['probe_qd'] for s in mins[0]], '-s', ms=4, color=S[1], label='1-DOF repro, flag off')
    ax.plot(k, [s['probe_qd'] for s in mins[1]], '-^', ms=4, color=S[2], label='1-DOF repro, flag on')
    ax.axhline(0, color=TEXT2, lw=.8)
    ax.set_xlabel('velocity iterations in the at-stop step')
    ax.set_ylabel('probe velocity at step end (m/s, + toward key)')
    ax.set_title('a) carried probe velocity', loc='left', color=TEXT)
    ax.legend(frameon=False)
    ax = axes[1]
    ax.plot(k, force_full, '-o', ms=4, color=S[0], label='full model, flag off')
    ax.plot(k, [sum(c['force_n'] for c in s['contacts'] if 'ball' in c['pair']) for s in mins[0]], '-s', ms=4, color=S[1],
            label='1-DOF repro, flag off')
    ax.plot(k, [sum(c['force_n'] for c in s['contacts'] if 'ball' in c['pair']) for s in mins[1]], '-^', ms=4, color=S[2],
            label='1-DOF repro, flag on')
    ax.set_xlabel('velocity iterations in the at-stop step')
    ax.set_ylabel('probe-key contact impulse / dt (N)')
    ax.set_title('b) contact impulse accumulated in that step', loc='left', color=TEXT)
    ax.legend(frameon=False)
    ax = axes[2]
    ax.plot(k, dip_full, '-o', ms=4, color=S[0], label='full model L3, flag off')
    ax.axhline(.4, color=TEXT2, lw=.8, ls=':')
    ax.text(16, .402, '0.4 mm stop', ha='right', va='bottom', color=TEXT2)
    ax.set_xlabel('velocity iterations in the PREVIOUS (at-stop) step')
    ax.set_ylabel('click q at end of next step (mm)')
    ax.set_title('c) dip depth in the following step', loc='left', color=TEXT)
    fig.suptitle('Q1: velocity iterations turn the per-step preload impulse into probe recoil '
                 '(RoboTwin/SAPIEN a5, 4 ms, 64 position iterations; deterministic replay)', x=.01, ha='left', color=TEXT)
    fig.tight_layout()
    fig.savefig(out / 'q1_velocity_iteration_sweep.png', dpi=110)
    plt.close(fig)


def k_eff(c_n, sep_mm):
    return c_n / (-sep_mm * 1e-3)


def pred(n, dt, m_eff):
    n = np.asarray(n, float)
    return np.minimum(.8, 2 / np.sqrt(n)) * n**2 * m_eff / dt**2


def hist_points(path):
    pts = []
    for line in path.read_text().splitlines():
        m = re.search(r'key sep ([+-][\d.]+) mm F ([\d.]+) N \| shell (none|sep [+-][\d.]+ mm F ([\d.]+) N)', line)
        if m and float(m.group(1)) < -1e-3 and float(m.group(2)) > .05 and (m.group(4) is None or float(m.group(4)) < .05):
            pts.append(k_eff(float(m.group(2)), float(m.group(1))))
    return pts


def guide_points(trace):
    pts = []
    for line in trace.read_text().splitlines():
        r = json.loads(line)
        if r['probe']['phase'] not in ('press', 'hold'):
            continue
        key = shell = None
        for c in r['contacts']:
            other = [b for b in c['bodies'] if b != 'test_ball'][0]
            sep = min(p['separation_m'] for p in c['points'])
            f = sum(np.linalg.norm(p['impulse_ns']) for p in c['points']) / .004
            if other == 'guide':
                key = (sep, f)
            elif other == 'controller_body':
                shell = f
        if key and key[0] < -1e-5 and key[1] > .05 and (shell is None or shell < .05):
            pts.append(key[1] / -key[0])
    return pts


def fig_q2(data, out):
    m_key, m_probe = 2e-4, .05
    m_eff = 1 / (1/m_key + 1/m_probe)
    fig, ax = plt.subplots(figsize=(8.5, 5))
    n_all = np.array([5, 10, 20, 40, 64])
    meas4 = [k_eff(.2, json.loads((data / f'minimal/g_F0.2_ext1_{n}_1.json').read_text())['summary']['ball_key_separation_mm_mean']) for n in n_all]
    grid = np.linspace(4, 70, 200)
    ax.plot(grid, pred(grid, .004, m_eff), '-', color=S[0], lw=1.5, label='prediction, 0.2 g key, dt 4 ms')
    ax.plot(n_all, meas4, 'o', ms=8, color=S[0], label='1-DOF repro, 0.2 g key, dt 4 ms (F = 0.2 N)')
    meas1 = [k_eff(.2, json.loads((data / f'minimal/g_F0.2_dt1_ext1_{n}_1.json').read_text())['summary']['ball_key_separation_mm_mean']) for n in (10, 40)]
    ax.plot(grid, pred(grid, .001, m_eff), '--', color=S[1], lw=1.5, label='prediction, 0.2 g key, dt 1 ms')
    ax.plot([10, 40], meas1, 's', ms=8, color=S[1], label='1-DOF repro, 0.2 g key, dt 1 ms')
    m10 = 1 / (1/(10*m_key) + 1/m_probe)
    ax.plot(grid, pred(grid, .004, m10), ':', color=S[2], lw=1.5, label='prediction, 2 g key, dt 4 ms')
    ax.plot([10], [k_eff(.2, json.loads((data / 'minimal/g_F0.2_keymass10_ext1_10_1.json').read_text())['summary']['ball_key_separation_mm_mean'])],
            'D', ms=8, color=S[2], label='1-DOF repro, 2 g key, dt 4 ms')
    for label, path, n, col, mk in (('T4 View 2026-11-10 (v0.4.2 model)', 'historical/hist_view_10-1.txt', 10, S[6], 'v'),
                                     ('T4 View 2026-11-10 (v0.4.2 model)', 'historical/hist_view_64-16.txt', 64, S[6], 'v')):
        pts = hist_points(data / path)
        ax.plot([n]*len(pts), pts, mk, ms=8, color=col, mfc='none', label=label if n == 10 else None)
    for n, run in ((10, 'g_v2_ext1_101'), (64, 'g_v2_ext1_6416')):
        pts = guide_points(data / 'full_model' / run / 'Guide/trace.jsonl')
        ax.plot([n]*len(pts), pts, 'x', ms=8, color=S[7], label='T4 Guide, current main' if n == 10 else None)
    ax.set_xscale('log')
    ax.set_yscale('log')
    ax.set_xticks([5, 10, 20, 40, 64])
    ax.set_xticklabels(['5', '10', '20', '40', '64'])
    ax.set_xlabel('position iterations N (TGS substeps per step)')
    ax.set_ylabel('effective probe-key contact stiffness F / penetration (N/m)')
    ax.set_title('Q2: a 50 g probe on a 0.2 g key: contact stiffness k = min(0.8, 2/sqrt(N)) N^2 m_eff / dt^2\n'
                 '(velocity iterations and the external-force flag do not change it)', loc='left', color=TEXT)
    ax.legend(frameon=False, fontsize=8, loc='upper left')
    fig.tight_layout()
    fig.savefig(out / 'q2_contact_stiffness.png', dpi=110)
    plt.close(fig)


def fig_grid(data, out):
    rows = [('v1', 'g_v1_ext0_6416'), ('v1', 'g_v1_ext0_641'), ('v1', 'g_v1_ext0_101'), ('v1', 'g_v1_ext0_1016'),
            ('v1', 'g_v1_ext1_6416'), ('v1', 'g_v1_ext1_641'), ('v1', 'g_v1_ext1_101'), ('v1', 'g_v1_ext1_1016'),
            ('v1', 'p_v1_ext0_6416_tgt'), ('v1', 'd1_v1_ext0_101'),
            ('v2', 'g_v2_ext0_6416'), ('v2', 'g_v2_ext0_641'), ('v2', 'g_v2_ext0_101'), ('v2', 'g_v2_ext0_1016'),
            ('v2', 'g_v2_ext1_6416'), ('v2', 'g_v2_ext1_641'), ('v2', 'g_v2_ext1_101'), ('v2', 'g_v2_ext1_1016'),
            ('v2', 'p_v2_ext0_6416_tgt'), ('v2', 'd1_v2_ext0_101')]
    cols = ['L3', 'R3', 'Guide', 'View', 'Menu']
    vals, labels, counts = [], [], []
    for suite, name in rows:
        res = json.loads((data / 'full_model' / name / 'results.json').read_text())
        var = json.loads((data / 'full_model' / name / 'diagnostic_variant.json').read_text())
        rb = var['readback']
        it = rb['left_stick_click']['gamepad_iterations']
        dt = rb['left_stick_click']['scene_timestep']
        r = {x['case']: x for x in res['results']}
        vals.append([r[c].get('target_min') or 0. for c in cols])
        extra = ', preload in drive target' if var.get('click_preload_as_target') else ''
        labels.append('%s  flag %s  %d/%d  %g ms%s' % (suite, 'on ' if rb['external_forces_every_iteration'] else 'off',
                                                      it[0], it[1], round(dt*1e3, 3), extra))
        counts.append('%d/26' % res['summary']['counts']['passed'])
    v = np.array(vals)
    fig, ax = plt.subplots(figsize=(9.5, 7.2))
    cmap = matplotlib.colors.LinearSegmentedColormap.from_list('blue', ['#ffffff', '#84b9f3', '#2370cd', '#0e3d7e'])
    ax.imshow(v, cmap=cmap, vmin=0, vmax=1, aspect='auto')
    for i in range(v.shape[0]):
        for j in range(v.shape[1]):
            ok = v[i, j] >= .95
            ax.text(j, i, '%.3f%s' % (v[i, j], '' if ok else ' FAIL'), ha='center', va='center', fontsize=8,
                    color='#ffffff' if v[i, j] > .6 else TEXT, fontweight='normal' if ok else 'bold')
        ax.text(len(cols) - .35, i, counts[i], ha='left', va='center', fontsize=8, color=TEXT)
    ax.set_xticks(range(len(cols)))
    ax.set_xticklabels(cols)
    ax.set_yticks(range(len(labels)))
    ax.set_yticklabels(labels, fontsize=8)
    ax.text(len(cols) - .35, len(rows) - .1, 'passed', ha='left', va='top', fontsize=9, color=TEXT2)
    ax.grid(False)
    ax.set_title('Full model T4 target_min (pass >= 0.95), RoboTwin/SAPIEN a5, main e72e26b, one factor per row\n'
                 'flag = eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS; iterations = gamepad position/velocity', loc='left', color=TEXT, fontsize=9)
    fig.tight_layout()
    fig.savefig(out / 'full_model_grid.png', dpi=110)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    fig_q1(a.data, a.out)
    fig_q2(a.data, a.out)
    fig_grid(a.data, a.out)


if __name__ == '__main__':
    main()
