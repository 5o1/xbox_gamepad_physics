"""Figures for the Isaac 4 ms stick-tilt diagnosis (diagnostic; checkout-only).

python3 plot_tilt.py OUTPUT_ROOT FIGURE_DIR
  1. t4_mechanism.png: v1 left_y_pos, production (flag on) vs physx_default (flag off), GPU 4 ms
  2. stop_angle_repro.png: minimal repro gap to the native cone per configuration, iteration scaling, traces
"""
import gzip
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker

S = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
GRID = '#e6e6e6'; TEXT = '#191919'; TEXT2 = '#666666'
NATIVE = .998 * 0.4014257279586958
GOAL_Q = .98 * 0.4014257279586958


def load(run):
    run = Path(run)
    path = run / 'diag.jsonl'
    stream = path.open() if path.exists() else gzip.open(str(path) + '.gz', 'rt')
    diag = [json.loads(l) for l in stream][1:]
    diag = {r['step']: r for r in diag}
    trace = [json.loads(l) for l in (run / 'trace.jsonl').open()]
    result = json.loads((run / 'result.json').read_text())
    return diag, trace, result


def t4_panel(axes, run, title, colour):
    diag, trace, result = load(run)
    term = result['score']['termination']
    press_start = next(t['step'] for t in trace if t['probe']['phase'] == 'press')
    rows = [(t, diag[t['step']]) for t in trace if t['step'] in diag and t['probe']['phase'] in ('press', 'hold', 'withdraw')]
    time = [(t['step'] - press_start) * .004 for t, _ in rows]
    qy = [d['q'][1] for _, d in rows]
    cone = [d['cone_angle_rad'][0] for _, d in rows]
    contact = [max(1e-3, sum(c['force_n'] for c in d['contacts'].get('left_stick', []))) for _, d in rows]
    probe = [math.sqrt(sum(x * x for x in t['probe']['force_n'])) for t, _ in rows]
    start = trace[0]['probe']['target_m']
    plan_dir = (0., -1., 0.)
    progress = [sum((p - s) * dd for p, s, dd in zip(t['probe']['pose'][:3], rows[0][0]['probe']['target_m'], plan_dir)) * 1e3 for t, _ in rows]
    stroke = [t['probe']['stroke_m'] * 1e3 for t, _ in rows]
    t_term = (term['step'] - press_start) * .004
    a = axes[0]
    a.plot(time, qy, color=colour, lw=1.4, label='pushed hinge q_y')
    a.plot(time, cone, color=S[6], lw=.9, ls='--', label='shaft (cone) angle')
    a.axhline(NATIVE, color=S[7], lw=.9, label=f'native cone stop {NATIVE:.4f} rad')
    a.axhline(GOAL_Q, color=TEXT2, lw=.9, ls=':', label=f'press-stop signal goal 0.98 (q_y {GOAL_Q:.4f})')
    a.axvline(t_term, color=TEXT2, lw=.8)
    a.set_ylim(.375, .41); a.set_ylabel('angle (rad)')
    a.set_title(title, loc='left', fontsize=9, color=TEXT)
    b = axes[1]
    b.semilogy(time, contact, color=colour, lw=.9, label='stick contact, sum of points (N)')
    b.semilogy(time, probe, color=S[3], lw=1.2, label='probe command force (N)')
    b.axvline(t_term, color=TEXT2, lw=.8)
    b.set_ylim(.05, 400); b.set_ylabel('force (N)')
    c = axes[2]
    c.plot(time, progress, color=colour, lw=1.2, label='ball progress along press (mm)')
    c.plot(time, stroke, color=S[3], lw=1.0, ls='--', label='commanded stroke (mm)')
    c.axvline(t_term, color=TEXT2, lw=.8)
    c.set_ylabel('mm'); c.set_xlabel('time since press start (s)')
    for ax in axes:
        ax.grid(True, color=GRID, lw=.6)
        ax.set_xlim(2.0, max(time))
    return t_term


def figure_t4(root, out):
    fig, axes = plt.subplots(3, 2, figsize=(14, 9), sharex='col', gridspec_kw={'height_ratios': [1.3, 1, 1]})
    t_on = t4_panel(axes[:, 0], root / 'diag/base_v1_prod_gpu_left_y_pos',
                    'flag on (production): press never reaches the 0.98 goal; probe saturates; ball passes the cap', S[7])
    t_off = t4_panel(axes[:, 1], root / 'v1_default_gpu/T4_left_y_pos',
                     'flag off (physx_default): goal reached at 1.1 N; hold at the stop', S[0])
    for ax in axes[:, 1]:
        ax.set_xlim(2.0, 4.2)
    for col in range(2):
        for ax in axes[:, col]:
            ax.legend(loc='best', fontsize=7, frameon=False)
    fig.suptitle('Isaac v1 T4 left_y_pos, GPU, 4 ms, gamepad iterations 32/1: per-step solver state (vertical line = press termination)',
                 x=.01, ha='left', color=TEXT, fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, .97))
    fig.savefig(out / 't4_mechanism.png', dpi=110)
    plt.close(fig)


def figure_repro(root, out):
    runs = {}
    for path in sorted((root / 'stop_angle').glob('*/stop_angle.json')):
        runs[path.parent.name] = json.loads(path.read_text())
    fig, axes = plt.subplots(1, 3, figsize=(17, 5.6), gridspec_kw={'width_ratios': [1.5, 1, 1.2]})
    order = [k for k in runs if runs[k]['summary']['load_n_m'] == .015 and runs[k]['summary']['dt_s'] == .004
             and runs[k]['summary']['iterations'] == [32, 1] or k.startswith('s05')]
    labels, gaps, colours = [], [], []
    for k in order:
        s = runs[k]['summary']
        flag = 'on' if s['scene_config'] == 'production' else 'off'
        extra = []
        if not s['click_preload']: extra.append('no preload')
        if not s['gravity']: extra.append('no gravity')
        if s['gpu_max_num_partitions']: extra.append(f"partitions {s['gpu_max_num_partitions']}")
        if s['mode'] == 'drive': extra.append('drive push')
        if not s['cone_enabled']: extra.append('cone off')
        if s['iterations'] != [32, 1]: extra.append(f"it {s['iterations']}")
        if s['dt_s'] != .004: extra.append(f"dt {s['dt_s']*1e3:g} ms")
        labels.append(f"{'GPU' if s['device'].startswith('cuda') else 'CPU'} flag {flag}" + (' | ' + ', '.join(extra) if extra else ''))
        gaps.append(s['gap_to_native_rad'] * 1e3)
        colours.append(S[7] if (s['device'].startswith('cuda') and flag == 'on' and s['click_preload'] and s['mode'] == 'torque'
                                and s['cone_enabled'] and s['dt_s'] == .004) else S[0])
    a = axes[0]
    y = list(range(len(labels)))
    a.barh(y, gaps, color=colours, height=.6)
    for yi, g in zip(y, gaps):
        a.text(g + .1 if g >= 0 else .1, yi, f'{g:+.2f}', va='center', fontsize=7, color=TEXT2)
    a.set_yticks(y); a.set_yticklabels(labels, fontsize=7); a.invert_yaxis()
    a.axvline(0, color=TEXT2, lw=.8)
    a.axvline((NATIVE - (GOAL_Q / math.cos(.0) )) * 1e3, color=TEXT2, lw=.8, ls=':')
    a.set_xlabel('stop short of the native cone (mrad); dotted = margin to the 0.98 goal with no cross-axis tilt')
    a.set_title('constant 0.015 N m link torque, 4 ms, 32/1 unless noted', loc='left', fontsize=9)
    a.grid(True, axis='x', color=GRID, lw=.6)
    b = axes[1]
    series = {'GPU flag on': (lambda s: s['device'].startswith('cuda') and s['scene_config'] == 'production' and s['click_preload'], S[7]),
              'GPU flag on, no preload': (lambda s: s['device'].startswith('cuda') and s['scene_config'] == 'production' and not s['click_preload'] and s['gravity'], S[3]),
              'CPU flag on': (lambda s: s['device'] == 'cpu' and s['scene_config'] == 'production', S[0]),
              'GPU flag off': (lambda s: s['device'].startswith('cuda') and s['scene_config'] == 'physx_default' and s['click_preload'], S[2])}
    for name, (keep, colour) in series.items():
        pts = sorted((r['summary']['iterations'][0], r['summary']['gap_to_native_rad'] * 1e3) for r in runs.values()
                     if keep(r['summary']) and r['summary']['mode'] == 'torque' and r['summary']['load_n_m'] == .015
                     and r['summary']['dt_s'] == .004 and r['summary']['cone_enabled'] and r['summary']['gravity'] and r['summary']['iterations'][1] == 1
                     and not r['summary']['gpu_max_num_partitions'])
        if pts:
            b.loglog([p[0] for p in pts], [max(p[1], 1e-2) for p in pts], marker='o', color=colour, lw=1.3, label=name)
    b.set_xlabel('gamepad position iterations'); b.set_ylabel('stop short of native cone (mrad)')
    b.set_xticks([16, 32, 64, 128]); b.set_xticklabels(['16', '32', '64', '128'])
    b.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    b.grid(True, which='both', color=GRID, lw=.6); b.legend(fontsize=7, frameon=False)
    b.set_title('iteration scaling (4 ms, 0.015 N m)', loc='left', fontsize=9)
    c = axes[2]
    for k, colour, name in (('s01_gpu_prod_dt4', S[7], 'GPU flag on'), ('s02_gpu_default_dt4', S[2], 'GPU flag off'),
                            ('s03_cpu_prod_dt4', S[0], 'CPU flag on'), ('s08_gpu_prod_dt4_noclick', S[3], 'GPU flag on, no preload'),
                            ('s11_gpu_prod_dt4_drive', S[6], 'GPU flag on, implicit drive push')):
        if k not in runs:
            continue
        rows = runs[k]['rows']
        c.plot([r['t'] for r in rows], [r['cone'] for r in rows], color=colour, lw=1.3, label=name)
    c.axhline(NATIVE, color=S[7], lw=.8, ls='--', label='native cone stop')
    c.axhline(GOAL_Q, color=TEXT2, lw=.8, ls=':', label='0.98 goal, in-axis')
    c.set_ylim(.39, .402); c.set_xlim(0, .3)
    c.set_xlabel('time (s)'); c.set_ylabel('shaft angle (rad)')
    c.grid(True, color=GRID, lw=.6); c.legend(fontsize=7, frameon=False, loc='lower right')
    c.set_title('stop-angle traces (no probe, no contact)', loc='left', fontsize=9)
    fig.suptitle('Minimal repro on the real asset: left stick pushed into the native cone loop joint', x=.01, ha='left', fontsize=10, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(out / 'stop_angle_repro.png', dpi=105)
    plt.close(fig)


if __name__ == '__main__':
    root, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    figure_t4(root, out)
    figure_repro(root, out)
