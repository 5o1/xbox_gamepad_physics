"""Three phase-4 figures (end-stop chatter) from isaac_chatter.py and sapien_chatter.py outputs.

1. chatter_isaac_r7_L3.png: R7 T4_L3 hold window at 4 ms physics steps: click q and probe depth,
   contact force and the probe PD command, and the click velocity readback.
2. isaac_variants.png: hold peak-to-peak click travel and the fraction of steps at the stop per variant.
3. engines_dt.png: click q over the hold window, SAPIEN 4 ms vs 1 ms (L3, R3) and Isaac R7 L3 at 4/2/1 ms.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--analysis', type=Path, required=True)
    p.add_argument('--sapien', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    report = json.loads((a.analysis / 'isaac_chatter.json').read_text())
    series = json.loads((a.analysis / 'isaac_chatter_series.json').read_text())
    sapien = json.loads(a.sapien.read_text())

    s = series['char_r7_L3']
    n = np.arange(len(s['q_m']))
    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    ax[0].plot(n, np.asarray(s['q_m']) * 1e3, 'k.-', label='click q (mm)')
    ax[0].axhline(.4, color='tab:red', ls=':', label='0.4 mm stop')
    depth = np.asarray(s['probe_depth_m']) * 1e3
    ax[0].plot(n, depth - depth.mean() + .385, '.-', color='tab:blue', label='probe depth, offset to share axis (mm)')
    ax[0].legend(fontsize=8)
    ax[0].set_ylabel('mm')
    ax[0].set_title('R7 T4_L3 hold, click max velocity 10 m/s, physics step 4 ms (one row per physics step)', fontsize=10)
    ax[1].plot(n, s['contact_n'], '.-', label='probe contact force on left_stick (N)')
    ax[1].plot(n, s['command_n'], '.-', label='probe PD command along press (N); cap 16 N')
    ax[1].axhline(7.8, color='tab:red', ls=':', label='click restoring force at the stop: 7.4 + 1000*0.0004 = 7.8 N')
    ax[1].legend(fontsize=8)
    ax[1].set_ylabel('N')
    ax[2].plot(n, s['qd'], '.-', color='tab:purple', label='native click velocity readback (m/s)')
    ax[2].plot(n[1:], np.diff(s['q_m']) / .004, '.-', color='0.5', label='finite difference of q (m/s)')
    ax[2].legend(fontsize=8)
    ax[2].set_ylabel('m/s')
    ax[2].set_xlabel('physics step in hold window')
    fig.tight_layout()
    fig.savefig(a.out / 'chatter_isaac_r7_L3.png', dpi=100)
    plt.close(fig)

    names = [k for k in report if not k.startswith('a_')] + [k for k in report if k.startswith('a_')]
    fig, ax = plt.subplots(figsize=(12, .45 * len(names) + 1.5))
    for i, k in enumerate(names):
        m = report[k]
        ax.barh(i, m['q_peak_to_peak_mm'], color='tab:red' if m['fraction_steps_at_stop'] > 0 else 'tab:green')
        extra = f"  at stop {m['fraction_steps_at_stop']*100:.0f}% | dt {m['physics_dt_s']*1e3:.0f} ms | q {m['q_min_mm']:.4f}-{m['q_max_mm']:.4f} mm"
        if m.get('score') is not None:
            extra += f" | target_min {m['score']:.3f}"
        ax.text(m['q_peak_to_peak_mm'] + .003, i, f"{m['q_peak_to_peak_mm']:.4f} mm" + extra, va='center', fontsize=7)
    ax.set_yticks(range(len(names)))
    ax.set_yticklabels(names, fontsize=8)
    ax.invert_yaxis()
    ax.set_xlim(0, .62)
    ax.set_xlabel('hold-window peak-to-peak click travel (mm); red = touches the 0.4 mm stop')
    ax.set_title('Isaac phase-4 variants (all with click max velocity 10 m/s)', fontsize=10)
    fig.tight_layout()
    fig.savefig(a.out / 'isaac_variants.png', dpi=100)
    plt.close(fig)

    fig, ax = plt.subplots(1, 2, figsize=(15, 5), sharey=True)
    for key, style in (('rt.004/L3', 'r.-'), ('rt.004/R3', 'm.-'), ('rt.001/L3', 'b-'), ('rt.001/R3', 'c-')):
        x = sapien['series'][key]
        t = (np.asarray(x['t_s']) - x['t_s'][0]) * 1e3
        ax[0].plot(t, np.asarray(x['q_m']) * 1e3, style, ms=3, lw=.8, label=f"SAPIEN {key} (p-p {sapien['report'][key]['q_peak_to_peak_mm']:.4f} mm)")
    for key, style in (('char_r7_L3', 'r.-'), ('c_r7_L3_physics_dt_0.002', 'g.-'), ('c_r7_L3_physics_dt_0.001', 'b-')):
        x = series[key]
        t = np.asarray(x['t_s']) * 1e3
        ax[1].plot(t, np.asarray(x['q_m']) * 1e3, style, ms=3, lw=.8, label=f"Isaac {key} (p-p {report[key]['q_peak_to_peak_mm']:.4f} mm)")
    for axis, title in zip(ax, ('RoboTwin/SAPIEN existing T4 traces (read-only)', 'Isaac R7 T4_L3, click vmax 10 m/s')):
        axis.axhline(.4, color='k', ls=':', lw=.8)
        axis.set_xlabel('time in hold window (ms)')
        axis.set_title(title, fontsize=10)
        axis.legend(fontsize=7, loc='lower left')
        axis.set_xlim(0, 200)
    ax[0].set_ylabel('click q (mm)')
    ax[0].set_ylim(.34, .405)
    fig.tight_layout()
    fig.savefig(a.out / 'engines_dt.png', dpi=100)
    plt.close(fig)


if __name__ == '__main__':
    main()
