"""Two figures for the RoboTwin v2 4 ms L3/R3 diagnostic variants (from diag_rt_v2_metrics.json).

1. rt_v2_L3_hold_q.png: L3 click q over the 0.5 s hold window per variant (one row per 4 ms
   acceptance step; substep variants show the state after the last substep).
2. rt_v2_variants_pp.png: hold-window peak-to-peak (L3, R3) per variant.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

LABELS = [
    ('diag_v2_4ms_ref', '4 ms, gamepad 64/16 (current policy)'),
    ('diag_v2_gp641', '4 ms, gamepad 64/1'),
    ('diag_v2_gp101', '4 ms, gamepad 10/1'),
    ('diag_v2_gp1016', '4 ms, gamepad 10/16'),
    ('diag_v2_sub1ms_policy', '1 ms substeps, gamepad 10/1 (1 ms policy)'),
    ('diag_v2_sub1ms_6416', '1 ms substeps, gamepad 64/16'),
    ('diag_v2_stop1mm', '4 ms 64/16, click stop raised to 1 mm'),
    ('diag_v2_clickdamp4', '4 ms 64/16, click drive damping x4'),
    ('diag_v2_probe6416', '4 ms 64/16, probe iterations 64/16'),
]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--metrics', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    data = json.loads(a.metrics.read_text())
    report, series = data['report'], data['series']
    fig, axes = plt.subplots(len(LABELS), 1, figsize=(11, 2.0*len(LABELS)), sharex=True)
    for ax, (key, label) in zip(axes, LABELS):
        s = series[key + '/L3']
        t = (np.asarray(s['t_s']) - s['t_s'][0]) * 1e3
        ax.plot(t, np.asarray(s['q_m']) * 1e3, 'k.-', ms=3, lw=.8)
        ax.axhline(.4, color='tab:red', ls=':', lw=.8)
        m = report[key + '/L3']
        ax.set_title(f'{label}: L3 peak-to-peak {m["q_peak_to_peak_mm"]:.4f} mm', fontsize=9, loc='left')
        ax.set_ylabel('q (mm)', fontsize=8)
    axes[-1].set_xlabel('time in hold window (ms); red dotted = 0.4 mm stop')
    fig.tight_layout()
    fig.savefig(a.out / 'rt_v2_L3_hold_q.png', dpi=90)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(11, 5))
    y = np.arange(len(LABELS))
    for offset, case, colour in ((-.2, 'L3', 'tab:blue'), (.2, 'R3', 'tab:orange')):
        values = [report[k + '/' + case]['q_peak_to_peak_mm'] for k, _ in LABELS]
        ax.barh(y + offset, values, height=.38, color=colour, label=case)
        for yy, v in zip(y + offset, values):
            ax.text(v + .003, yy, f'{v:.4f}', va='center', fontsize=7)
    ax.set_yticks(y)
    ax.set_yticklabels([l for _, l in LABELS], fontsize=8)
    ax.invert_yaxis()
    ax.set_xlabel('hold-window peak-to-peak click travel (mm), RoboTwin/SAPIEN a5, probe v2')
    ax.legend()
    fig.tight_layout()
    fig.savefig(a.out / 'rt_v2_variants_pp.png', dpi=100)
    plt.close(fig)


if __name__ == '__main__':
    main()
