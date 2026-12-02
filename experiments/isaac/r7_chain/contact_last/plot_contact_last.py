"""One figure for the Isaac 107.3 contact-last light-key test (diagnostic data only).

Usage: python plot_contact_last.py --lk DIR_WITH_lk_JSON --out PNG
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

S = ['#257de0', '#f47230', '#00b894', '#f2a600']
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'axes.edgecolor': TEXT2, 'axes.labelcolor': TEXT, 'xtick.color': TEXT2, 'ytick.color': TEXT2,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': .6, 'font.size': 9,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--lk', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    n = [10, 32, 64]
    m_eff = 1 / (1/2e-4 + 1/.05)
    series = [('cpu', 0, S[0], 'o', '-'), ('cuda', 0, S[0], 's', ':'), ('cpu', 1, S[1], 'o', '-'), ('cuda', 1, S[1], 's', ':')]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4))
    grid = np.linspace(8, 70, 100)
    axes[0].plot(grid, np.minimum(.8, 2/np.sqrt(grid))*grid**2*m_eff/.004**2, color=TEXT2, lw=1.2, ls='--',
                 label='prediction (contact solved first)')
    for dev, cl, col, mk, ls in series:
        d = [json.loads((a.lk / f'{dev}_cl{cl}_n{k}_F0.2.json').read_text())['summary'] for k in n]
        label = f"contact-last {'on' if cl else 'off'}, {'CPU' if dev == 'cpu' else 'GPU'}"
        axes[0].plot(n, [x['k_eff_n_per_m'] for x in d], ls, marker=mk, ms=7, color=col, label=label)
        axes[1].plot(n, [x['press_travel_mm_mean'] for x in d], ls, marker=mk, ms=7, color=col, label=label)
    axes[0].set_xscale('log')
    axes[0].set_yscale('log')
    axes[0].set_xticks(n)
    axes[0].set_xticklabels([str(k) for k in n])
    axes[0].set_xlabel('position iterations N (dt 4 ms)')
    axes[0].set_ylabel('probe-key contact stiffness F / penetration (N/m)')
    axes[0].set_title('a) contact stiffness: 50 g probe, 0.2 g key, F = 0.2 N', loc='left', color=TEXT)
    axes[0].legend(frameon=False, fontsize=8)
    axes[1].axhline(0, color=TEXT2, lw=.8)
    axes[1].text(64, .01, 'correct: 0 (0.2 N is below the 0.26 N preload)', ha='right', va='bottom', color=TEXT2, fontsize=8)
    axes[1].set_xscale('log')
    axes[1].set_xticks(n)
    axes[1].set_xticklabels([str(k) for k in n])
    for ax in axes:
        ax.minorticks_off()
    axes[1].set_xlabel('position iterations N (dt 4 ms)')
    axes[1].set_ylabel('key travel under the probe (mm; travel 0.725 mm)')
    axes[1].set_title('b) key travel under a force below its preload', loc='left', color=TEXT)
    axes[1].legend(frameon=False, fontsize=8)
    fig.suptitle('Isaac Sim 5.1 / omni.physx 107.3.26, physxScene:solveArticulationContactLast off vs on (1-DOF light-key repro)',
                 x=.01, ha='left', color=TEXT)
    fig.tight_layout()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.out, dpi=110)


if __name__ == '__main__':
    main()
