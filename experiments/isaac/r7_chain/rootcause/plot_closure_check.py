"""Two figures for the Guide closure verification (closure_check.json, sections.npz).

Usage: python plot_closure_check.py --data DIR --out DIR
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np

S = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'axes.edgecolor': TEXT2, 'axes.labelcolor': TEXT, 'xtick.color': TEXT2, 'ytick.color': TEXT2,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': .6, 'font.size': 9,
                     'axes.spines.top': False, 'axes.spines.right': False})


def section(data, out):
    z = np.load(data / 'sections.npz')
    travel, margin = z['meta']
    fig, ax = plt.subplots(figsize=(11, 5.6))
    layers = [('visual_shell', 'sim_visual shell (source)', '#bdbdbd', 4.0, '-'),
              ('coacd_shell', 'CoACD shell hulls', S[6], 1.0, ':'),
              ('shell_input', 'meshbase shell: input faces', S[0], 1.8, '-'),
              ('shell_front_plate_input', 'meshbase front plate: input faces', S[5], 1.8, '-'),
              ('shell_closure', 'meshbase shell: P1e closure faces', S[1], 2.4, '-'),
              ('shell_front_plate_closure', 'meshbase front plate: P1e closure faces', S[7], 2.4, '-'),
              ('guide_rest', 'Guide collision body, rest', S[2], 1.8, '-'),
              ('guide_full', 'Guide collision body, full travel', S[2], 1.2, '--')]
    for key, label, colour, width, style in layers:
        seg = z[key] * 1e3
        if len(seg) == 0:
            continue
        ax.add_collection(LineCollection(seg, colors=colour, linewidths=width, linestyles=style, label=label))
    ax.axhline(0, color=TEXT2, lw=.6, ls=':')
    ax.axhline(travel * 1e3, color=S[2], lw=.6, ls=':')
    ax.text(7.8, -.05, 'cap top (press point)', ha='right', va='bottom', color=TEXT2, fontsize=8)
    ax.text(7.8, travel*1e3 - .05, 'cap top at full travel', ha='right', va='bottom', color=S[2], fontsize=8)
    ax.axvline(0, color=TEXT2, lw=.6, ls=':')
    ax.set_xlim(-8, 8)
    ax.set_ylim(3.0, -1.5)
    ax.set_xlabel('lateral position in the section plane (mm)')
    ax.set_ylabel('depth below the Guide cap top along the T4 press direction (mm)')
    ax.set_title('Guide: section through the frozen T4 press line (collision_meshbase 2026-11-29-75f96604, R7 chain)',
                 loc='left', color=TEXT)
    ax.legend(frameon=False, fontsize=8, loc='lower left', ncol=2)
    fig.tight_layout()
    fig.savefig(out / 'guide_section.png', dpi=120)
    plt.close(fig)


def overview(data, out):
    d = json.loads((data / 'closure_check.json').read_text())['cases']
    order = ['A', 'B', 'X', 'Y', 'Guide', 'View', 'Menu', 'Pair', 'Dpad_up', 'L3', 'R3', 'LB', 'RB', 'LT', 'RT']
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), sharey=True)
    y = np.arange(len(order))
    for ax, (title, getter) in zip(axes, (
            ('a) shell faces within travel + 2 mm below the cap top (probe reach)',
             lambda c: {src: c['shell_faces_by_band']['window_travel_plus_margin_below_cap'].get(src, {'rays': 0})['rays'] for src in ('input', 'closure')}),
            ('b) shell faces in the button\'s own swept range (bottom, rest to full travel)',
             lambda c: {src: c['shell_faces_by_band']['swept_by_bottom_rest_to_full'].get(src, {'rays': 0})['rays'] for src in ('input', 'closure')}))):
        inp = np.array([100 * getter(d[k])['input'] / d[k]['footprint_rays'] for k in order])
        clo = np.array([100 * getter(d[k])['closure'] / d[k]['footprint_rays'] for k in order])
        ax.barh(y - .2, inp, height=.38, color=S[0], label='input shell faces (present before closure)')
        ax.barh(y + .2, clo, height=.38, color=S[1], label='P1e closure faces')
        for yy, v in zip(y - .2, inp):
            if v > 0:
                ax.text(v + 1, yy, '%.0f%%' % v if v >= 1 else '<1%', va='center', fontsize=7, color=TEXT)
        for yy, v in zip(y + .2, clo):
            if v > 0:
                ax.text(v + 1, yy, '%.0f%%' % v if v >= 1 else '<1%', va='center', fontsize=7, color=TEXT)
        ax.set_xlim(0, 115)
        ax.set_xlabel('share of the footprint rays that hit such faces (%)')
        ax.set_title(title, loc='left', color=TEXT, fontsize=9)
    axes[0].set_yticks(y)
    axes[0].set_yticklabels([f"{k} ({d[k]['component']})" for k in order], fontsize=8)
    axes[0].invert_yaxis()
    axes[0].legend(frameon=False, fontsize=8, loc='lower right')
    fig.suptitle('Shell collision faces inside button footprints (meshbase SDF source; footprint = button projection along the T4 press direction)',
                 x=.01, ha='left', color=TEXT)
    fig.tight_layout()
    fig.savefig(out / 'footprint_overview.png', dpi=110)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    section(a.data, a.out)
    overview(a.data, a.out)


if __name__ == '__main__':
    main()
