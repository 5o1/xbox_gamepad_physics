"""Before/after images for the Guide swept carve (diagnostic).

1. guide_section_before_after.png: section through the Guide T4 press line (closure_check sections.npz).
2. shell_overview_before_after.png: top-down first-hit height of the collision shell (shell + front plate)
   before and after, and the cells whose height changed.
Usage: python carve_images.py --before-sections A.npz --after-sections B.npz --before-meshbase DIR
       --after-meshbase DIR --out DIR [--grid 2.5e-4]
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np

S = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TEXT, TEXT2 = '#191919', '#666666'


def parse_obj(path):
    v, f = [], []
    for line in Path(path).read_text().splitlines():
        if line.startswith('v '):
            v.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('f '):
            f.append([int(t.split('/')[0]) - 1 for t in line.split()[1:4]])
    return np.asarray(v), np.asarray(f, np.uint64)


def section_panel(ax, z, title):
    travel = float(z['meta'][0])
    layers = [('visual_shell', 'sim_visual shell (render source)', '#bdbdbd', 4.0, '-'),
              ('shell_input', 'collision shell: input faces', S[0], 1.8, '-'),
              ('shell_front_plate_input', 'collision front plate: input faces', S[5], 1.8, '-'),
              ('shell_closure', 'P1e closure faces (shell)', S[1], 2.2, '-'),
              ('shell_front_plate_closure', 'P1e closure faces (front plate)', S[7], 2.2, '-'),
              ('shell_carve', 'swept-carve closure (shell)', S[6], 2.6, '-'),
              ('shell_front_plate_carve', 'swept-carve closure (front plate)', S[4], 2.6, '-'),
              ('guide_rest', 'Guide collision body, rest', S[2], 1.8, '-'),
              ('guide_full', 'Guide collision body, full travel', S[2], 1.2, '--')]
    for key, label, colour, width, style in layers:
        if key not in z.files or len(z[key]) == 0:
            continue
        ax.add_collection(LineCollection(z[key] * 1e3, colors=colour, linewidths=width, linestyles=style, label=label))
    ax.axhline(0, color=TEXT2, lw=.6, ls=':')
    ax.axhline(travel * 1e3, color=S[2], lw=.6, ls=':')
    ax.set_xlim(-8, 8)
    ax.set_ylim(3.0, -1.5)
    ax.set_xlabel('lateral position in the section plane (mm)')
    ax.set_ylabel('depth below the Guide cap top (mm)')
    ax.set_title(title, loc='left', color=TEXT, fontsize=9)
    ax.grid(True, color='#e6e6e6', lw=.6)


def height_map(mesh_dir, grid, bounds=None):
    import manifold3d
    shells = []
    for name in ('shell', 'shell_front_plate'):
        v, f = parse_obj(Path(mesh_dir) / 'meshes' / f'{name}.obj')
        shells.append(manifold3d.Manifold(manifold3d.Mesh64(vert_properties=v, tri_verts=f)))
    solid = shells[0] + shells[1]
    box = solid.bounding_box() if bounds is None else bounds
    xs = np.arange(box[0], box[3], grid)
    ys = np.arange(box[1], box[4], grid)
    top, bottom = box[5] + .01, box[2] - .01
    height = np.full((len(ys), len(xs)), np.nan)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            hits = solid.ray_cast((float(x), float(y), top), (float(x), float(y), bottom))
            if hits:
                height[j, i] = hits[0].position[2]
    return height, box, xs, ys


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--before-sections', type=Path, required=True)
    p.add_argument('--after-sections', type=Path, required=True)
    p.add_argument('--before-meshbase', type=Path, required=True)
    p.add_argument('--after-meshbase', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--grid', type=float, default=2.5e-4)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(1, 2, figsize=(15, 5.6), sharey=True)
    section_panel(axes[0], np.load(a.before_sections), f'before: collision_meshbase {a.before_meshbase.name}')
    section_panel(axes[1], np.load(a.after_sections), f'after: collision_meshbase {a.after_meshbase.name} (Guide swept carve)')
    handles, labels = [], []
    for ax in axes:
        for h, l in zip(*ax.get_legend_handles_labels()):
            if l not in labels:
                handles.append(h); labels.append(l)
    fig.legend(handles, labels, loc='lower center', ncol=5, frameon=False, fontsize=8)
    fig.suptitle('Guide: section through the frozen T4 press line, before and after the swept carve', x=.01, ha='left', color=TEXT)
    fig.tight_layout(rect=(0, .1, 1, 1))
    fig.savefig(a.out / 'guide_section_before_after.png', dpi=115)
    plt.close(fig)
    before, box, xs, ys = height_map(a.before_meshbase, a.grid)
    after, _, _, _ = height_map(a.after_meshbase, a.grid, bounds=box)
    diff = np.abs(np.nan_to_num(after, nan=-1) - np.nan_to_num(before, nan=-1)) > 1e-6
    np.savez_compressed(a.out / 'height_maps.npz', before=before, after=after, xs=xs, ys=ys)
    fig, axes = plt.subplots(1, 3, figsize=(17, 5.2))
    extent = [xs[0]*1e3, xs[-1]*1e3, ys[0]*1e3, ys[-1]*1e3]
    for ax, data, title in ((axes[0], before, 'before'), (axes[1], after, 'after')):
        im = ax.imshow(data * 1e3, origin='lower', extent=extent, cmap='Greys_r')
        ax.set_title(f'{title}: first-hit height of the collision shell from above (mm)', loc='left', fontsize=9)
        ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)')
        fig.colorbar(im, ax=ax, fraction=.04)
    axes[2].imshow(np.where(diff, 1.0, np.nan), origin='lower', extent=extent, cmap='autumn', vmin=0, vmax=1)
    axes[2].imshow(after * 1e3, origin='lower', extent=extent, cmap='Greys_r', alpha=.35)
    axes[2].set_title(f'cells whose height changed (> 1 um): {int(diff.sum())} of {int(np.isfinite(after).sum())}', loc='left', fontsize=9)
    axes[2].set_xlabel('x (mm)')
    fig.suptitle(f'Collision shell overview (shell + front plate, top view, {a.grid*1e3:g} mm grid)', x=.01, ha='left', color=TEXT)
    fig.tight_layout()
    fig.savefig(a.out / 'shell_overview_before_after.png', dpi=105)
    plt.close(fig)
    changed = np.argwhere(diff)
    if len(changed):
        print('changed cells x range mm', xs[changed[:, 1]].min()*1e3, xs[changed[:, 1]].max()*1e3,
              'y range mm', ys[changed[:, 0]].min()*1e3, ys[changed[:, 0]].max()*1e3, 'count', len(changed))


if __name__ == '__main__':
    main()
