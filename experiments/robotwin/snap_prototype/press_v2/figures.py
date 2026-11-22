"""Q2: four orthographic matplotlib review figures over the PhysX readbacks."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
from matplotlib.colors import Normalize, to_rgba
from matplotlib.cm import ScalarMappable
from matplotlib.lines import Line2D
from .geometry import LEGAL, HOUSINGS, fk, transform, unit, urdf

COLORS = dict(thumb='#c05a12', index='#007b9e', middle='#7c4aad')
HOUSING = '#e6b82e'
CMAP = plt.get_cmap('coolwarm')
NORM = Normalize(0, 180)


def basis(camera, up):
    camera = unit(camera)
    up = unit(np.asarray(up)-(np.asarray(up)@camera)*camera)
    return np.vstack([unit(np.cross(up, camera)), up, camera])


def project(v, B):
    return np.asarray(v) @ B.T * 1000


def inside(p, tri, tol=1e-11):
    e0, e1, u = tri[1]-tri[0], tri[2]-tri[0], p-tri[0]
    g00, g01, g11 = e0@e0, e0@e1, e1@e1
    det = g00*g11-g01*g01
    b = ((u@e0)*g11-(u@e1)*g01)/det
    c = ((u@e1)*g00-(u@e0)*g01)/det
    return b>=-tol and c>=-tol and b+c<=1+tol


def sphere_triangle_arcs(tri, equation, center, radius):
    """Intersect a Qhull facet plane and sphere; clip to its Qhull simplex.

    Only the surviving circular arcs are tessellated for display (<= 2 degrees).
    The plane and normal are Qhull equations, never raw read-back triangles.
    """
    normal, offset = equation[:3], equation[3]
    height = center@normal+offset
    if abs(height)>=radius:
        return []
    cc = center-height*normal
    rr = np.sqrt(radius*radius-height*height)
    u = unit(tri[1]-tri[0])
    w = np.cross(normal, u)
    cuts = [0., 2*np.pi]
    for i in range(3):
        p, e = tri[i]-cc, tri[(i+1)%3]-tri[i]
        A, B, C = e@e, 2*(p@e), p@p-rr*rr
        disc = B*B-4*A*C
        if disc<0:
            continue
        for f in ((-B-np.sqrt(disc))/(2*A), (-B+np.sqrt(disc))/(2*A)):
            if 0<=f<=1:
                d = p+f*e
                cuts.append(float(np.arctan2(d@w, d@u)%(2*np.pi)))
    cuts = sorted(set(cuts))
    arcs = []
    for low, high in zip(cuts[:-1], cuts[1:]):
        mid = (low+high)/2
        if inside(cc+rr*(np.cos(mid)*u+np.sin(mid)*w), tri):
            angles = np.linspace(low, high, max(3, int(np.ceil((high-low)/np.deg2rad(2)))+1))
            arcs.append(cc+rr*(np.cos(angles)[:, None]*u+np.sin(angles)[:, None]*w))
    return arcs


def panel(ax, title, xlabel='horizontal (mm)', ylabel='longitudinal (mm)'):
    ax.set_title(title, fontsize=12, weight='bold', pad=10)
    ax.set_aspect('equal', adjustable='box')
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)
    ax.tick_params(labelsize=8)
    ax.grid(alpha=.13, zorder=-10)
    for spine in ax.spines.values():
        spine.set_color('#b8bec4')


def fit(ax, points, pad=.12):
    allp = np.concatenate(points)
    lo, hi = allp[:, :2].min(0), allp[:, :2].max(0)
    margin = max(hi-lo)*pad
    ax.set_xlim(lo[0]-margin, hi[0]+margin)
    ax.set_ylim(lo[1]-margin, hi[1]+margin)


def draw_hand(ax, data, poses, finger=None, camera=(1, 0, 0), labels=True, all_legal=False):
    B = basis(camera, [0, 0, 1])
    polygons, face_colors, depths, bounds = [], [], [], []
    active = sum(LEGAL.values(), []) if all_legal else LEGAL[finger]
    for name, T in poses.items():
        key = name+'__shape0'
        vv = transform(data[key+'__link_vertices'], T)
        pp = project(vv, B)
        bounds.append(pp)
        tris = pp[data[name+'__qhull_simplices']]
        owner = next((f for f in LEGAL if name in LEGAL[f]), None)
        color = COLORS[owner] if name in active else '#d5d8dc'
        alpha = 1. if name in active else .28
        if name in HOUSINGS and (finger=='thumb' or all_legal):
            color, alpha = HOUSING, 1.
        normals = data[name+'__qhull_equations'][:, :3] @ T[:3, :3].T
        shade = .75+.25*np.maximum(normals@unit(camera), 0)
        rgb = np.array(to_rgba(color))
        rgba = np.tile(rgb, (len(tris), 1))
        rgba[:, :3] *= shade[:, None]
        rgba[:, 3] = alpha
        polygons.extend(tris[:, :, :2])
        face_colors.extend(rgba)
        depths.extend(tris[:, :, 2].mean(1))
    order = np.argsort(depths)
    ax.add_collection(PolyCollection(np.asarray(polygons)[order], facecolors=np.asarray(face_colors)[order],
        edgecolors=(.15, .18, .2, .09), linewidths=.22))
    fit(ax, bounds)
    if labels:
        selected = list(active)+([h for h in HOUSINGS] if finger=='thumb' or all_legal else [])
        label_data = []
        for name in selected:
            key = name+'__shape0'
            pp = project(transform(data[key+'__link_vertices'].mean(0), poses[name]), B)
            label_data.append((pp, name))
        label_data.sort(key=lambda pair: pair[0][1])
        # Two label columns keep the thumb and long-finger labels separate.
        for side in (-1, 1):
            subset = [(p, n) for p, n in label_data if (-1 if n.startswith('thumb') else 1)==side]
            y0, y1 = ax.get_ylim()
            x0, x1 = ax.get_xlim()
            if not subset:
                continue
            ytargets = np.linspace(y0+.15*(y1-y0), y1-.08*(y1-y0), len(subset))
            for (point, name), yy in zip(subset, ytargets):
                short = name.replace(finger+'_', '') if finger else name
                if 'base' in name:
                    short = name.replace('thumb_metacarpals_', 'CMC ')
                ax.annotate(short, point[:2], xytext=(x0 if side<0 else x1, yy),
                    ha='left' if side<0 else 'right', va='center', fontsize=7.5,
                    bbox=dict(facecolor='white', alpha=.83, edgecolor='none', pad=1.2),
                    arrowprops=dict(arrowstyle='-', color='#39434a', lw=.6), zorder=20)
    return B


def closeup(ax, data, item, name, view, draw_contours=True):
    v = data[name+'__shape0__link_vertices']
    faces = data[name+'__qhull_simplices']
    camera = np.array(item['n']) if view=='palmar' else -np.array(item['a'])
    B = basis(camera, item['l'])
    pp = project(v, B)
    tris = pp[faces]
    order = np.argsort(tris[:, :, 2].mean(1))
    colors = CMAP(NORM(data[name+'__phi_deg']))
    ax.add_collection(PolyCollection(tris[order, :, :2], facecolors=colors[order],
        edgecolors=(.2, .2, .2, .24), linewidths=.4))
    fit(ax, [pp], .3)
    arc_counts = {}
    metrics = dict(max_sphere_radius_residual_m=0., max_facet_equation_residual_m=0.,
                   max_all_halfspace_residual_m=0., surface_sample_count=0)
    if draw_contours:
        equations = data[name+'__qhull_equations']
        normals = equations[:, :3]
        visible = normals@unit(camera)>1e-9
        for radius, color, style in [(3, '#111111', '-'), (6, '#111111', '--'), (9, '#111111', ':')]:
            segments = []
            for tri, equation, show in zip(v[faces], equations, visible):
                if show:
                    for arc in sphere_triangle_arcs(tri, equation, np.array(item['c_pad_m']), radius/1000):
                        segments.append(project(arc, B)[:, :2])
                        metrics['surface_sample_count'] += len(arc)
                        metrics['max_sphere_radius_residual_m'] = max(metrics['max_sphere_radius_residual_m'],
                            float(np.max(np.abs(np.linalg.norm(arc-item['c_pad_m'], axis=1)-radius/1000))))
                        metrics['max_facet_equation_residual_m'] = max(metrics['max_facet_equation_residual_m'],
                            float(np.max(np.abs(arc@equation[:3]+equation[3]))))
                        metrics['max_all_halfspace_residual_m'] = max(metrics['max_all_halfspace_residual_m'],
                            float(np.max(arc@equations[:, :3].T+equations[:, 3])))
            ax.add_collection(LineCollection(segments, colors=color, linewidths=1.4, linestyles=style))
            arc_counts[str(radius)] = len(segments)
    marker_styles = [('o_m', 'o', '#111111', 'o', (7, -13)),
                     ('t_m', '^', '#111111', 't', (5, 6)),
                     ('m_m', 's', '#101010', 'm = t/2', (-54, 2)),
                     ('c_pad_m', '*', '#06a33b', 'c_pad', (8, -12))]
    for field, marker, color, label, offset in marker_styles:
        point = project(item[field], B)
        ax.scatter(*point[:2], marker=marker, s=90 if marker=='*' else 36,
            c=color, edgecolors='white', linewidths=.65, zorder=20)
        ax.annotate(label, point[:2], xytext=offset, textcoords='offset points', fontsize=10,
            weight='bold', color=color, zorder=25,
            bbox=dict(facecolor='white', alpha=.8, edgecolor='none', pad=1))
    origin = np.array(item['o_m'])
    for field, color in [('a', '#be2027'), ('l', '#1161ab'), ('n', '#059447')]:
        start = project(origin, B)[:2]
        end = project(origin+.007*np.array(item[field]), B)[:2]
        if np.linalg.norm(end-start)<.01:
            # Dot = toward viewer, cross = away from viewer.
            toward = np.dot(item[field], camera)>0
            ax.text(.035, .96, ('⊙ ' if toward else '⊗ ')+field+' (out of plane)',
                    transform=ax.transAxes, va='top', fontsize=10, color=color,
                    weight='bold', zorder=30,
                    bbox=dict(facecolor='white', alpha=.85, edgecolor='none', pad=1))
        else:
            ax.annotate('', end, start, arrowprops=dict(arrowstyle='-|>', lw=2, color=color), zorder=30)
            ax.text(*(end+np.array([.7, .7])), field, color=color, weight='bold', fontsize=11, zorder=30)
    # The specified construction segment and ray remain visible in both views.
    q = project(np.array([item['o_m'], item['t_m']]), B)
    ax.plot(q[:, 0], q[:, 1], '-', color='#222222', alpha=.65, lw=.8, zorder=12)
    q = project(np.array([item['m_m'], item['c_pad_m']]), B)
    ax.plot(q[:, 0], q[:, 1], '-.', color='#0b6230', lw=1.3, zorder=12)
    panel(ax, name+'\n'+('view along −n (palmar)' if view=='palmar' else 'view along +a (side)'),
          'projected coordinate (mm)', 'along l (mm)')
    return dict(arc_counts=arc_counts, **metrics)


def other_link(ax, data, item, name):
    B = basis(-np.array(item['a']) if name not in HOUSINGS and not name.endswith('_metacarpals')
              else np.cross(item['l'], item['n']), item['l'])
    v = data[name+'__shape0__link_vertices']
    faces = data[name+'__qhull_simplices']
    pp = project(v, B)
    tris = pp[faces]
    order = np.argsort(tris[:, :, 2].mean(1))
    ax.add_collection(PolyCollection(tris[order, :, :2],
        facecolors=CMAP(NORM(data[name+'__phi_deg']))[order],
        edgecolors=(.2, .2, .2, .22), linewidths=.35))
    fit(ax, [pp], .3)
    center = v.mean(0)
    start, end = project(np.array([center, center+.009*np.array(item['n'])]), B)[:, :2]
    ax.annotate('', end, start, arrowprops=dict(arrowstyle='-|>', lw=1.8, color='#059447'))
    ax.text(*(end+np.array([.7, 0])), 'n', color='#059447', fontsize=10, weight='bold')
    panel(ax, name, 'mm', 'mm')
    ax.title.set_fontsize(10)


def photo(fig, spec, path):
    ax = fig.add_axes(spec)
    ax.imshow(plt.imread(path), interpolation='antialiased')
    ax.axis('off')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--g20', type=Path, required=True)
    p.add_argument('--photo', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    out = args.output
    data = np.load(out/'hulls_and_definitions.npz')
    summary = json.loads((out/'hulls_and_definitions.json').read_text())
    defs = summary['definitions']
    _, joints = urdf(args.g20/'linkerhand_g20_left.urdf')
    poses = fk(joints)
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'savefig.facecolor': 'white'})
    contours = {}
    for finger in LEGAL:
        fig = plt.figure(figsize=(20, 25))
        photo(fig, [.04, .74, .92, .22], args.photo)
        ax = fig.add_axes([.055, .46, .27, .25])
        draw_hand(ax, data, poses, finger, camera=(1, 0, 0))
        panel(ax, finger+' legal links • q = 0\npalmar view (+X camera)', 'base Y (mm)', 'base Z (mm)')
        ax = fig.add_axes([.37, .46, .27, .25])
        draw_hand(ax, data, poses, finger, camera=(0, -1, 0))
        panel(ax, 'Whole hand • q = 0\nside view (−Y camera)', 'base X (mm)', 'base Z (mm)')
        ax = fig.add_axes([.685, .46, .27, .25])
        draw_hand(ax, data, fk(joints, summary['half_postures'][finger]), finger, camera=(0, -1, 0))
        panel(ax, finger+' • half upper flexion\nside view • mimic applied', 'base X (mm)', 'base Z (mm)')
        distal = finger+'_distal'
        for idx, view in enumerate(('palmar', 'side')):
            ax = fig.add_axes([.06+idx*.44, .225, .37, .18])
            contours[finger+'_'+view] = closeup(ax, data, defs[distal], distal, view)
        names = LEGAL[finger][:-1]+(HOUSINGS if finger=='thumb' else [])
        for i, name in enumerate(names):
            width = .86/len(names)
            other_link(fig.add_axes([.055+i*width, .065, width-.04, .115]), data, defs[name], name)
        cbar = fig.colorbar(ScalarMappable(norm=NORM, cmap=CMAP),
                            cax=fig.add_axes([.92, .07, .014, .33]))
        cbar.set_label('φ: outward face normal vs. n (deg)\n0 palmar · 90 side · 180 dorsal', fontsize=11)
        cbar.set_ticks([0, 30, 60, 90, 120, 150, 180])
        handles = [Line2D([], [], color=COLORS[finger], lw=7, label=finger+' proposed legal links'),
            Line2D([], [], color='#c5c8cc', lw=7, label='other links: light gray / translucent context'),
            Line2D([], [], color='black', ls='-', label='d_pad = 3 mm'),
            Line2D([], [], color='black', ls='--', label='d_pad = 6 mm'),
            Line2D([], [], color='black', ls=':', label='d_pad = 9 mm')]
        if finger=='thumb':
            handles.insert(1, Line2D([], [], color=HOUSING, lw=7, label='thumb CMC housing: owner to confirm'))
        fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .005), ncol=3, fontsize=10,
                   title='Qhull collision surface • q = 0 close-ups • arrows 7 mm (distal), 9 mm (strip) • no dynamics',
                   title_fontsize=11)
        fig.suptitle('V2 PRE-REGISTRATION — '+finger.upper()+'\nWhole-link legality and collision-defined pad proximity — owner review pending',
                     fontsize=18, weight='bold')
        fig.savefig(out/(finger+'_definitions.png'), dpi=180)
        plt.close(fig)
        print('saved', finger, contours[finger+'_palmar'], contours[finger+'_side'], flush=True)
    fig = plt.figure(figsize=(20, 18))
    photo(fig, [.04, .64, .92, .31], args.photo)
    for i, camera in enumerate(((1, 0, 0), (0, -1, 0))):
        ax = fig.add_axes([.065+i*.47, .15, .405, .45])
        draw_hand(ax, data, poses, camera=camera, all_legal=True)
        panel(ax, 'All proposed legal parts • q = 0\n'+('palmar view' if i==0 else 'side view'),
              'base Y (mm)' if i==0 else 'base X (mm)', 'base Z (mm)')
    handles = [Line2D([], [], color=COLORS[f], lw=8, label=f+': '+str(len(LEGAL[f]))+' proposed legal links') for f in LEGAL]
    handles += [Line2D([], [], color=HOUSING, lw=8, label='thumb CMC housing: owner to confirm'),
                Line2D([], [], color='#c5c8cc', lw=8, label='excluded: all ring/pinky links and hand_base_link')]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .005), ncol=3, fontsize=11,
               title='Qhull of PhysX read-back vertices • whole links include knuckles • gray context translucent • no dynamics', title_fontsize=12)
    fig.suptitle('V2 PRE-REGISTRATION — WHOLE-HAND OVERVIEW\nOwner confirmation pending for legal links and CMC housings', fontsize=18, weight='bold')
    fig.text(.5, .082, 'Excluded links: hand_base_link; ring_metacarpals, ring_proximal, ring_middle, ring_distal;\n'
             'pinky_metacarpals, pinky_proximal, pinky_middle, pinky_distal', ha='center', fontsize=10)
    fig.savefig(out/'whole_hand_overview.png', dpi=180)
    plt.close(fig)
    receipt = dict(time_utc=datetime.now(timezone.utc).isoformat(), affinity=sorted(os.sched_getaffinity(0)),
        nice=os.getpriority(os.PRIO_PROCESS, 0), loadavg=os.getloadavg(), CUDA_VISIBLE_DEVICES=os.environ.get('CUDA_VISIBLE_DEVICES'),
        matplotlib=matplotlib.__version__, backend=matplotlib.get_backend(),
        environment=summary['surfaces']['environment'], surface='Qhull simplices and equations; V2pre-1',
        photo_sha256=hashlib.sha256(args.photo.read_bytes()).hexdigest(),
        figures={f: hashlib.sha256((out/f).read_bytes()).hexdigest() for f in
            ['thumb_definitions.png', 'index_definitions.png', 'middle_definitions.png', 'whole_hand_overview.png']},
        visible_circle_arc_counts=contours, display_circle_tessellation_max_deg=2,
        photo_processing='Original complete raster passed to imshow; only whole-image display scaling')
    (out/'figures_receipt.json').write_text(json.dumps(receipt, indent=2)+'\n')
    print('saved overview; matplotlib', matplotlib.__version__, flush=True)


if __name__ == '__main__':
    main()
