"""Final V2 fixed-density packing and automatic overlap-graph isolation."""
from collections import defaultdict
import copy
import json
from pathlib import Path

import numpy as np

from .geometry import overlap_pairs, raster


MAX_ISOLATION_ROUNDS = 8


def triangle_key(positions, source_uv):
    """Geometry/source-UV key retaining winding but ignoring corner rotation.

    No input ordinal, chart label, normal or rounding enters this key. Exact
    duplicate source triangles are intentionally indistinguishable; their
    mapped output is compared as a multiset rather than by input row number.
    """
    corners = tuple(tuple(map(float, np.r_[position, uv]))
                    for position, uv in zip(positions, source_uv))
    return min(corners[offset:]+corners[:offset] for offset in range(3))


def triangle_keys(data):
    """Return source-corner keys for a native triangle data bundle."""
    triangles = data['tri']
    positions = data['pos_mm'][data['lpv'][triangles]]
    return [triangle_key(p, u) for p, u in zip(positions, data['uv_src'][triangles])]


def canonical_triangle_order(data):
    keys = triangle_keys(data)
    return np.array(sorted(range(len(keys)), key=keys.__getitem__), dtype=int)


def canonical_corner_orders(data):
    """Return each triangle's source-key-minimal cyclic corner rotation."""
    result = []
    for triangle in data['tri']:
        corners = tuple(tuple(map(float, np.r_[data['pos_mm'][data['lpv'][li]],
                                              data['uv_src'][li]]))
                        for li in triangle)
        offset = min(range(3), key=lambda i: corners[i:]+corners[:i])
        result.append([(offset+i) % 3 for i in range(3)])
    return np.asarray(result, dtype=int)


def _loop_order(data, rows, uv):
    # UV_new breaks only ties between indistinguishable source corners. This
    # keeps SVD/means deterministic when an unwrap gives that corner multiple
    # chart locations; source geometry remains the primary ordering key.
    loops = set(map(int, data['tri'][rows].ravel()))
    return np.array(sorted(loops, key=lambda li: (
        tuple(map(float, np.r_[data['pos_mm'][data['lpv'][li]], data['uv_src'][li]])),
        tuple(map(float, uv[li])))), dtype=int)


def _chart_key(rows, keys):
    return tuple(sorted(keys[int(k)] for k in rows))


def _pack(data, metadata, settings):
    from scipy.ndimage import maximum_filter
    from scipy.signal import fftconvolve

    size = settings.get('image_size', 2048)
    padding = settings.get('padding_pixels', 16)
    uv, tri = data['uv_new'].copy(), data['tri']
    chart = data['chart']
    metadata = copy.deepcopy(metadata)
    keys = triangle_keys(data)
    corners = canonical_corner_orders(data)
    rows_by_chart = {item['id']: np.array(sorted(np.flatnonzero(chart == item['id']),
                                             key=keys.__getitem__), dtype=int)
                     for item in metadata['new_charts']}
    if metadata.get('target_mikk_sign', -1) < 0:
        for item in metadata['new_charts']:
            loops = _loop_order(data, rows_by_chart[item['id']], uv)
            uv[loops, 0] = 2*uv[loops, 0].mean()-uv[loops, 0]
    metadata['target_mikk_sign'] = 1
    blocked = np.zeros((size, size), bool)
    placements = []
    for item in sorted(metadata['new_charts'], key=lambda c: (
            -c['chart_uv_area_texels'], _chart_key(rows_by_chart[c['id']], keys))):
        ci = item['id']
        rows = rows_by_chart[ci]
        loops = _loop_order(data, rows, uv)
        points = uv[loops]*size
        local = points-points.min(0)
        source = data['uv_src'][loops]*size
        source_center, local_center = source.mean(0), local.mean(0)
        left, _, right = np.linalg.svd((local-local_center).T @ (source-source_center))
        rotation = left @ right
        if np.linalg.det(rotation) < 0:
            left[:, -1] *= -1
            rotation = left @ right
        angle = float(np.degrees(np.arctan2(rotation[0, 1], rotation[0, 0])))
        degrees = [angle, 0, 90, 180, 270]+[float(a) for a in range(15, 360, 15) if a % 90]
        found = None
        for degree in degrees:
            theta = np.radians(degree)
            matrix = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
            values = local @ matrix.T
            values = values-values.min(0)+padding+.5
            width, height = np.ceil(values.max(0)+padding+.5).astype(int).tolist()
            if width > size or height > size:
                continue
            lookup = {int(li): i for i, li in enumerate(loops)}
            ordered_triangles = [tri[row][corners[row]] for row in rows]
            uv_tri = np.array([[values[lookup[int(li)]] for li in t] for t in ordered_triangles])
            island = raster(uv_tri, (height, width))
            if not island.any():
                center = np.floor(values.mean(0)).astype(int)
                island[center[1], center[0]] = True
            padded = maximum_filter(island, size=padding*2+1, mode='constant')
            correlation = fftconvolve(blocked.astype(np.float32), padded[::-1, ::-1].astype(np.float32), mode='valid')
            indices = np.flatnonzero(correlation < .25)
            if len(indices):
                ys, xs = np.divmod(indices, correlation.shape[1])
                seed = source_center-values.mean(0)
                best = int(np.argmin((xs-seed[0])**2+(ys-seed[1])**2))
                found = int(xs[best]), int(ys[best]), values, width, height, padded, degree
                break
        if found is None:
            raise ValueError(f'No fixed-density placement for UV chart {ci}; density and padding were not reduced')
        x, y, values, width, height, padded, degree = found
        uv[loops] = (values+np.array([x, y]))/size
        blocked[y:y+height, x:x+width] |= padded
        placements.append({'chart': ci, 'x': x, 'y': y, 'width': width, 'height': height,
                           'rotation_degrees': degree})
    result = dict(data)
    result['uv_new'] = uv
    metadata['packing'] = {'placements': placements, 'density_scaling_during_packing': 1.0,
                           'material_scoped': True, 'padding_each_chart_pixels': padding}
    return result, metadata


def _isolate(data, metadata, pairs, settings):
    size = settings.get('image_size', 2048)
    uv = data['uv_new'].astype(np.float32).astype(float)
    triangles = data['tri']
    area = data['geometry_area_mm2']
    source_id = data['source_island']
    density = np.array([metadata['source_islands'][int(i)]['density_px_mm'] for i in source_id])
    weights = area*density**2
    keys = triangle_keys(data)
    corners = canonical_corner_orders(data)
    traversal = sorted(range(len(triangles)), key=keys.__getitem__)
    original_pairs = list(pairs)
    cover = []
    while pairs:
        degrees = defaultdict(int)
        for a, b in pairs:
            degrees[a] += 1
            degrees[b] += 1
        k = min(degrees, key=lambda k: (-degrees[k], weights[k], keys[k]))
        cover.append(k)
        pairs = [(a, b) for a, b in pairs if a != k and b != k]
    selected = set(cover)
    parent = np.arange(len(triangles))

    def root(k):
        while parent[k] != k:
            parent[k] = parent[parent[k]]
            k = parent[k]
        return int(k)

    edges = {}
    for k in traversal:
        t = triangles[k]
        if k in selected:
            continue
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = (int(data['chart'][k]), tuple(sorted(tuple(map(float, uv[t[j]])) for j in (a, b))))
            if key in edges:
                parent[root(k)] = root(edges[key])
            else:
                edges[key] = k
    groups = defaultdict(list)
    for k in traversal:
        groups[('isolated', k) if k in selected else ('remainder', root(k))].append(k)
    chart, charts = np.empty(len(triangles), int), []
    for ci, rows in enumerate(sorted(groups.values(), key=lambda rows: _chart_key(rows, keys))):
        rows = np.array(sorted(rows, key=keys.__getitem__), int)
        chart[rows] = ci
        loops = _loop_order(data, rows, uv)
        ordered_triangles = np.array([triangles[row][corners[row]] for row in rows])
        values = uv[ordered_triangles]
        uv_area = float((np.abs(np.cross(values[:, 1]-values[:, 0], values[:, 2]-values[:, 0]))/2).sum())*size**2
        desired, physical = float(weights[rows].sum()), float(area[rows].sum())
        uv[loops] = (uv[loops]-uv[loops].min(0))*np.sqrt(desired/uv_area)
        charts.append({'id': ci, 'source_island': int(source_id[rows[0]]),
                       'source_islands': np.unique(source_id[rows]).tolist(),
                       'density_px_mm': float(np.sqrt(desired/physical)), 'geometry_mm2': physical,
                       'chart_uv_area_texels': desired, 'triangles': len(rows), 'failed': None})
    result, meta = dict(data), copy.deepcopy(metadata)
    result['uv_new'], result['chart'] = uv, chart
    meta['new_charts'] = charts
    meta['overlap_isolation'] = {'positive_overlap_pairs_before': len(original_pairs),
                                 'isolated_triangles': cover, 'all_source_triangles_retained': True}
    return result, meta


def run_pack(work_dir, settings):
    """Pack and audit, allowing at most eight exact-graph isolation passes.

    Each pass re-evaluates the *stored float32* UVs. It never accepts a residual
    intersection because an earlier float64 or raster test looked clear.
    """
    output = Path(work_dir)
    maximum = settings.get('overlap_isolation_max_passes', MAX_ISOLATION_ROUNDS)
    if not isinstance(maximum, int) or not 1 <= maximum <= MAX_ISOLATION_ROUNDS:
        raise ValueError('overlap_isolation_max_passes must be an integer from 1 through 8')
    with np.load(output/'unpacked.npz') as archive:
        data = {key: archive[key].copy() for key in archive.files}
    metadata = json.loads((output/'layout.json').read_text())
    history = []
    for number in range(maximum+1):
        try:
            data, metadata = _pack(data, metadata, settings)
        except ValueError as error:
            diagnostic = {'phase': 'packing', 'isolation_pass': number,
                          'maximum_isolation_passes': maximum, 'history': history,
                          'error': str(error)}
            (output/'layout_failure.json').write_text(json.dumps(diagnostic, indent=2)+'\n')
            raise
        pairs = overlap_pairs(data['uv_new'], data['tri'], settings.get('image_size', 2048))
        history.append({'isolation_pass': number, 'chart_count': len(metadata['new_charts']),
                        'positive_area_overlap_pairs': len(pairs),
                        'overlap_examples': [list(pair) for pair in pairs[:8]]})
        if not pairs:
            break
        if number == maximum:
            diagnostic = {'phase': 'exact_overlap_isolation', 'isolation_pass': number,
                          'maximum_isolation_passes': maximum, 'history': history,
                          'error': f'{len(pairs)} positive-area intersections remain',
                          'remaining_pairs': [list(pair) for pair in pairs]}
            (output/'layout_failure.json').write_text(json.dumps(diagnostic, indent=2)+'\n')
            raise ValueError(f'UV chart isolation exhausted {maximum} passes with '
                             f'{len(pairs)} positive-area intersections; '
                             f'see {output / "layout_failure.json"}')
        data, metadata = _isolate(data, metadata, pairs, settings)
        history[-1]['isolated_triangles'] = metadata['overlap_isolation']['isolated_triangles']
    metadata['overlap_isolation_history'] = history
    metadata['overlap_isolation_max_passes'] = maximum
    metadata['isolation_passes_used'] = len(history)-1
    metadata['canonical_order'] = 'native physical positions and UV_src; winding-preserving cyclic corner keys'
    np.savez_compressed(output/'packed.npz', **data)
    (output/'layout.json').write_text(json.dumps(metadata, indent=2)+'\n')
    return metadata
