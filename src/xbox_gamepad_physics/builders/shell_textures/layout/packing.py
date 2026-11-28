"""Final V2 fixed-density packing and automatic overlap-graph isolation."""
from collections import defaultdict
import copy
import json
from pathlib import Path

import numpy as np

from .geometry import overlap_pairs, raster


def _pack(data, metadata, settings):
    from scipy.ndimage import maximum_filter
    from scipy.signal import fftconvolve

    size = settings.get('image_size', 2048)
    padding = settings.get('padding_pixels', 16)
    uv, tri = data['uv_new'].copy(), data['tri']
    chart = data['chart']
    metadata = copy.deepcopy(metadata)
    if metadata.get('target_mikk_sign', -1) < 0:
        for item in metadata['new_charts']:
            loops = np.unique(tri[chart == item['id']])
            uv[loops, 0] = 2*uv[loops, 0].mean()-uv[loops, 0]
    metadata['target_mikk_sign'] = 1
    blocked = np.zeros((size, size), bool)
    placements = []
    for item in sorted(metadata['new_charts'], key=lambda c: c['chart_uv_area_texels'], reverse=True):
        ci = item['id']
        rows = np.flatnonzero(chart == ci)
        loops = np.unique(tri[rows])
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
            uv_tri = np.array([[values[lookup[int(li)]] for li in t] for t in tri[rows]])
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
    original_pairs = list(pairs)
    cover = []
    while pairs:
        degrees = defaultdict(int)
        for a, b in pairs:
            degrees[a] += 1
            degrees[b] += 1
        k = max(degrees, key=lambda k: (degrees[k], -weights[k], -k))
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
    for k, t in enumerate(triangles):
        if k in selected:
            continue
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = (int(data['chart'][k]), tuple(sorted(tuple(map(float, uv[t[j]])) for j in (a, b))))
            if key in edges:
                parent[root(k)] = root(edges[key])
            else:
                edges[key] = k
    groups = defaultdict(list)
    for k in range(len(triangles)):
        groups[('isolated', k) if k in selected else ('remainder', root(k))].append(k)
    chart, charts = np.empty(len(triangles), int), []
    for ci, rows in enumerate(groups.values()):
        rows = np.array(rows, int)
        chart[rows] = ci
        loops = np.unique(triangles[rows])
        values = uv[triangles[rows]]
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
    """Pack all charts, isolate the measured overlap graph, and repack once."""
    output = Path(work_dir)
    with np.load(output/'unpacked.npz') as archive:
        data = {key: archive[key].copy() for key in archive.files}
    metadata = json.loads((output/'layout.json').read_text())
    data, metadata = _pack(data, metadata, settings)
    pairs = overlap_pairs(data['uv_new'], data['tri'], settings.get('image_size', 2048))
    if pairs:
        data, metadata = _isolate(data, metadata, pairs, settings)
        data, metadata = _pack(data, metadata, settings)
    residual = overlap_pairs(data['uv_new'], data['tri'], settings.get('image_size', 2048))
    if residual:
        raise ValueError(f'UV chart isolation leaves {len(residual)} positive-area intersections')
    np.savez_compressed(output/'packed.npz', **data)
    (output/'layout.json').write_text(json.dumps(metadata, indent=2)+'\n')
    return metadata
