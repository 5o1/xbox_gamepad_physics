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


class ResidualPlacementError(ValueError):
    """A bounded placement failure with source chart/triangle handles."""

    def __init__(self, message, diagnostic):
        super().__init__(message)
        self.diagnostic = diagnostic


def _gltf_uv(uv):
    """The actual float32 texcoord conversion used by the GLB transplant."""
    result = np.asarray(uv, np.float32).copy()
    result[:, 1] = 1-result[:, 1]
    return result


def _signed_uv_area(uv, triangles):
    points = np.asarray(uv, float)[triangles]
    return np.cross(points[:, 1]-points[:, 0], points[:, 2]-points[:, 0])


def _closed_xy(uv, triangles, resolution, footprint):
    points = [footprint(np.asarray(uv[triangle], float), resolution, resolution)
              for triangle in triangles]
    if not points:
        return np.empty((0, 2), int)
    xy = np.concatenate([np.column_stack((x, y)) for x, y in points])
    return np.unique(xy, axis=0)


def _place_residual_charts(data, metadata, pairs, settings):
    """Reinsert every chart incident to an exact cross-chart intersection.

    Fixed charts are unchanged. Moving charts retain scale/orientation and use
    only integer bake-pixel translations. The first valid free padded bounding
    box is scanned in y-then-x order; it may equal that chart's old placement.
    """
    if not pairs:
        return data, metadata
    from scipy.ndimage import maximum_filter
    from ..coverage import chain_footprint

    chart = data['chart']
    if any(chart[a] == chart[b] for a, b in pairs):
        raise ValueError('Residual chart placement requires cross-chart overlaps only')
    output_size = settings.get('image_size', 2048)
    resolution = settings.get('residual_placement_resolution', 2*output_size)
    numerator = settings.get('padding_pixels', 16)*resolution
    if not isinstance(resolution, int) or resolution <= 0 or numerator % output_size:
        raise ValueError('Residual placement requires an integral bake-pixel gutter')
    gutter = numerator//output_size
    footprint = chain_footprint()
    original = data['uv_new']
    uv = original.copy()
    triangles = data['tri']
    involved = {int(chart[k]) for pair in pairs for k in pair}
    keys = triangle_keys(data)
    moving_rows = {ci: np.array(sorted(np.flatnonzero(chart == ci), key=keys.__getitem__), int)
                   for ci in involved}
    order = sorted(involved, key=lambda ci: _chart_key(moving_rows[ci], keys))
    fixed_rows = np.array(sorted(np.flatnonzero(~np.isin(chart, list(involved))),
                                 key=keys.__getitem__), int)
    blocked = np.zeros((resolution, resolution), bool)
    for row in fixed_rows:
        x, y = footprint(np.asarray(uv[triangles[row]], np.float32).astype(float),
                         resolution, resolution)
        inside = (x >= 0) & (x < resolution) & (y >= 0) & (y < resolution)
        blocked[y[inside], x[inside]] = True
    blocked = maximum_filter(blocked, size=2*gutter+1, mode='constant')
    placements = []
    corners = canonical_corner_orders(data)
    for ci in order:
        rows = moving_rows[ci]
        loops = _loop_order(data, rows, uv)
        source = np.asarray(original[loops], np.float32).astype(float)
        source_uv = np.asarray(original, np.float32).astype(float)
        xy = _closed_xy(source_uv, triangles[rows], resolution, footprint)
        if not len(xy):
            raise ResidualPlacementError('Residual chart has no closed footprint',
                                         {'chart': ci, 'triangles': rows.tolist()})
        low, high = xy.min(0), xy.max(0)
        width, height = (high-low+1+2*gutter).tolist()
        ordered_triangles = np.array([triangles[row][corners[row]] for row in rows])
        before_points = source_uv[ordered_triangles]
        before_area = np.cross(before_points[:, 1]-before_points[:, 0],
                               before_points[:, 2]-before_points[:, 0])
        before_gltf_area = _signed_uv_area(_gltf_uv(source_uv), ordered_triangles)
        diagnostic = {'chart': ci, 'triangles': rows.tolist(),
                      'bounding_box_bake_pixels': [width, height],
                      'resolution': resolution, 'gutter_bake_pixels': gutter,
                      'involved_charts': order, 'placements_completed': placements}
        if width > resolution or height > resolution:
            raise ResidualPlacementError(f'No space for residual UV chart {ci}: padded box exceeds atlas',
                                         diagnostic)
        # Integral counts permit an exact row-major rectangle scan without FFT
        # thresholds or a list of millions of candidate placements.
        integral = np.pad(blocked.astype(np.int32), ((1, 0), (1, 0)))
        integral = integral.cumsum(0, dtype=np.int32).cumsum(1, dtype=np.int32)
        found = None
        for y in range(resolution-height+1):
            counts = (integral[y+height, width:]-integral[y, width:]
                      -integral[y+height, :-width]+integral[y, :-width])
            for x in np.flatnonzero(counts == 0):
                x = int(x)
                delta_pixels = np.array([x+gutter, y+gutter])-low
                candidate = (source+delta_pixels/resolution).astype(np.float32).astype(float)
                proposed = uv.copy()
                proposed[loops] = candidate
                values = proposed[ordered_triangles]
                after_area = np.cross(values[:, 1]-values[:, 0], values[:, 2]-values[:, 0])
                if np.any(np.sign(after_area) != np.sign(before_area)):
                    continue
                after_gltf_area = _signed_uv_area(_gltf_uv(proposed), ordered_triangles)
                if (np.any(after_gltf_area == 0)
                        or np.any(np.sign(after_gltf_area) != np.sign(before_gltf_area))):
                    continue
                actual_xy = _closed_xy(proposed, triangles[rows], resolution, footprint)
                actual_low, actual_high = actual_xy.min(0), actual_xy.max(0)
                if (np.any(actual_low < [x+gutter, y+gutter])
                        or np.any(actual_high >= [x+width-gutter, y+height-gutter])):
                    continue
                if overlap_pairs(proposed, triangles[rows], output_size):
                    continue
                if overlap_pairs(_gltf_uv(proposed), triangles[rows], output_size):
                    continue
                found = x, y, proposed, delta_pixels
                break
            if found is not None:
                break
        if found is None:
            diagnostic['occupied_bake_cells'] = int(blocked.sum())
            raise ResidualPlacementError(f'No row-major free padded box for residual UV chart {ci}',
                                         diagnostic)
        x, y, uv, delta_pixels = found
        # The entire padded box is reserved, not merely center samples of its
        # triangles. Thin tips cannot remain invisible to the next chart.
        blocked[y:y+height, x:x+width] = True
        placements.append({'chart': ci, 'triangles': rows.tolist(),
                           'x': x, 'y': y, 'width': width, 'height': height,
                           'translation_bake_pixels': delta_pixels.tolist(),
                           'translation_uv': (delta_pixels/resolution).tolist(),
                           'area_scale': 1.0, 'rotation_change_degrees': 0.0})
    residual = overlap_pairs(uv, triangles, output_size)
    gltf_residual = overlap_pairs(_gltf_uv(uv), triangles, output_size)
    gltf_degenerate = np.flatnonzero(_signed_uv_area(_gltf_uv(uv), triangles) == 0)
    if residual or gltf_residual or len(gltf_degenerate):
        raise ResidualPlacementError('Residual chart placement left exact positive-area intersections',
                                     {'remaining_pairs': [list(pair) for pair in residual],
                                      'gltf_pairs': [list(pair) for pair in gltf_residual],
                                      'gltf_degenerate_triangles': gltf_degenerate.tolist(),
                                      'involved_charts': order, 'placements_completed': placements})
    result, meta = dict(data), copy.deepcopy(metadata)
    result['uv_new'] = uv
    meta['residual_chart_placement'] = {
        'resolution': resolution, 'gutter_bake_pixels': gutter,
        'classifier': 'shared chain exact closed triangle/texel footprint, including subtexels',
        'scan': 'row-major first free padded bounding box; translation only',
        'involved_charts': order, 'placements': placements,
        'positive_cross_pairs_before': len(pairs), 'positive_pairs_after_float32': 0,
        'positive_pairs_after_gltf_float32': 0, 'gltf_degenerate_uv_triangles': 0,
        'other_chart_UVs_unchanged': True}
    return result, meta


def _write_failure(output, failure_path, diagnostic):
    text = json.dumps(diagnostic, indent=2)+'\n'
    local = output/'layout_failure.json'
    local.write_text(text)
    if failure_path is not None:
        persistent = Path(failure_path)
        persistent.parent.mkdir(parents=True, exist_ok=True)
        if persistent != local:
            persistent.write_text(text)


def run_pack(work_dir, settings, *, failure_path=None):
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
            _write_failure(output, failure_path, diagnostic)
            raise
        pairs = overlap_pairs(data['uv_new'], data['tri'], settings.get('image_size', 2048))
        history.append({'isolation_pass': number, 'chart_count': len(metadata['new_charts']),
                        'positive_area_overlap_pairs': len(pairs),
                        'overlap_examples': [list(pair) for pair in pairs[:8]]})
        if not pairs:
            break
        if number >= 1 and all(data['chart'][a] != data['chart'][b] for a, b in pairs):
            try:
                data, metadata = _place_residual_charts(data, metadata, pairs, settings)
            except ResidualPlacementError as error:
                diagnostic = {'phase': 'residual_chart_placement',
                              'isolation_pass': number, 'history': history,
                              'remaining_pairs': [list(pair) for pair in pairs],
                              'error': str(error), 'placement': error.diagnostic}
                _write_failure(output, failure_path, diagnostic)
                raise
            history[-1]['positive_area_overlap_pairs_after_placement'] = 0
            history[-1]['reinserted_charts'] = metadata['residual_chart_placement']['involved_charts']
            break
        if number == maximum:
            diagnostic = {'phase': 'exact_overlap_isolation', 'isolation_pass': number,
                          'maximum_isolation_passes': maximum, 'history': history,
                          'error': f'{len(pairs)} positive-area intersections remain',
                          'remaining_pairs': [list(pair) for pair in pairs]}
            _write_failure(output, failure_path, diagnostic)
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
    # Audit the persisted payload, not merely a pre-serialization float64 view.
    with np.load(output/'packed.npz') as serialized:
        residual = overlap_pairs(serialized['uv_new'], serialized['tri'],
                                 settings.get('image_size', 2048))
        gltf_uv = _gltf_uv(serialized['uv_new'])
        gltf_residual = overlap_pairs(gltf_uv, serialized['tri'], settings.get('image_size', 2048))
        gltf_degenerate = np.flatnonzero(_signed_uv_area(gltf_uv, serialized['tri']) == 0)
    if residual or gltf_residual or len(gltf_degenerate):
        diagnostic = {'phase': 'serialized_uv_overlap', 'history': history,
                      'remaining_pairs': [list(pair) for pair in residual],
                      'gltf_pairs': [list(pair) for pair in gltf_residual],
                      'gltf_degenerate_triangles': gltf_degenerate.tolist(),
                      'error': f'{len(residual)} Blender / {len(gltf_residual)} glTF positive-area '
                               f'intersections and {len(gltf_degenerate)} degenerate glTF UV triangles '
                               'after serialization'}
        _write_failure(output, failure_path, diagnostic)
        raise ValueError(diagnostic['error'])
    if 'residual_chart_placement' in metadata:
        metadata['residual_chart_placement']['positive_pairs_after_serialization'] = 0
    (output/'layout.json').write_text(json.dumps(metadata, indent=2)+'\n')
    return metadata
