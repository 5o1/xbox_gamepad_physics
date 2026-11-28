"""Source-island surface-gradient filtering from the reviewed V2 prototype.

The scalar source-island metric and rank-one continuation limitations are retained;
this is not a new geodesic filter. Correction coordinates are supplied by the
version resolver, never read from a historical checkout.
"""
from collections import defaultdict
import hashlib
import json
from pathlib import Path

import numpy as np


def extract_source(ob, work_dir, scale_mm, uv_layer='UV_src'):
    """Write the current source correspondence for the external CPU filter."""
    mesh = ob.data
    mesh.calc_loop_triangles()
    directory = Path(work_dir)
    directory.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        directory / 'source_geometry.npz',
        uv=np.array([item.uv[:] for item in mesh.uv_layers[uv_layer].data]),
        pos_mm=np.array([tuple(ob.matrix_world @ vertex.co) for vertex in mesh.vertices]) * scale_mm,
        loop_vertex=np.array([loop.vertex_index for loop in mesh.loops]),
        tri=np.array([triangle.loops[:] for triangle in mesh.loop_triangles]),
        triangle_polygons=np.array([triangle.polygon_index for triangle in mesh.loop_triangles]))


def _pixels(t, width):
    points = t * width
    low = np.maximum(0, np.floor(points.min(0) - .5).astype(int))
    high = np.minimum(width - 1, np.ceil(points.max(0) - .5).astype(int))
    a, b, c = points
    denominator = np.linalg.det(np.stack([b - a, c - a]))
    if abs(denominator) < 1e-10:
        distances = ((points[:, None] - points[None, :]) ** 2).sum(2)
        i, j = np.unravel_index(distances.argmax(), distances.shape)
        samples = max(2, int(np.ceil(abs(points[j] - points[i]).max() * 4)) + 1)
        q = np.floor(points[i] + np.linspace(0, 1, samples)[:, None] *
                     (points[j] - points[i])).astype(int)
        q = q[(q[:, 0] >= 0) & (q[:, 0] < width) &
              (q[:, 1] >= 0) & (q[:, 1] < width)]
        return q[:, 1], q[:, 0]
    if np.any(high < low):
        return [], []
    x, y = np.meshgrid(np.arange(low[0], high[0] + 1) + .5,
                       np.arange(low[1], high[1] + 1) + .5)
    dx, dy = x - a[0], y - a[1]
    u = (dx * (c[1] - a[1]) - dy * (c[0] - a[0])) / denominator
    v = ((b[0] - a[0]) * dy - (b[1] - a[1]) * dx) / denominator
    inside = (u >= -1e-10) & (v >= -1e-10) & (u + v <= 1 + 1e-10)
    return (y[inside] - .5).astype(int), (x[inside] - .5).astype(int)


def filter_normal(work_dir, source_normal_png, settings):
    """Create the unchanged V2 masked gradient high-pass and RNM detail map."""
    from PIL import Image
    from scipy.signal import fftconvolve
    from scipy.spatial import cKDTree

    output = Path(work_dir)
    archive = np.load(output / 'source_geometry.npz')
    uv, triangles = archive['uv'], archive['tri']
    points = archive['pos_mm'][archive['loop_vertex'][triangles]]
    triangle_uv = uv[triangles]
    width = settings['output']
    filter_settings = settings['normal_filter']
    support_mm = filter_settings['support_radius_mm']
    sigma_mm = filter_settings['sigma_mm']
    parent = np.arange(len(triangles))
    edges = {}

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    for index, triangle in enumerate(triangle_uv):
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = tuple(sorted([tuple(np.round(triangle[a], 7)),
                                tuple(np.round(triangle[b], 7))]))
            if key[0] == key[1]:
                continue
            if key in edges:
                parent[root(index)] = root(edges[key])
            else:
                edges[key] = index
    islands = defaultdict(list)
    for index in range(len(triangles)):
        islands[root(index)].append(index)
    uv_area = np.abs(np.linalg.det(np.stack([
        triangle_uv[:, 1] - triangle_uv[:, 0],
        triangle_uv[:, 2] - triangle_uv[:, 0]], axis=1))) / 2
    area = np.linalg.norm(np.cross(points[:, 1] - points[:, 0],
                                   points[:, 2] - points[:, 0]), axis=1) / 2
    valid = (uv_area > 1e-16) & (area > filter_settings['source_valid_area_mm2'])
    density = np.full(len(triangles), np.nan)
    density[valid] = width * np.sqrt(uv_area[valid] / area[valid])
    centers = points.mean(1)
    singular = np.linalg.svd((triangle_uv[:, 1:] - triangle_uv[:, :1]) * width,
                            compute_uv=False)
    resolved = valid & (singular[:, 1] >= filter_settings['source_minor_extent_pixels'])
    if not resolved.any():
        raise ValueError('No source triangle resolves a two-dimensional one-texel metric')
    tree = cKDTree(centers[resolved])
    valid_ids = np.flatnonzero(resolved)
    original = np.array(Image.open(source_normal_png).convert('RGBA'))[::-1].copy()
    if original.shape != (width, width, 4):
        raise ValueError(f'Expected {width}x{width} source normal image')
    normal = original[:, :, :3].astype(np.float64) * 2 / 255 - 1
    positive = normal[:, :, 2] > 0
    gradient = np.zeros((width, width, 2))
    gradient[positive] = -normal[positive, :2] / normal[positive, 2, None]
    result = original.copy()
    lowpass = np.zeros_like(gradient)
    owned = np.zeros((width, width), bool)
    ownership_count = np.zeros((width, width), np.uint16)
    source_coverage = np.zeros((width, width), bool)
    rows = []
    for island, ids in enumerate(islands.values()):
        indices = np.array(ids)
        valid_indices = indices[valid[indices]]
        fallback = None
        cloud = triangle_uv[indices].reshape(-1, 2) * width
        _, _, axes = np.linalg.svd(cloud - cloud.mean(0), full_matrices=False)
        minor_width = float(np.ptp(cloud @ axes[1]))
        if len(valid_indices) and minor_width >= filter_settings['source_minor_extent_pixels']:
            scale = float(width * np.sqrt(uv_area[valid_indices].sum() /
                                          area[valid_indices].sum()))
        else:
            _, neighbor = tree.query(centers[indices].mean(0))
            source_triangle = int(valid_ids[neighbor])
            scale = float(density[source_triangle])
            fallback = {
                'method': 'nearest source triangle resolving both UV directions at one texel',
                'triangle': source_triangle,
                'distance_mm': float(np.linalg.norm(centers[source_triangle] - centers[indices].mean(0))),
                'reason': 'Rank-one or subpixel-minor source island has no resolved 2D metric',
                'true_island_two_dimensional_px_per_mm': None,
            }
        mask = np.zeros((width, width), bool)
        for triangle in triangle_uv[indices]:
            y, x = _pixels(triangle, width)
            mask[y, x] = True
        source_coverage |= mask
        mask &= positive
        ownership_count[mask] += 1
        if not mask.any():
            continue
        y, x = np.nonzero(mask)
        radius, sigma = support_mm * scale, sigma_mm * scale
        padding = int(np.ceil(radius))
        y0, y1 = max(0, y.min() - padding), min(width, y.max() + padding + 1)
        x0, x1 = max(0, x.min() - padding), min(width, x.max() + padding + 1)
        local_mask = mask[y0:y1, x0:x1].astype(float)
        axis = np.arange(-padding, padding + 1)
        kx, ky = np.meshgrid(axis, axis)
        squared = kx * kx + ky * ky
        kernel = np.exp(-squared / (2 * sigma * sigma)) * (squared <= radius * radius)
        kernel /= kernel.sum()
        denominator = fftconvolve(local_mask, kernel, mode='same')
        local_lowpass = np.zeros(local_mask.shape + (2,))
        for component in (0, 1):
            numerator = fftconvolve(gradient[y0:y1, x0:x1, component] * local_mask,
                                    kernel, mode='same')
            local_lowpass[:, :, component] = numerator / np.maximum(denominator, 1e-20)
        local = mask[y0:y1, x0:x1]
        lowpass[y0:y1, x0:x1][local] = local_lowpass[local]
        owned |= mask
        rows.append({
            'island': island, 'triangles': len(indices),
            'nondegenerate_metric_triangles': len(valid_indices),
            'UV_degenerate_triangles': int((~valid[indices]).sum()),
            'source_minor_extent_texels': minor_width, 'coverage_texels': int(mask.sum()),
            'px_per_mm': scale, 'support_radius_mm': support_mm,
            'support_radius_pixels': radius, 'gaussian_sigma_mm': sigma_mm,
            'gaussian_sigma_pixels': sigma, 'density_fallback': fallback,
        })
    highpass = gradient - lowpass
    detail = np.concatenate([-highpass, np.ones((width, width, 1))], axis=2)
    detail /= np.linalg.norm(detail, axis=2, keepdims=True)
    # Explicit RNM onto flat: retain the prototype's operation ordering.
    tangent = np.array([0., 0., 2.])
    flipped = detail * np.array([-1., -1., 1.])
    resolved_normal = tangent * (flipped @ tangent)[:, :, None] - flipped * tangent[2]
    resolved_normal /= np.linalg.norm(resolved_normal, axis=2, keepdims=True)
    result[owned, :3] = np.uint8(np.clip(np.rint((resolved_normal[owned] + 1) * 127.5), 0, 255))
    image_path = output / 'detail_normal.png'
    Image.fromarray(result[::-1]).save(image_path)
    report = {
        'method': 'Source-island normalized circular Gaussian gradient high-pass; RNM onto flat',
        'support_radius_mm': support_mm, 'gaussian_sigma_mm': sigma_mm,
        'feather_mm': filter_settings['feather_mm'], 'islands': rows,
        'source_uv_degenerate_triangles': int((uv_area <= 1e-16).sum()),
        'texels_processed': int(owned.sum()),
        'source_nonpositive_normal_z_texels_unprocessed': int((~positive & source_coverage).sum()),
        'atlas_texels_processed_by_multiple_source_islands': int((ownership_count > 1).sum()),
        'source_png_sha256': hashlib.sha256(Path(source_normal_png).read_bytes()).hexdigest(),
        'detail_png_sha256': hashlib.sha256(image_path.read_bytes()).hexdigest(),
        'metric_limitation': 'Scalar source-island metric approximation, not a geodesic filter; rank-one source metrics are explicitly unresolved.',
    }
    (output / 'filter_settings.json').write_text(json.dumps(report, indent=2) + '\n')
    return image_path, report
