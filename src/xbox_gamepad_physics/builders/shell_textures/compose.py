"""V2 image composition with material-scoped shell ownership."""
import hashlib
import json
from pathlib import Path

import numpy as np

from .bake import ROLES


def raster(triangles, width):
    """Prototype pixel-center raster; shared edges are not positive-area overlaps."""
    count = np.zeros((width, width), np.uint16)
    for a, b, c in np.asarray(triangles) * width:
        denominator = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(denominator) < 1e-10:
            continue
        points = np.array([a, b, c])
        low = np.maximum(0, np.floor(points.min(0) - .5).astype(int))
        high = np.minimum(width - 1, np.ceil(points.max(0) - .5).astype(int))
        if np.any(high < low):
            continue
        x, y = np.meshgrid(np.arange(low[0], high[0] + 1) + .5,
                           np.arange(low[1], high[1] + 1) + .5)
        dx, dy = x - a[0], y - a[1]
        u = (dx * (c[1] - a[1]) - dy * (c[0] - a[0])) / denominator
        v = ((b[0] - a[0]) * dy - (b[1] - a[1]) * dx) / denominator
        inside = (u >= -1e-8) & (v >= -1e-8) & (u + v <= 1 + 1e-8)
        count[low[1]:high[1] + 1, low[0]:high[0] + 1] += inside
    return count


def owned_coverage(triangles, width, margin):
    """Own every closed classifier footprint, then the unchanged bake margin.

    The classifier sees serialized glTF UV0 in top-left image coordinates. Use
    its exact float32 V conversion before mapping covered cells back to our
    bottom-left bake buffers. This includes slivers with no pixel-center hit.
    """
    from scipy.ndimage import maximum_filter
    from .coverage import chain_footprint
    triangles = np.asarray(triangles, dtype=np.float32)
    if triangles.shape != (len(triangles), 3, 2) or not len(triangles):
        raise ValueError('Target coverage requires nonempty UV triangles')
    if not np.isfinite(triangles).all():
        raise ValueError('Target UV triangles must be finite')
    count = raster(triangles, width)
    gltf = triangles.copy()
    gltf[:, :, 1] = 1 - gltf[:, :, 1]
    footprint = chain_footprint()
    shell = np.zeros((width, width), dtype=bool)
    for triangle in gltf:
        x, y = footprint(triangle, width, width)
        shell[width - 1 - (y % width), x % width] = True
    owned = maximum_filter(shell, size=2 * margin + 1, mode='constant') > 0
    return shell, owned, count


def resize_float(array, width):
    from PIL import Image
    return np.stack([np.asarray(Image.fromarray(array[:, :, component]).resize(
        (width, width), Image.Resampling.LANCZOS)) for component in range(array.shape[2])], 2)


def encode_srgb(array):
    return np.where(array <= .0031308, array * 12.92,
                    1.055 * np.power(np.maximum(array, 0), 1 / 2.4) - .055)


def normal_rgb(array):
    normal = array * 2 - 1
    length = np.linalg.norm(normal, axis=2, keepdims=True)
    return (normal / np.maximum(length, 1e-20) + 1) / 2


def composite_array(original, baked, owned):
    """Change only the explicitly owned pixels of a copy of source bytes."""
    if original.shape != baked.shape or original.shape[:2] != owned.shape:
        raise ValueError('Source, baked image and ownership mask dimensions disagree')
    result = original.copy()
    result[owned] = np.uint8(np.clip(np.rint(baked[owned] * 255), 0, 255))
    return result


def bake_support(support, owned, epsilon_multiple=8):
    """Locate fully baked values independently of material alpha.

    The auxiliary unit-emission pass uses the same UVs, margin and filtering.
    Allow eight float32 epsilons of unit-white arithmetic error; partially
    covered/clear values are not treated as a complete material sample.
    """
    from scipy.ndimage import distance_transform_edt
    tolerance = epsilon_multiple * np.finfo(np.float32).eps
    valid = np.isfinite(support) & (support >= 1 - tolerance)
    if not valid.any():
        raise ValueError('No fully supported bake values are available for dilation')
    missing = owned & ~valid
    nearest = distance_transform_edt(~valid, return_distances=False, return_indices=True) if missing.any() else None
    return valid, missing, nearest


def extend_baked_values(baked, missing, nearest):
    """Extend existing baked RGBA values; never insert an opacity constant."""
    if not missing.any():
        return baked
    result = baked.copy()
    result[missing] = baked[tuple(nearest[:, missing])]
    return result


def compose(work_dir, source_images, tri_uv, settings, *, output_dir=None):
    """Write new role PNGs and return material-scoped ownership measurements.

    V2's other parts remain bound to original images. Their coverage in these
    new images is empty. Geometric-only and margin-inclusive counts are both
    retained so required padding is not silently called an island pixel.
    """
    from PIL import Image

    work = Path(work_dir)
    output = Path(output_dir) if output_dir is not None else work / 'textures'
    output.mkdir(parents=True, exist_ok=True)
    width = settings['output']
    margin = settings['padding_output_pixels']
    shell, owned, count = owned_coverage(tri_uv, width, margin)
    support_path = work / 'support.npy'
    if not support_path.is_file():
        raise ValueError('Missing auxiliary bake support; regenerate the correspondence bake')
    support = resize_float(np.load(support_path)[:, :, :1], width)[:, :, 0]
    epsilon_multiple = settings.get('composition', {}).get('support_float32_epsilon_multiple', 8)
    valid, missing, nearest = bake_support(support, owned, epsilon_multiple)
    report = {
        'coverage_definition': 'Chain closed exact triangle/texel footprints plus margin on the new shell-only material; other parts retain original material/images',
        'geometric_shell_texels': int(shell.sum()), 'owned_texels': int(owned.sum()),
        'target_shared_pixel_centers': int((count > 1).sum()),
        'bake_support': {
            'fully_supported_texels': int(valid.sum()),
            'incomplete_owned_texels_before_dilation': int(missing.sum()),
            'incomplete_exact_footprint_texels_before_dilation': int((missing & shell).sum()),
            'unit_white_tolerance': float(epsilon_multiple * np.finfo(np.float32).eps),
            'dilation': 'Nearest fully supported existing baked RGBA after the unchanged bake margin and Lanczos filter; no constant fill',
        },
        'other_part_coverage_on_new_material': 0, 'channels': {},
    }
    all_diff = np.zeros((width, width), bool)
    for index, role in enumerate(ROLES):
        source = Path(source_images[role])
        destination = output / (role + '.png')
        if source.resolve() == destination.resolve():
            raise ValueError('Composition output must not overwrite an input image')
        original = np.array(Image.open(source).convert('RGBA'))[::-1].copy()
        if original.shape != (width, width, 4):
            raise ValueError(f'Expected {width}x{width} source image for {role}')
        rgb = resize_float(np.load(work / f'image_{index}_rgb.npy')[:, :, :3], width)
        alpha = resize_float(np.load(work / f'image_{index}_alpha.npy')[:, :, :1], width)
        if index in (0, 2):
            rgb = encode_srgb(rgb)
        if role == 'normal':
            rgb = normal_rgb(rgb)
        baked = np.concatenate([rgb, alpha], 2)
        baked = extend_baked_values(baked, missing, nearest)
        result = composite_array(original, baked, owned)
        Image.fromarray(result[::-1]).save(destination)
        saved = np.array(Image.open(destination).convert('RGBA'))[::-1]
        if not np.array_equal(saved, result):
            raise ValueError(f'PNG readback differs from composite: {role}')
        diff = np.any(saved != original, 2)
        all_diff |= diff
        report['channels'][role] = {
            'file': str(destination), 'changed_texels': int(diff.sum()),
            'changed_outside_owned_shell_coverage': int((diff & ~owned).sum()),
            'changed_outside_geometric_islands': int((diff & ~shell).sum()),
            'sha256': hashlib.sha256(destination.read_bytes()).hexdigest(),
        }
    np.savez_compressed(work / 'composition_masks.npz', shell=owned,
                        geometric_shell=shell, owned=owned, diff=all_diff)
    report['changed_outside_owned_shell_coverage_union'] = int((all_diff & ~owned).sum())
    (work / 'composition.json').write_text(json.dumps(report, indent=2) + '\n')
    return report
