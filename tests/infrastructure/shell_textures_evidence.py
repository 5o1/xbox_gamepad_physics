"""Node-only definition and byte gates for an actual shell-texture scratch run."""
import argparse
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image

from xbox_gamepad_physics.builders.shell_correction.glb import acc, read
from xbox_gamepad_physics.builders.shell_textures.glb import body_primitive, image_bytes, role_textures
from xbox_gamepad_physics.builders.shell_textures.layout.geometry import overlap_pairs


def evidence(source, output, work, classifier_path):
    source, output, work = map(Path, (source, output, work))
    before, old = read(source)
    after, packed = read(output / 'xbox_one_s_controllergamepad_animated.retextured.glb')
    body, original = body_primitive(before)
    _, target = body_primitive(after)
    oi = acc(before, old, original['indices']).reshape(-1, 3)
    ni = acc(after, packed, target['indices']).reshape(-1, 3)
    positions = np.array_equal(acc(before, old, original['attributes']['POSITION'])[oi],
                               acc(after, packed, target['attributes']['POSITION'])[ni])
    normals = np.array_equal(acc(before, old, original['attributes']['NORMAL'])[oi],
                             acc(after, packed, target['attributes']['NORMAL'])[ni])
    with np.load(work / 'source_corners.npz') as src, np.load(work / 'layout/unpacked.npz') as layout:
        uv_source = np.array_equal(src['uv'], layout['uv_src'][layout['tri']])
        source_index_order = np.array_equal(src['indices'], oi)
        source_material = bool(np.all(src['material'] == 0))  # one imported source slot
    uv = acc(after, packed, target['attributes']['TEXCOORD_0'])
    tangent = acc(after, packed, target['attributes']['TANGENT'])
    pairs = overlap_pairs(uv, ni)
    q = uv[ni].astype(float)
    determinants = np.linalg.det(np.stack([q[:, 1]-q[:, 0], q[:, 2]-q[:, 0]], axis=1))
    metadata_prefix = {key: after[key][:len(before[key])] == before[key]
                       for key in ('materials', 'images', 'textures', 'samplers', 'accessors', 'bufferViews')}
    non_shell = {str(i): after['meshes'][i] == mesh for i, mesh in enumerate(before['meshes']) if i != body}
    structure = {key: after.get(key) == before.get(key)
                 for key in ('asset', 'nodes', 'scenes', 'scene', 'skins', 'animations')}
    slots = role_textures(before['materials'][original['material']])
    with np.load(work / 'bake/composition_masks.npz') as masks:
        owned = masks['owned'].copy()
    from test_shell_textures_opacity import load_classifier, opacity_report
    classifier = load_classifier(classifier_path)
    opacity = opacity_report(source, output / 'xbox_one_s_controllergamepad_animated.retextured.glb', classifier)
    exact = np.zeros(owned.shape, dtype=bool)
    width, height = owned.shape[1], owned.shape[0]
    for face in ni:
        x, y = classifier.covered_texels(uv[face], width, height)
        exact[height - 1 - y % height, x % width] = True
    unowned_footprint = int((exact & ~owned).sum())
    rows = json.loads((output / 'manifest.json').read_text())['images']
    outside = {}
    for row in rows:
        role = row['role']
        im = before['textures'][slots[role]]['source']
        import io
        old_image = np.array(Image.open(io.BytesIO(image_bytes(before, old, im))).convert('RGBA'))[::-1]
        new_image = np.array(Image.open(output / row['file']).convert('RGBA'))[::-1]
        diff = np.any(old_image != new_image, axis=2)
        outside[role] = int((diff & ~owned).sum())
    layout_metadata = json.loads((work / 'layout/layout.json').read_text())
    density = []
    with np.load(work / 'layout/packed.npz') as layout:
        for chart in layout_metadata['new_charts']:
            selected = layout['chart'] == chart['id']
            # Measure the actual serialized UV0, including float32 V conversion,
            # rather than a higher-precision intermediate packer coordinate.
            points = q[selected]
            area = float(np.abs(np.linalg.det(np.stack([
                points[:, 1]-points[:, 0], points[:, 2]-points[:, 0]], axis=1))).sum()/2*2048**2)
            geometry_area = float(layout['geometry_area_mm2'][selected].sum())
            actual_density = float(np.sqrt(area/geometry_area))
            desired = chart['density_px_mm']
            density.append({'chart': chart['id'], 'desired_px_per_mm': desired,
                            'actual_px_per_mm': actual_density,
                            'relative_error': actual_density/desired-1})
    result = {
        'triangles': len(oi), 'output_triangles': len(ni),
        'native_corner_positions_exact': positions, 'native_corner_normals_exact': normals,
        'native_corner_order_exact': source_index_order, 'UV_src_exact': uv_source,
        'source_material_slot_exact_before_binding_new_material': source_material,
        'exact_positive_area_overlaps': len(pairs), 'UV_degenerate_triangles': int((determinants == 0).sum()),
        'all_target_mikk_signs_positive': bool(np.all(tangent[:, 3] == 1)),
        'zero_target_tangents': int((np.linalg.norm(tangent[:, :3], axis=1) < 1e-8).sum()),
        'original_binary_prefix_exact': packed[:len(old)] == old,
        'original_metadata_arrays_exact': metadata_prefix, 'non_shell_mesh_records_exact': non_shell,
        'original_structure_exact': structure, 'changed_outside_owned': outside,
        'exact_footprint_unowned_texels': unowned_footprint,
        'opacity_invariant': opacity,
        'density_report': density,
        'density_max_absolute_relative_error': max(abs(row['relative_error']) for row in density),
    }
    result['passed'] = all((positions, normals, source_index_order, uv_source, source_material,
        len(oi) == len(ni), not pairs, not np.any(determinants == 0),
        result['all_target_mikk_signs_positive'], result['original_binary_prefix_exact'],
        all(metadata_prefix.values()), all(non_shell.values()), all(structure.values()),
        not any(outside.values()), unowned_footprint == 0, opacity['passed']))
    return result


def compare_bytes(first, second):
    def inventory(root):
        return {p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sorted(root.rglob('*')) if p.is_file()}
    a, b = inventory(Path(first)), inventory(Path(second))
    return {'all_bytes_equal': a == b, 'first': a, 'second': b,
            'different_files': sorted(k for k in a.keys() | b.keys() if a.get(k) != b.get(k))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--work', required=True)
    parser.add_argument('--report', required=True)
    parser.add_argument('--second')
    parser.add_argument('--classifier', default=os.environ.get('XGP_VISUAL_MESHBASE_CLASSIFIER'))
    args = parser.parse_args()
    if not args.classifier:
        raise ValueError('exact opacity qualification requires the actual chain classifier path')
    result = evidence(args.source, args.output, args.work, args.classifier)
    if args.second:
        result['determinism'] = compare_bytes(args.output, args.second)
        result['passed'] &= result['determinism']['all_bytes_equal']
    Path(args.report).write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({key: value for key, value in result.items() if key != 'density_report'}, indent=2))
    if not result['passed']:
        raise SystemExit('critical shell-texture definition gate failed')


if __name__ == '__main__':
    main()
