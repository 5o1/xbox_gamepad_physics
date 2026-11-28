"""CPU-only maintainer orchestration; no asset-store publication."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time

OUTPUT_GLB = 'xbox_one_s_controllergamepad_animated.retextured.glb'
GENERATOR = 'scripts/build_shell_textures.py'
ROOT = Path(__file__).resolve().parents[4]


def _json(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def maintainer_command(blender='blender', phase='prepare', config='stage_config.json', threads=8):
    """Actual subprocess command, also exposing shared source to recipe inventory."""
    from ..shell_correction import glb as shared_reader
    return [str(blender), '--background', '--threads', str(threads),
            '--python-exit-code', '1', '--python', str(Path(__file__).with_name('blender_stage.py')),
            '--', phase, str(config), str(Path(shared_reader.__file__).resolve())]


def _run_blender(blender, phase, config, work, threads):
    import os
    command = maintainer_command(blender, phase, config, threads)
    env = {**os.environ, 'CUDA_VISIBLE_DEVICES': '', 'TMPDIR': str(work / 'tmp'),
           'XDG_CACHE_HOME': str(work / 'cache'), 'PYTHONDONTWRITEBYTECODE': '1'}
    started = time.monotonic()
    with (work / (phase + '.log')).open('w') as log:
        subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True,
                       env=env, timeout=7200, cwd=ROOT)
    return time.monotonic() - started


def _shell_attributes(source, work):
    import numpy as np
    from .glb import acc, body_primitive, read
    document, binary = read(source)
    _, primitive = body_primitive(document)
    with np.load(work / 'source_corners.npz') as archive:
        source_indices = archive['indices'].reshape(-1)
    with np.load(work / 'shell_corner_attributes.npz') as archive:
        uv, tangent = archive['uv'], archive['tangent']
    if len(uv) != len(source_indices) or not np.isfinite(uv).all() or not np.isfinite(tangent).all():
        raise ValueError('missing or invalid shell corner attributes')
    # Retain source vertex identity even where coincident positions are unwelded.
    key = np.empty(len(uv), dtype=[('source', '<u4'), ('uv', '<f4', (2,)), ('tangent', '<f4', (4,))])
    key['source'], key['uv'], key['tangent'] = source_indices, uv, tangent
    _, first, inverse = np.unique(key, return_index=True, return_inverse=True)
    attrs = {name: acc(document, binary, index)[source_indices[first]].copy()
             for name, index in primitive['attributes'].items()}
    attrs['TEXCOORD_0'], attrs['TANGENT'] = uv[first], tangent[first]
    return attrs, inverse.astype(np.uint32)


def build(output, *, corrected_glb, correction_data, blender, parameters, work_dir=None,
          diagnostics_dir=None):
    """Generate unversioned stage files; caller owns finish/version publication."""
    from . import layout, normal
    from .compose import compose
    from .glb import ROLES, extract_images, write_retextured
    import numpy as np

    if parameters.get('device') != 'CPU':
        raise ValueError('shell_textures requires the fixed CPU recipe')
    output, source, data = Path(output).resolve(), Path(corrected_glb).resolve(), Path(correction_data).resolve()
    if not source.is_file() or not (data / 'parameters.json').is_file():
        raise FileNotFoundError('missing corrected GLB or resolved shell_correction_data parameters.json')
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f'refusing to overwrite nonempty stage output: {output}')
    work = Path(work_dir).resolve() if work_dir is not None else output.parent / ('.' + output.name + '-work')
    work.mkdir(parents=True, exist_ok=True)
    (work / 'tmp').mkdir(exist_ok=True)
    output.mkdir(parents=True, exist_ok=True)
    source_images = extract_images(source, work / 'source_images')
    config = work / 'stage_config.json'
    _json(config, {'corrected_glb': str(source), 'correction_data': str(data),
                   'work_dir': str(work), 'parameters': parameters,
                   'source_images': {role: str(path) for role, path in source_images.items()}})
    times = {}
    times['prepare'] = _run_blender(blender, 'prepare', config, work, parameters['cpu_threads'])
    started = time.monotonic()
    # The chain recipe supplies a location outside its disposable output tree.
    # Direct CLI callers retain the receipt in their --work-dir.
    diagnostics = Path(diagnostics_dir).resolve() if diagnostics_dir is not None else work
    failure_path = diagnostics / 'layout_failure.json'
    try:
        layout.run_pack(work / 'layout',
                        {**parameters['layout'], 'residual_placement_resolution': parameters['resolution']},
                        failure_path=failure_path)
    except ValueError as error:
        if failure_path.is_file():
            raise ValueError(f'{error}; persistent layout diagnostics: {failure_path}') from error
        raise
    times['layout'] = time.monotonic() - started
    started = time.monotonic()
    normal.filter_normal(work / 'bake', source_images['normal'], parameters)
    times['filter'] = time.monotonic() - started
    times['bake'] = _run_blender(blender, 'bake', config, work, parameters['cpu_threads'])
    started = time.monotonic()
    with np.load(work / 'bake/target_uv.npz') as archive:
        composition = compose(work / 'bake', source_images, archive['tri_uv'], parameters,
                              output_dir=output / 'textures')
    attrs, indices = _shell_attributes(source, work)
    images = {role: output / 'textures' / (role + '.png') for role in ROLES}
    rows = write_retextured(source, output / OUTPUT_GLB, attrs, indices, images)
    for row in rows:
        row['file'] = 'textures/' + row['file']
    tangent = attrs['TANGENT']
    manifest = {'schema_version': 1, 'shell_material': 'Xbox_One_S_rebaked_shell',
                'images': rows, 'bake_settings': parameters, 'device': 'CPU',
                'composition': {key: value for key, value in composition.items() if key != 'channels'},
                'tangent_diagnostics': {
                    'zero_length_tangents': int((np.linalg.norm(tangent[:, :3], axis=1) < 1e-8).sum()),
                    'w_values': sorted(set(tangent[:, 3].astype(float).tolist())),
                    'note': 'Mikk output is retained; no synthetic tangent is substituted for an input sliver.'}}
    _json(output / 'manifest.json', manifest)
    (output / 'README.md').write_text(
        '# Xbox One S shell correspondence textures\n\n'
        'Generated from the version-selected corrected GLB and shell correction data. '
        'The shell uses a new material and five CPU-baked textures. Other parts, '
        'materials and original images are retained unchanged.\n\n'
        'Model by BatonyRobson, CC BY 4.0. Texture layout and maps are modified. '
        'This candidate does not imply new appearance, contact or hardware approval. '
        'Regenerate through scripts/regenerate_assets.py after selection of the correction normals.\n')
    times['compose_and_glb'] = time.monotonic() - started
    _json(work / 'phase_times.json', times)
    return output


def _blobs():
    paths = list(Path(__file__).parent.rglob('*.py')) + [ROOT / GENERATOR,
             ROOT / 'src/xbox_gamepad_physics/builders/recipes/shell_textures.py',
             ROOT / 'src/xbox_gamepad_physics/builders/recipes/common.py',
             ROOT / 'scripts/build_visual_meshbase.py',
             ROOT / 'src/xbox_gamepad_physics/builders/shell_correction/glb.py']
    result = {}
    for path in sorted(paths):
        content = path.read_bytes()
        result[path.relative_to(ROOT).as_posix()] = hashlib.sha1(
            b'blob ' + str(len(content)).encode() + b'\0' + content).hexdigest()
    return result


def main(argv=None):
    from xbox_gamepad_physics.asset_versions import AssetVersions, version_id
    from xbox_gamepad_physics.builders.recipes import shell_textures as recipe
    from xbox_gamepad_physics.builders.recipes.common import finish
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset-root', type=Path, default=ROOT / 'assets/xbox_one_s')
    parser.add_argument('--config', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='Scratch version directory; supports {version}')
    parser.add_argument('--work-dir', type=Path)
    parser.add_argument('--blender', type=Path, required=True)
    parser.add_argument('--created', default=None)
    args = parser.parse_args(argv)
    versions = AssetVersions(args.asset_root, args.config)
    corrected = versions.resolve('corrected_source')
    if corrected is None:
        raise ValueError('shell_textures is disabled because corrected_source is none')
    data = versions.resolve('shell_correction_data')
    upstream = {'corrected_source': corrected.name, 'shell_correction_data': data.name}
    parameters, tools, blobs = recipe.parameters(), recipe.tools(args.blender), _blobs()
    identifier = version_id(GENERATOR, blobs, tools, parameters, upstream, args.created)
    output = Path(str(args.output).replace('{version}', identifier))
    if output.name != identifier:
        raise ValueError(f'output version directory must be named {identifier}; use {{version}}')
    build(output, corrected_glb=corrected / recipe.CORRECTED_GLB,
          correction_data=data, blender=args.blender, parameters=parameters, work_dir=args.work_dir)
    finish('shell_textures', output, generator=GENERATOR, upstream=upstream, blobs=blobs,
           tools=tools, parameters=parameters, identifier=identifier, fingerprint=identifier.rsplit('-', 1)[1])
    if args.created is not None:
        # The shared finish API defaults to the execution date. Preserve explicit
        # fixture creation dates without a second metadata serialization path.
        record = json.loads((output / 'version.json').read_text())
        record['created'] = args.created
        _json(output / 'version.json', record)
    print(output)


if __name__ == '__main__':
    main()
