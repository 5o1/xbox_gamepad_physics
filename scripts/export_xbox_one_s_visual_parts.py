"""Bake the identified BatonyRobson GLB into static visual parts, not physics.

Checks: exact mesh count, finite geometry, per-part provenance hashes,
and a manifest retaining original evaluated transforms and source materials.
All unverified metric or mechanical quantities remain null.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import tempfile

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / 'src'))
from xbox_gamepad_physics.asset_versions import selected_source

SOURCE_RECORD = PROJECT_ROOT / 'references/xbox_one_s_material_validation.json'


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


arguments = sys.argv[sys.argv.index('--') + 1:]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('paths', nargs='*', type=Path, help='optional legacy SOURCE OUTPUT or OUTPUT')
parser.add_argument('--asset-root', type=Path, default=PROJECT_ROOT / 'assets/xbox_one_s')
parser.add_argument('--output', type=Path)
args = parser.parse_args(arguments)
if args.output is not None or len(args.paths) == 1:
    require(not args.paths or (args.output is None and len(args.paths) == 1),
            'use --output or positional paths, not both')
    source_directory = selected_source(args.asset_root)
    sources = list(source_directory.glob('*.glb'))
    require(len(sources) == 1, f'{source_directory}: expected one source GLB')
    source_reference = 'assets/xbox_one_s/' + sources[0].relative_to(args.asset_root).as_posix()
    source, output = sources[0].resolve(), args.output or args.paths[0]
else:
    require(len(args.paths) == 2, 'expected --output, OUTPUT, or SOURCE OUTPUT')
    source, output = args.paths
    source = source.resolve()
    source_reference = str(source)
digest = hashlib.sha256(source.read_bytes()).hexdigest()
destination = output
destination.parent.mkdir(parents=True, exist_ok=True)
staging = tempfile.TemporaryDirectory(prefix=f'.{destination.name}-', dir=destination.parent)
output = Path(staging.name) / 'candidate'

import bpy

output.mkdir(parents=True, exist_ok=False)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=str(source), disable_bone_shape=True)
scene = bpy.context.scene
scene.frame_set(0)
scene.view_layers[0].update()
graph = bpy.context.evaluated_depsgraph_get()
originals = list(scene.objects)
custom_shapes = {bone.custom_shape for obj in originals if obj.type == 'ARMATURE'
                 for bone in obj.pose.bones if bone.custom_shape is not None}
meshes = sorted((o for o in originals if o.type == 'MESH' and o not in custom_shapes),
                key=lambda o: o.name)
require(len(meshes) == 16, f'Expected 16 source mesh objects, found {len(meshes)}')
records = []
for index, obj in enumerate(meshes):
    evaluated = obj.evaluated_get(graph)
    mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=graph)
    transform = evaluated.matrix_world.copy()
    mesh.transform(transform)
    if transform.to_3x3().determinant() < 0:
        mesh.flip_normals()
    mesh.calc_loop_triangles()
    vertices = [tuple(v.co) for v in mesh.vertices]
    require(vertices, f'{obj.name}: mesh has no vertices')
    require(
        all(math.isfinite(c) for v in vertices for c in v),
        f'{obj.name}: mesh contains a non-finite vertex',
    )
    name = obj.name.split('_XBox Gamepad')[0]
    stem = f'{index:02d}_{re.sub(r"[^a-zA-Z0-9_-]", "_", name)}_VISUAL_UNCALIBRATED'
    filename = stem + '.obj'
    path = output / filename
    with path.open('w') as handle:
        handle.write('# Visual geometry only. Source-native units; not a collision asset.\n')
        for v in vertices:
            handle.write('v ' + ' '.join(f'{c:.12g}' for c in v) + '\n')
        for t in mesh.loop_triangles:
            handle.write('f ' + ' '.join(str(i+1) for i in t.vertices) + '\n')
    static = bpy.data.objects.new(stem, mesh)
    scene.collection.objects.link(static)
    records.append({
        'name': name, 'source_object': obj.name, 'file': filename,
        'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
        'vertices': len(vertices), 'triangles': len(mesh.loop_triangles),
        'source_matrix_world': [list(row) for row in transform],
        'bounds_native': [[min(v[i] for v in vertices) for i in range(3)], [max(v[i] for v in vertices) for i in range(3)]],
        'materials': [m.name if m else None for m in mesh.materials],
        'mechanical_pivot': None, 'meters_per_native_unit': None,
        'collision_geometry': None, 'mass_kg': None, 'joint_limits': None,
    })
for obj in originals:
    bpy.data.objects.remove(obj, do_unlink=True)
require(len(list(scene.objects)) == 16, 'Static export did not produce exactly 16 scene objects')
require(len({r['name'] for r in records}) == 16, 'Source mesh names are not unique')
glb = output / 'Xbox_One_S_BatonyRobson_STATIC_VISUAL_UNCALIBRATED.glb'
bpy.ops.export_scene.gltf(filepath=str(glb), export_format='GLB', export_animations=False)
manifest = {
    'source_sha256': digest, 'source': source_reference, 'source_frame': 0,
    'source_record': str(SOURCE_RECORD.relative_to(PROJECT_ROOT)),
    'author': 'BatonyRobson', 'license': 'CC-BY-4.0',
    'source_url': 'https://sketchfab.com/3d-models/xbox-one-s-controllergamepad-animated-a62cf7475b7d4ead9fbf1a86e5a2b6a4',
    'status': 'static_visual_parts_only_not_physics',
    'geometry_operation': 'Evaluated source frame 0 baked to world coordinates, no decimation or scale fit',
    'materials': 'Preserved in assembled GLB; OBJ files contain geometry only',
    'meters_per_native_unit': None, 'objects': records,
    'assembled_glb': glb.name, 'assembled_glb_sha256': hashlib.sha256(glb.read_bytes()).hexdigest(),
    'checks': {'sixteen_unique_parts': True, 'finite_vertices': True},
}
(output / 'inventory.json').write_text(json.dumps(manifest, indent=2))
if destination.exists():
    existing = {p.relative_to(destination) for p in destination.rglob('*') if p.is_file()}
    generated = {p.relative_to(output) for p in output.rglob('*') if p.is_file()}
    require(existing == generated and all(
        (destination / p).read_bytes() == (output / p).read_bytes() for p in generated),
        f'{destination}: existing version has different content; generate a new version')
else:
    output.rename(destination)
staging.cleanup()
print('EXPORT_OK: 16 source-derived visual parts; textures retained in GLB; unknown physics null')
