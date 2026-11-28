"""Pinned Blender subprocess phases for shell-only correspondence textures."""
from pathlib import Path
import json
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))


def _configuration(path):
    config = json.loads(Path(path).read_text())
    document = json.loads((Path(config['correction_data']) / 'parameters.json').read_text())
    values = {name: row['value'] for name, row in document['parameters'].items()}
    return config, values


def prepare(config, values, reader):
    import bpy
    import numpy as np
    from mathutils import Vector
    from . import layout, normal
    from .glb import body_primitive
    acc, read = reader.acc, reader.read

    work, settings = Path(config['work_dir']), config['parameters']
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=config['corrected_glb'], disable_bone_shape=True)
    scene = bpy.context.scene
    scene.frame_set(settings['frame'])
    bpy.context.view_layer.update()
    parts = [obj for obj in scene.objects if obj.type == 'MESH']
    matches = [obj for obj in parts if obj.name.startswith('Controller Body')]
    if len(matches) != 1:
        raise ValueError('expected one imported Controller Body')
    graph = bpy.context.evaluated_depsgraph_get()
    xs = [(obj.evaluated_get(graph).matrix_world @ Vector(point)).x
          for obj in parts for point in obj.evaluated_get(graph).bound_box]
    width = values.get('CONTROLLER_WIDTH_MM')
    if width is None or not xs or max(xs) <= min(xs):
        raise ValueError('missing correction width or invalid all-part width')
    scale = round(width / (max(xs) - min(xs)), settings['layout']['model_scale_round_decimals'])
    evaluated = matches[0].evaluated_get(graph)
    mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=graph)
    source = bpy.data.objects.new('Shell_texture_source', mesh)
    scene.collection.objects.link(source)
    source.matrix_world = evaluated.matrix_world.copy()
    mesh.calc_loop_triangles()
    loops = np.array([triangle.loops[:] for triangle in mesh.loop_triangles])
    loop_vertex = np.array([loop.vertex_index for loop in mesh.loops])
    source_indices = loop_vertex[loops]
    document, binary = read(config['corrected_glb'])
    _, primitive = body_primitive(document)
    original_indices = acc(document, binary, primitive['indices']).reshape(-1, 3)
    positions = np.array([vertex.co[:] for vertex in mesh.vertices], np.float32)
    original_positions = acc(document, binary, primitive['attributes']['POSITION'])
    converted = positions[:, [0, 2, 1]].copy()
    converted[:, 2] *= -1
    if not np.array_equal(source_indices, original_indices) or not np.array_equal(converted, original_positions):
        raise ValueError('Blender import/evaluation changed source corner order or positions; input cannot be transplanted losslessly')
    source_uv = np.array([item.uv[:] for item in mesh.uv_layers.active.data])
    original_uv = acc(document, binary, primitive['attributes']['TEXCOORD_0'])
    expected_uv = original_uv[source_indices].copy()
    expected_uv[:, :, 1] = 1 - expected_uv[:, :, 1]
    if not np.array_equal(source_uv[loops], expected_uv):
        raise ValueError('Blender import changed input source-UV correspondence')
    np.savez_compressed(work / 'source_corners.npz', indices=source_indices,
                        positions=positions, uv=source_uv[loops],
                        material=np.array([mesh.polygons[t.polygon_index].material_index
                                           for t in mesh.loop_triangles]),
                        normal=np.array([item.vector[:] for item in mesh.corner_normals])[loops])
    normal.extract_source(source, work / 'bake', scale, uv_layer=mesh.uv_layers.active.name)
    (work / 'input.json').write_text(json.dumps({
        'scale_mm_per_native_unit': scale, 'vertices': len(mesh.vertices),
        'native_triangles': len(loops), 'material_index': primitive['material'],
        'source_corner_order_and_position_exact': True,
        'source_uv_correspondence_exact': True}, indent=2) + '\n')
    layout.prepare_blender(source, work / 'layout', scale, settings['layout'])


def bake_phase(config, values, reader):
    import bpy
    import numpy as np
    from . import layout
    from .bake import bake

    work, settings = Path(config['work_dir']), config['parameters']
    bpy.ops.wm.open_mainfile(filepath=str(work / 'layout/unpacked.blend'))
    obj = layout.apply_blender(bpy.data.objects['Corr_V2'], work / 'layout', settings['layout'])
    metadata = json.loads((work / 'input.json').read_text())
    mesh = obj.data
    mesh.calc_loop_triangles()
    loops = np.array([t.loops[:] for t in mesh.loop_triangles])
    lpv = np.array([loop.vertex_index for loop in mesh.loops])
    with np.load(work / 'source_corners.npz') as source:
        current_positions = np.array([v.co[:] for v in mesh.vertices], np.float32)[lpv[loops]]
        current_uv = np.array([item.uv[:] for item in mesh.uv_layers['UV_src'].data])[loops]
        source_positions = source['positions'][source['indices']]
        if not np.array_equal(current_positions, source_positions) or not np.array_equal(current_uv, source['uv']):
            raise ValueError('layout changed input native triangle positions or source UVs')
        if not np.array_equal(np.array([p.material_index for p in mesh.polygons]), source['material']):
            raise ValueError('layout changed input per-corner material')
    images = {role: bpy.data.images.load(path, check_existing=False)
              for role, path in config['source_images'].items()}
    bake(obj, images, work / 'bake', values, settings, metadata['scale_mm_per_native_unit'])
    # Preserve original POS/NORMAL/other attribute bytes by indexing the input.
    # Only the fresh UV and tangent are transported out of Blender.
    mesh = obj.data
    mesh.calc_tangents(uvmap='UV_new')
    uv = np.array([item.uv[:] for item in mesh.uv_layers['UV_new'].data], np.float32)
    tangent = np.array([loop.tangent[:] for loop in mesh.loops], np.float32)
    tangent = tangent[:, [0, 2, 1]].copy()
    tangent[:, 2] *= -1
    signs = np.array([loop.bitangent_sign for loop in mesh.loops], np.float32)
    uv[:, 1] = 1 - uv[:, 1]
    np.savez_compressed(work / 'shell_corner_attributes.npz', uv=uv,
                        tangent=np.c_[tangent, signs].astype(np.float32))
    bpy.ops.wm.save_as_mainfile(filepath=str(work / 'baked.blend'))


def main():
    import importlib.util
    phase, path, reader_path = sys.argv[sys.argv.index('--') + 1:]
    spec = importlib.util.spec_from_file_location('shell_texture_glb_reader', reader_path)
    reader = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(reader)
    config, values = _configuration(path)
    {'prepare': prepare, 'bake': bake_phase}[phase](config, values, reader)


if __name__ == '__main__':
    # --python does not establish relative-import package context.
    __package__ = 'xbox_gamepad_physics.builders.shell_textures'
    main()
