"""CPU correspondence baking with the R0-validated normal carrier."""
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from .normal_blender import attach_bake_attributes

ROLES = ('base_color', 'metallic_roughness', 'emissive', 'normal', 'specular_intensity')


def bake(ob, images, work_dir, values, settings, scale_mm, *, include_ablation=False):
    """Bake one shell itself from UV_src to UV_new, without spatial transfer.

    ``images`` maps ROLES to Blender Image handles. The source data and other
    parts are not exported or rewritten here. Intermediate arrays stay in the
    caller's work directory; the returned object retains the target UV layer.
    """
    import bpy

    if settings['device'] != 'CPU':
        raise ValueError('The shell-texture recipe supports only its pinned CPU bake device')
    missing = [role for role in ROLES if role not in images]
    if missing:
        raise ValueError(f'Missing source texture roles: {missing}')
    output = Path(work_dir)
    output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    scene = bpy.context.scene
    scene.frame_set(0)
    ob.data = ob.data.copy()
    ob.hide_set(False)
    corners = [normal.vector[:] for normal in ob.data.corner_normals]
    for polygon in ob.data.polygons:
        polygon.use_smooth = True
    ob.data.normals_split_custom_set(corners)
    bpy.context.view_layer.objects.active = ob
    # Input layout is already native triangles. This preserves the exact
    # prototype evaluation/material boundary without changing its diagonal set.
    modifier = ob.modifiers.new('Freeze_bake_triangulation', 'TRIANGULATE')
    modifier.keep_custom_normals = True
    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    evaluated = ob.evaluated_get(graph)
    mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True,
                                          depsgraph=graph)
    ob.modifiers.clear()
    ob.data = mesh
    source_uv, target_uv = settings['source_uv'], settings['target_uv']
    if not all(mesh.uv_layers.get(name) for name in (source_uv, target_uv)):
        raise ValueError('Missing source or target correspondence UV layer')
    mesh.uv_layers.active = mesh.uv_layers[target_uv]
    mesh.uv_layers[target_uv].active_render = True
    normal_metadata = attach_bake_attributes(ob, values, settings, scale_mm)
    (output / 'normal_helper_metadata.json').write_text(json.dumps(normal_metadata, indent=2) + '\n')
    render_material = mesh.materials[0].copy() if mesh.materials else None
    for obj in scene.objects:
        obj.select_set(False)
        if obj.type == 'MESH':
            obj.hide_render = True
    ob.hide_render = False
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    material = bpy.data.materials.new('Shell correspondence bake')
    material.use_nodes = True
    mesh.materials.clear()
    mesh.materials.append(material)
    nodes, links = material.node_tree.nodes, material.node_tree.links
    nodes.clear()
    uv = nodes.new('ShaderNodeUVMap')
    uv.uv_map = source_uv
    texture = nodes.new('ShaderNodeTexImage')
    texture.interpolation = settings['source_filter']
    links.new(uv.outputs['UV'], texture.inputs['Vector'])
    emission = nodes.new('ShaderNodeEmission')
    emission.inputs['Strength'].default_value = 1
    surface_output = nodes.new('ShaderNodeOutputMaterial')
    bake_target = nodes.new('ShaderNodeTexImage')
    nodes.active = bake_target
    detail = nodes.new('ShaderNodeTexImage')
    detail.image = bpy.data.images.load(str(output / 'detail_normal.png'), check_existing=False)
    detail.image.colorspace_settings.name = 'Non-Color'
    detail.interpolation = settings['source_filter']
    links.new(uv.outputs['UV'], detail.inputs['Vector'])

    def vector_math(operation, a=None, b=None, scale=None):
        node = nodes.new('ShaderNodeVectorMath')
        node.operation = operation
        if a is not None:
            links.new(a, node.inputs[0])
        if b is not None:
            links.new(b, node.inputs[1])
        if scale is not None:
            links.new(scale, node.inputs['Scale'])
        return node

    def decode_slope(socket):
        multiply = vector_math('MULTIPLY', socket)
        multiply.inputs[1].default_value = (2, 2, 2)
        decoded = vector_math('ADD', multiply.outputs['Vector'])
        decoded.inputs[1].default_value = (-1, -1, -1)
        components = nodes.new('ShaderNodeSeparateXYZ')
        links.new(decoded.outputs['Vector'], components.inputs[0])
        positive_z = nodes.new('ShaderNodeMath')
        positive_z.operation = 'MAXIMUM'
        positive_z.inputs[1].default_value = 1e-6
        links.new(components.outputs['Z'], positive_z.inputs[0])
        inverse = nodes.new('ShaderNodeMath')
        inverse.operation = 'DIVIDE'
        inverse.inputs[0].default_value = 1
        links.new(positive_z.outputs[0], inverse.inputs[1])
        return vector_math('SCALE', decoded.outputs['Vector'], scale=inverse.outputs[0]).outputs['Vector']

    weight = nodes.new('ShaderNodeAttribute')
    weight.attribute_name = 'BendWeight'
    gradient_mix = nodes.new('ShaderNodeMixRGB')
    gradient_mix.blend_type = 'MIX'
    gradient_mix.use_clamp = False
    links.new(weight.outputs['Fac'], gradient_mix.inputs[0])
    links.new(decode_slope(texture.outputs['Color']), gradient_mix.inputs[1])
    links.new(decode_slope(detail.outputs['Color']), gradient_mix.inputs[2])
    tangent_normal = vector_math('NORMALIZE', gradient_mix.outputs['Color'])
    half = vector_math('SCALE', tangent_normal.outputs['Vector'])
    half.inputs['Scale'].default_value = .5
    encoded = vector_math('ADD', half.outputs['Vector'])
    encoded.inputs[1].default_value = (.5, .5, .5)
    normal_map = nodes.new('ShaderNodeNormalMap')
    normal_map.uv_map = source_uv
    normal_map.space = 'TANGENT'
    normal_map.inputs['Strength'].default_value = 1
    links.new(encoded.outputs['Vector'], normal_map.inputs['Color'])
    geometry = nodes.new('ShaderNodeNewGeometry')
    backface = nodes.new('ShaderNodeMath')
    backface.operation = 'MULTIPLY_ADD'
    backface.inputs[1].default_value = -2
    backface.inputs[2].default_value = 1
    links.new(geometry.outputs['Backfacing'], backface.inputs[0])
    source_world = vector_math('SCALE', normal_map.outputs['Normal'], scale=backface.outputs[0])
    components = nodes.new('ShaderNodeSeparateXYZ')
    links.new(tangent_normal.outputs['Vector'], components.inputs[0])
    terms = []
    for axis, name in (('X', 'SourceFallbackT'), ('Y', 'SourceFallbackB'), ('Z', 'SourceFallbackN')):
        attribute = nodes.new('ShaderNodeAttribute')
        attribute.attribute_name = name
        terms.append(vector_math('SCALE', attribute.outputs['Vector'],
                                 scale=components.outputs[axis]).outputs['Vector'])
    fallback = vector_math('ADD', vector_math('ADD', terms[0], terms[1]).outputs['Vector'], terms[2])
    fallback = vector_math('NORMALIZE', fallback.outputs['Vector'])
    degenerate = nodes.new('ShaderNodeAttribute')
    degenerate.attribute_name = 'SourceUVDegenerate'
    world_mix = nodes.new('ShaderNodeMixRGB')
    world_mix.blend_type = 'MIX'
    world_mix.use_clamp = False
    links.new(degenerate.outputs['Fac'], world_mix.inputs[0])
    links.new(source_world.outputs['Vector'], world_mix.inputs[1])
    links.new(fallback.outputs['Vector'], world_mix.inputs[2])
    carrier = nodes.new('ShaderNodeBsdfDiffuse')
    links.new(world_mix.outputs['Color'], carrier.inputs['Normal'])
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = settings['samples']
    scene.cycles.seed = settings['seed']
    scene.cycles.use_animated_seed = False
    scene.cycles.use_adaptive_sampling = False
    scene.view_settings.view_transform = 'Standard'
    scene.view_settings.look = 'None'
    scene.view_settings.exposure = 0
    scene.view_settings.gamma = 1
    scene.render.dither_intensity = 0
    scene.render.bake.use_selected_to_active = False
    scene.render.bake.use_clear = True
    scene.render.bake.margin = settings['padding_bake_pixels']
    scene.render.bake.margin_type = settings['margin_type']
    scene.render.bake.normal_space = 'TANGENT'
    resolution = settings['resolution']
    hashes = {}

    def connect_surface(socket):
        for link in list(surface_output.inputs['Surface'].links):
            links.remove(link)
        links.new(socket, surface_output.inputs['Surface'])

    def bake_pass(name, kind, colorspace):
        image = bpy.data.images.new('ShellBake_' + name, resolution, resolution,
                                    alpha=True, float_buffer=True)
        image.colorspace_settings.name = colorspace
        bake_target.image = image
        nodes.active = bake_target
        print('SHELL_TEXTURE_BAKE', name, kind, 'CPU', flush=True)
        bpy.ops.object.bake(type=kind, uv_layer=target_uv, normal_space='TANGENT',
                            normal_r='POS_X', normal_g='POS_Y', normal_b='POS_Z')
        array = np.empty(resolution * resolution * 4, np.float32)
        image.pixels.foreach_get(array)
        array = array.reshape(resolution, resolution, 4)
        if not np.isfinite(array).all():
            raise ValueError(f'Non-finite correspondence bake: {name}')
        np.save(output / (name + '.npy'), array)
        hashes[name] = hashlib.sha256(array.data).hexdigest()
        bpy.data.images.remove(image)

    for index, role in enumerate(ROLES):
        image = images[role].copy()
        image.colorspace_settings.name = 'sRGB' if index in (0, 2) else 'Non-Color'
        texture.image = image
        connect_surface(emission.outputs[0])
        for link in list(emission.inputs['Color'].links):
            links.remove(link)
        links.new(texture.outputs['Color'], emission.inputs['Color'])
        if role == 'normal':
            connect_surface(carrier.outputs[0])
            bake_pass(f'image_{index}_rgb', 'NORMAL', 'Non-Color')
        else:
            bake_pass(f'image_{index}_rgb', 'EMIT', 'sRGB' if index in (0, 2) else 'Non-Color')
        connect_surface(emission.outputs[0])
        for link in list(emission.inputs['Color'].links):
            links.remove(link)
        links.new(texture.outputs['Alpha'], emission.inputs['Color'])
        bake_pass(f'image_{index}_alpha', 'EMIT', 'Non-Color')
        bpy.data.images.remove(image)
    if include_ablation:
        texture.image = images['normal']
        for link in list(gradient_mix.inputs[0].links):
            links.remove(link)
        gradient_mix.inputs[0].default_value = 0
        connect_surface(carrier.outputs[0])
        bake_pass('normal_no_highpass', 'NORMAL', 'Non-Color')
    # Generated float-image A is one even in clear pixels and cannot identify
    # actual bake support. A separate emission-only white pass measures support
    # in R under exactly the same UV rasterization and ADJACENT_FACES dilation.
    # This auxiliary mask is never substituted for a material alpha channel.
    connect_surface(emission.outputs[0])
    for link in list(emission.inputs['Color'].links):
        links.remove(link)
    emission.inputs['Color'].default_value = (1, 1, 1, 1)
    emission.inputs['Strength'].default_value = 1
    bake_pass('support', 'EMIT', 'Non-Color')
    mesh.materials.clear()
    if render_material is not None:
        mesh.materials.append(render_material)
        for node in render_material.node_tree.nodes:
            if node.type == 'NORMAL_MAP':
                node.uv_map = target_uv
    mesh.calc_loop_triangles()
    np.savez_compressed(output / 'target_uv.npz', tri_uv=np.array([
        [mesh.uv_layers[target_uv].data[loop].uv[:] for loop in triangle.loops]
        for triangle in mesh.loop_triangles]))
    report = {'device': 'CPU', 'float_payload_hashes': hashes,
              'wall_time_seconds': time.monotonic() - started,
              'settings': settings, 'normal_helper': normal_metadata,
              'support': {
                  'file': 'support.npy', 'component': 'R',
                  'method': 'Auxiliary white EMIT under the material passes\' UV/dilation settings',
                  'purpose': 'Identify complete bake support before derived nearest-value padding',
                  'material_alpha_override': False,
              }}
    (output / 'bake_report.json').write_text(json.dumps(report, indent=2) + '\n')
    return report
