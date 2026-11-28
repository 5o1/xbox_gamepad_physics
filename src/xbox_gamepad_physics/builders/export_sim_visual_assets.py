"""Export reviewed visual meshbase groups and original PBR maps for simulators.

No mesh reduction, UV edits, rescaling or physical parameter creation.
The scalar maps separate glTF G=roughness and B=metallic for SAPIEN's R-channel inputs.
"""
import argparse
import copy
import hashlib
import io
import json
from pathlib import Path
import struct

from PIL import Image

from .build_kinematics import build as build_kinematics
from ..asset_versions import resolve_asset, selected_source

from .paths import DATA_ROOT, ROOT
from .usage import document_outputs


def read_glb(path):
    data=path.read_bytes()
    magic,version,size=struct.unpack_from('<III',data)
    assert magic==0x46546C67 and version==2 and size==len(data)
    length,kind=struct.unpack_from('<II',data,12)
    assert kind==0x4E4F534A
    document=json.loads(data[20:20+length])
    binary_length,binary_kind=struct.unpack_from('<II',data,20+length)
    assert binary_kind==0x004E4942
    return document,data[28+length:28+length+binary_length]


DEFAULT_OUTPUT = ROOT/'build/standalone/common/xbox_one_s/visual'


def _material_texture_sets(authored, binary, materials, output):
    """Preserve each authored image and deduplicate source/derived bytes globally."""
    payload_files = {}
    exported = []
    source_files_all = set()

    def store(payload, suffix='.png'):
        if payload in payload_files:
            return payload_files[payload]
        digest = hashlib.sha256(payload).hexdigest()
        relative = 'textures/' + digest + suffix
        (output / relative).write_bytes(payload)
        payload_files[payload] = relative
        with Image.open(io.BytesIO(payload)) as image:
            size = list(image.size)
        exported.append({'file': relative, 'sha256': digest, 'size': size})
        return relative

    def source_image(texture_index):
        texture = authored['textures'][texture_index]
        image_index = texture['source']
        image = authored['images'][image_index]
        if 'bufferView' not in image:
            raise ValueError('material-aware source GLB requires embedded images')
        view = authored['bufferViews'][image['bufferView']]
        start = view.get('byteOffset', 0)
        payload = binary[start:start + view['byteLength']]
        suffix = { 'image/png': '.png', 'image/jpeg': '.jpg' }.get(image.get('mimeType'))
        if suffix is None:
            raise ValueError(f"unsupported source image type: {image.get('mimeType')}")
        relative = store(payload, suffix)
        source_files_all.add(relative)
        return relative, texture

    def channel(relative, name):
        with Image.open(output / relative) as image:
            result = image.convert('RGBA').getchannel(name)
            stream = io.BytesIO()
            result.save(stream, format='PNG')
        return store(stream.getvalue())

    by_name = {}
    for index, material in enumerate(authored['materials']):
        by_name.setdefault(material.get('name'), []).append((index, material))
    sets = {}
    for index, reviewed in enumerate(materials['material_descriptions']):
        name = reviewed['authored_material'].get('name')
        matches = by_name.get(name, ())
        if len(matches) != 1:
            raise ValueError(f'material {name!r} must identify exactly one authored material')
        source_index, source = matches[0]
        pbr = source.get('pbrMetallicRoughness', {})
        extensions = source.get('extensions', {})
        specular = extensions.get('KHR_materials_specular', {})
        slots = (
            ('baseColor', pbr.get('baseColorTexture'), 'RGBA', 'srgb_rgb_linear_alpha'),
            ('metallicRoughness', pbr.get('metallicRoughnessTexture'), 'G=roughness,B=metallic', 'linear'),
            ('emissive', source.get('emissiveTexture'), 'RGB', 'srgb'),
            ('normal', source.get('normalTexture'), 'RGB tangent-space normal', 'linear'),
            ('occlusion', source.get('occlusionTexture'), 'R', 'linear'),
            ('specular', specular.get('specularTexture'), 'A', 'linear'),
            ('specularColor', specular.get('specularColorTexture'), 'RGB', 'srgb'),
        )
        roles = {}
        source_files = []
        for role, slot, channels, color in slots:
            if slot is None:
                continue
            relative, texture = source_image(slot['index'])
            sampler = authored.get('samplers', [])
            roles[role] = {'resource': relative, 'channels': channels, 'color_space': color,
                           'texture': slot['index'], 'uv_set': slot.get('texCoord', 0),
                           'sampler': copy.deepcopy(sampler[texture['sampler']]) if 'sampler' in texture else {},
                           'transform': copy.deepcopy(slot.get('extensions', {}).get('KHR_texture_transform', {}))}
            record = next(item for item in exported if item['file'] == relative)
            if record not in source_files:
                source_files.append(record)
        native_textures = {}
        for role, native in (('baseColor', 'base_color_texture'), ('emissive', 'emission_texture'),
                             ('normal', 'normal_texture')):
            if role in roles:
                native_textures[native] = roles[role]['resource']
        if 'metallicRoughness' in roles:
            native_textures['roughness_texture'] = channel(roles['metallicRoughness']['resource'], 'G')
            native_textures['metallic_texture'] = channel(roles['metallicRoughness']['resource'], 'B')
        if 'occlusion' in roles:
            channel(roles['occlusion']['resource'], 'R')
        if 'specular' in roles:
            channel(roles['specular']['resource'], 'A')
        base = pbr.get('baseColorFactor', [1, 1, 1, 1])
        emission = source.get('emissiveFactor', [0, 0, 0])
        strength = extensions.get('KHR_materials_emissive_strength', {}).get('emissiveStrength', 1)
        sets[f'material_{index}'] = {
            'source_index': source_index, 'source_material': source, 'source_textures': source_files,
            'texture_roles': roles, 'constant_opacity': reviewed['constant_opacity'],
            'reviewed_material': reviewed,
            'sapien_material': {
                'base_color': base, 'emission': [*emission, strength],
                'roughness': pbr.get('roughnessFactor', 1), 'metallic': pbr.get('metallicFactor', 1),
                'specular': .5, 'ior': extensions.get('KHR_materials_ior', {}).get('ior', 1.5),
                'textures': native_textures,
                'limitations': [
                    'Authored specular images are preserved; the native SAPIEN scalar specular slot does not express spatial variation.',
                    'Authored occlusion images are preserved; the native SAPIEN material has no AO texture slot.'],
            },
        }
    return sets, [row for row in exported if row['file'] in source_files_all]


def build(output: Path = DEFAULT_OUTPUT, *, kinematics: Path | None = None, inputs: Path = ROOT):
    assets=inputs/'assets/xbox_one_s'
    sources=list(selected_source(assets).glob('*.glb'))
    if len(sources)!=1:
        raise ValueError('selected source version must contain exactly one GLB')
    source=sources[0]
    static_directory=resolve_asset(assets, 'static_visual')
    inventory=json.loads((static_directory/'inventory.json').read_text())
    static=static_directory/inventory['assembled_glb']
    meshbase=resolve_asset(assets, 'visual_meshbase')
    materials=json.loads((meshbase/'materials.json').read_text())
    inventory_by_stem={Path(item['file']).stem:item for item in inventory['objects']}
    profile=json.loads(kinematics.read_text()) if kinematics is not None else build_kinematics(inputs=inputs)[1]
    source_sha256=hashlib.sha256(source.read_bytes()).hexdigest()
    static_sha256=hashlib.sha256(static.read_bytes()).hexdigest()
    authored,authored_bin=read_glb(source)
    geometry,geometry_bin=read_glb(meshbase/'visual_meshbase.glb')
    output.mkdir(parents=True,exist_ok=True)
    textures=output/'textures';textures.mkdir(exist_ok=True)
    multiple_materials = 'material_descriptions' in materials
    material=authored['materials'][0]
    names=['base_color','metallic_roughness','emissive','normal','specular_intensity']
    texture_files=[]
    for index,image in enumerate(authored['images'] if not multiple_materials else []):
        view=authored['bufferViews'][image['bufferView']]
        start=view.get('byteOffset',0)
        data=authored_bin[start:start+view['byteLength']]
        filename=f'textures/{names[index]}.png'
        (output/filename).write_bytes(data)
        im=Image.open(io.BytesIO(data))
        assert im.size==(2048,2048)
        texture_files.append({'file':filename,'sha256':hashlib.sha256(data).hexdigest(),'size':list(im.size)})
    if multiple_materials:
        material_sets, texture_files = _material_texture_sets(authored, authored_bin, materials, output)
    else:
        combined=Image.open(output/'textures/metallic_roughness.png')
        for name,channel in [('roughness','G'),('metallic','B'),('occlusion','R')]:
            combined.getchannel(channel).save(textures/f'{name}.png')
        specular_alpha=Image.open(textures/'specular_intensity.png').convert('RGBA').getchannel('A')
        specular_alpha.save(textures/'specular_factor.png')
    indices=set()
    for mesh in geometry['meshes']:
        for primitive in mesh['primitives']:
            indices.update(primitive['attributes'].values());indices.add(primitive['indices'])
            assert {'POSITION','NORMAL','TEXCOORD_0'}<=primitive['attributes'].keys()
            assert primitive.get('mode',4)==4
    buffer_indices={geometry['accessors'][index]['bufferView'] for index in indices}
    packed=bytearray();views={}
    for index in sorted(buffer_indices):
        old=geometry['bufferViews'][index]
        while len(packed)%4:packed.append(0)
        offset=len(packed);start=old.get('byteOffset',0)
        packed.extend(geometry_bin[start:start+old['byteLength']])
        views[index]={**old,'buffer':0,'byteOffset':offset}
    (output/'meshes.bin').write_bytes(packed)
    view_order=sorted(views)
    view_map={old:index for index,old in enumerate(view_order)}
    accessor_order=sorted(indices)
    accessor_map={old:index for index,old in enumerate(accessor_order)}
    accessors=[copy.deepcopy(geometry['accessors'][index]) for index in accessor_order]
    for accessor in accessors:
        assert 'sparse' not in accessor
        accessor['bufferView']=view_map[accessor['bufferView']]
    parts=[]
    for node in geometry['nodes']:
        if 'mesh' not in node:continue
        assert not any(key in node for key in ('matrix','translation','rotation','scale'))
        mesh=copy.deepcopy(geometry['meshes'][node['mesh']])
        groups=[]
        for primitive in mesh['primitives']:
            material_index = primitive.pop('material')
            alpha_mode=geometry['materials'][material_index]['alphaMode']
            source_material = materials['material_sources'][material_index] if multiple_materials else None
            opacity = material_sets[f'material_{source_material}']['constant_opacity'] if multiple_materials else materials['constant_opacity']
            groups.append({'alpha_mode':alpha_mode,
                           'constant_opacity':opacity['value'] if alpha_mode=='BLEND' else 1,
                           'triangles':geometry['accessors'][primitive['indices']]['count']//3})
            if multiple_materials:
                groups[-1].update(material=f'material_{source_material}_{alpha_mode}',
                                  material_set=f'material_{source_material}')
            primitive['attributes']={name:accessor_map[index] for name,index in primitive['attributes'].items()}
            primitive['indices']=accessor_map[primitive['indices']]
        document={
            'asset':{'version':'2.0','generator':'Xbox One S simulator visual export'},
            'buffers':[{'uri':'meshes.bin','byteLength':len(packed)}],
            'bufferViews':[views[index] for index in view_order],
            'accessors':accessors,
            'meshes':[mesh],'nodes':[{'mesh':0,'name':node['name']}],
            'scenes':[{'nodes':[0]}],'scene':0,
        }
        filename=node['name']+'.gltf'
        source_record=inventory_by_stem[node['name']]
        (output/filename).write_text(json.dumps(document,separators=(',',':'))+'\n')
        group_names = set()
        for group_index,(primitive,group) in enumerate(zip(mesh['primitives'],groups)):
            suffix = group['material'] if multiple_materials else group['alpha_mode']
            group_file=node['name']+'_'+suffix+'.gltf'
            if group_file in group_names:
                group_file=node['name']+'_'+suffix+f'_{group_index}'+'.gltf'
            group_names.add(group_file)
            grouped=copy.deepcopy(document)
            grouped['meshes'][0]['primitives']=[primitive]
            (output/group_file).write_text(json.dumps(grouped,separators=(',',':'))+'\n')
            group['file']=group_file
        primitive=mesh['primitives'][0]
        parts.append({'name':node['name'],'file':filename,
                      'source_name':source_record['name'],
                      'source_object':source_record['source_object'],
                      'source_matrix_world':source_record['source_matrix_world'],
                      'vertices':accessors[primitive['attributes']['POSITION']]['count'],
                      'triangles':sum(group['triangles'] for group in groups),
                      'groups':groups})
    assert len(parts)==16
    manifest={
        'asset_id':'xbox_one_s','stage':'visual',
        'source_sha256':source_sha256,
        'geometry_sha256':static_sha256,
        'geometry_source':'assets/xbox_one_s/visual_meshbase/visual_meshbase.glb',
        'geometry_sha256_scope':'STATIC_VISUAL ancestor before the reviewed face-group split',
        'opacity_source':'assets/xbox_one_s/visual_meshbase/materials.json#constant_opacity',
        'constant_opacity':materials['constant_opacity'],
        'coordinate_frame':'gltf_y_up','meters_per_native_unit':profile['visual']['meters_per_native_unit'],
        'blender_source_to_simulation_rotation_x_rad':profile['visual']['gltf_to_viewer_rotation_x_rad'],
        'scale_status':'existing width-fit visual estimate; not measured local geometry',
        'parts':parts,'source_material':material,'source_textures':texture_files,
        'sapien_material':{
            'base_color':[1,1,1,1],'emission':[1,1,1,10],'roughness':1,'metallic':1,
            'specular':.5,'ior':1.5,
            'textures':{'base_color_texture':'textures/base_color.png','emission_texture':'textures/emissive.png',
                        'normal_texture':'textures/normal.png','roughness_texture':'textures/roughness.png',
                        'metallic_texture':'textures/metallic.png'},
            'limitations':['Authored specular-alpha texture is preserved. SAPIEN has a scalar specular slot only; 0.5 represents dielectric F0=0.04, and spatial variation needs visual review.',
                           'Authored occlusion texture is preserved but this SAPIEN material API has no AO texture slot.'],
            'authored_specular_alpha_range':list(specular_alpha.getextrema()) if not multiple_materials else None,
        },
        'license':'CC-BY-4.0','author':'BatonyRobson',
        'source_url':'https://sketchfab.com/3d-models/xbox-one-s-controllergamepad-animated-a62cf7475b7d4ead9fbf1a86e5a2b6a4',
        'changes':'Reviewed visual_meshbase face groups copied with geometry/UV/normals unchanged. Original material/images retained. Scalar channels separated without changing their values. BLEND constant opacity routes the SAPIEN pass; source texture alpha is preserved.',
    }
    if multiple_materials:
        manifest['material_sets'] = material_sets
        manifest['source_materials'] = authored['materials']
        # Legacy top-level fields remain a source-0 convenience view only. Native
        # multi-material consumers use each group's explicit material set.
        manifest['sapien_material'] = material_sets['material_0']['sapien_material']
        manifest['source_material'] = material_sets['material_0']['source_material']
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    document_outputs(output)
    from xbox_gamepad_physics.backends.common.appearance import write_appearance
    write_appearance(output, materials=materials)
    print(json.dumps({'parts':len(parts),'textures':len(texture_files),'mesh_bytes':len(packed),'output':str(output)}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=DEFAULT_OUTPUT)
    args=parser.parse_args()
    build(args.output)


if __name__=='__main__':main()
