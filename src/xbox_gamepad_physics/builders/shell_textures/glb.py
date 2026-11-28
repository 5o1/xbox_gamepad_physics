"""Append shell-only buffers/materials while preserving corrected author data."""
from __future__ import annotations

import copy
import json
from pathlib import Path
import struct

from ..shell_correction.glb import acc, read

ROLES = ('base_color', 'metallic_roughness', 'emissive', 'normal', 'specular_intensity')


def body_primitive(document):
    matches = [(i, mesh) for i, mesh in enumerate(document.get('meshes', ()))
               if mesh.get('name', '').startswith('Controller Body')]
    if len(matches) != 1 or len(matches[0][1].get('primitives', ())) != 1:
        raise ValueError('expected one Controller Body mesh with one primitive')
    index, mesh = matches[0]
    return index, mesh['primitives'][0]


def role_textures(material):
    pbr = material.get('pbrMetallicRoughness', {})
    specular = material.get('extensions', {}).get('KHR_materials_specular', {})
    references = {
        'base_color': pbr.get('baseColorTexture'),
        'metallic_roughness': pbr.get('metallicRoughnessTexture'),
        'emissive': material.get('emissiveTexture'),
        'normal': material.get('normalTexture'),
        'specular_intensity': specular.get('specularTexture') or specular.get('specularColorTexture'),
    }
    missing = [name for name, value in references.items() if value is None]
    if missing:
        raise ValueError('missing shell source texture roles: ' + ', '.join(missing))
    return {name: reference['index'] for name, reference in references.items()}


def image_bytes(document, binary, index):
    image = document['images'][index]
    if 'bufferView' not in image:
        raise ValueError('shell-texture source images must be embedded in the corrected GLB')
    view = document['bufferViews'][image['bufferView']]
    start = view.get('byteOffset', 0)
    return bytes(binary[start:start + view['byteLength']])


def extract_images(source, destination):
    """Copy embedded source image bytes without a color or format conversion."""
    document, binary = read(source)
    _, primitive = body_primitive(document)
    mapping = role_textures(document['materials'][primitive['material']])
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    result = {}
    for role, texture_index in mapping.items():
        texture = document['textures'][texture_index]
        image = document['images'][texture['source']]
        suffix = {'image/png': '.png', 'image/jpeg': '.jpg'}.get(image.get('mimeType'))
        if suffix is None:
            raise ValueError(f'unsupported embedded source image MIME: {image.get("mimeType")}')
        path = destination / (role + suffix)
        path.write_bytes(image_bytes(document, binary, texture['source']))
        result[role] = path
    return result


def write_retextured(source, output, attributes, indices, textures,
                     material_name='Xbox_One_S_rebaked_shell'):
    """Append a new shell primitive and atlas; never re-export the other parts.

    The original BIN is a literal prefix of the result. Original accessor,
    buffer-view, material, image, texture, node and animation records are retained.
    UV-induced shell vertex splits are supplied by the Blender stage.
    """
    import numpy as np

    original, old_binary = read(source)
    document, binary = copy.deepcopy(original), bytearray(old_binary)
    mesh_index, primitive = body_primitive(document)
    material = copy.deepcopy(document['materials'][primitive['material']])
    source_mapping = role_textures(material)
    source_attributes = primitive['attributes']
    if set(attributes) != set(source_attributes):
        raise ValueError('retextured shell attributes must preserve the corrected attribute set')
    if set(textures) != set(ROLES):
        raise ValueError('expected the five re-baked shell texture roles')

    def append_view(data, **metadata):
        binary.extend(b'\0' * ((-len(binary)) % 4))
        offset = len(binary)
        binary.extend(data)
        document['bufferViews'].append(dict(buffer=0, byteOffset=offset,
                                          byteLength=len(data), **metadata))
        return len(document['bufferViews']) - 1

    def append_array(name, array, *, index=False):
        array = np.ascontiguousarray(array, dtype='<u4' if index else '<f4')
        if index:
            array = array.reshape(-1, 1)
        if array.ndim != 2 or array.shape[1] not in (1, 2, 3, 4):
            raise ValueError(f'unsupported {name} accessor shape {array.shape}')
        view = append_view(array.tobytes(), target=34963 if index else 34962,
                           name='retextured_shell_' + name.lower())
        record = dict(bufferView=view, componentType=5125 if index else 5126,
                      count=len(array), type={1: 'SCALAR', 2: 'VEC2', 3: 'VEC3', 4: 'VEC4'}[array.shape[1]])
        if name == 'POSITION':
            record.update(min=array.min(0).astype(float).tolist(),
                          max=array.max(0).astype(float).tolist())
        document['accessors'].append(record)
        return len(document['accessors']) - 1

    new_textures, rows = {}, []
    import hashlib
    for role in ROLES:
        data = Path(textures[role]).read_bytes()
        view = append_view(data, name='retextured_shell_' + role)
        document['images'].append(dict(bufferView=view, mimeType='image/png', name='shell_' + role))
        image_index = len(document['images']) - 1
        texture = copy.deepcopy(document['textures'][source_mapping[role]])
        texture['source'] = image_index
        document['textures'].append(texture)
        new_textures[source_mapping[role]] = len(document['textures']) - 1
        rows.append(dict(role=role, file=Path(textures[role]).name,
                         image_index=image_index, sha256=hashlib.sha256(data).hexdigest()))

    def replace_references(value):
        if isinstance(value, dict):
            for key, item in value.items():
                if key.endswith('Texture') and isinstance(item, dict) and 'index' in item:
                    old = item['index']
                    if old not in new_textures:
                        raise ValueError(f'unsupported shell material texture reference: {key}')
                    item['index'] = new_textures[old]
                    # Only target UV_new is supplied as UV0 by the stage.
                    item.pop('texCoord', None)
                else:
                    replace_references(item)
        elif isinstance(value, list):
            for item in value:
                replace_references(item)
    replace_references(material)
    material['name'] = material_name
    document['materials'].append(material)
    primitive['material'] = len(document['materials']) - 1
    primitive['attributes'] = {name: append_array(name, attributes[name]) for name in source_attributes}
    primitive['indices'] = append_array('indices', indices, index=True)
    binary.extend(b'\0' * ((-len(binary)) % 4))
    document['buffers'][0]['byteLength'] = len(binary)
    raw_json = json.dumps(document, separators=(',', ':'), ensure_ascii=True).encode()
    raw_json += b' ' * ((-len(raw_json)) % 4)
    data = (struct.pack('<III', 0x46546C67, 2, 28 + len(raw_json) + len(binary))
            + struct.pack('<II', len(raw_json), 0x4E4F534A) + raw_json
            + struct.pack('<II', len(binary), 0x004E4942) + binary)
    Path(output).write_bytes(data)
    return rows
