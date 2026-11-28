"""Byte-preserving shell append boundaries, independent of Blender/baking."""
import json
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np
from PIL import Image

from xbox_gamepad_physics.builders.shell_textures.glb import (
    ROLES, acc, extract_images, read, write_retextured,
)


def source_fixture(folder):
    binary = bytearray()
    views, accessors = [], []

    def view(data):
        binary.extend(b'\0' * ((-len(binary)) % 4))
        views.append({'buffer': 0, 'byteOffset': len(binary), 'byteLength': len(data)})
        binary.extend(data)
        return len(views) - 1

    arrays = {'POSITION': np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], '<f4'),
              'NORMAL': np.array([[0, 0, 1]] * 3, '<f4'),
              'TEXCOORD_0': np.array([[0, 0], [1, 0], [0, 1]], '<f4'),
              'TANGENT': np.array([[1, 0, 0, 1]] * 3, '<f4')}
    attributes = {}
    for name, a in arrays.items():
        accessors.append({'bufferView': view(a.tobytes()), 'componentType': 5126,
                          'count': 3, 'type': 'VEC' + str(a.shape[1])})
        attributes[name] = len(accessors) - 1
    accessors.append({'bufferView': view(np.array([0, 1, 2], '<u4').tobytes()),
                      'componentType': 5125, 'count': 3, 'type': 'SCALAR'})
    images, paths = [], {}
    for i, role in enumerate(ROLES):
        path = folder / (role + '.png')
        Image.new('RGBA', (8, 8), (i * 20, 128, 255, 255)).save(path)
        paths[role] = path
        images.append({'bufferView': view(path.read_bytes()), 'mimeType': 'image/png', 'name': role})
    primitive = {'attributes': attributes, 'indices': 4, 'material': 0}
    doc = {'asset': {'version': '2.0'}, 'buffers': [{'byteLength': len(binary)}],
           'bufferViews': views, 'accessors': accessors, 'images': images,
           'textures': [{'source': i, 'sampler': 0} for i in range(5)], 'samplers': [{}],
           'materials': [{'name': 'Original shared material', 'alphaMode': 'BLEND',
                         'pbrMetallicRoughness': {'baseColorTexture': {'index': 0},
                                                   'metallicRoughnessTexture': {'index': 1}},
                         'emissiveTexture': {'index': 2}, 'normalTexture': {'index': 3},
                         'occlusionTexture': {'index': 1},
                         'extensions': {'KHR_materials_specular': {'specularTexture': {'index': 4}}}}],
           'meshes': [{'name': 'Controller Body', 'primitives': [primitive]},
                      {'name': 'Other part', 'primitives': [dict(primitive)]}],
           'nodes': [{'mesh': 0}, {'mesh': 1}], 'scenes': [{'nodes': [0, 1]}], 'scene': 0}
    js = json.dumps(doc, separators=(',', ':')).encode()
    js += b' ' * ((-len(js)) % 4)
    binary.extend(b'\0' * ((-len(binary)) % 4))
    data = (struct.pack('<III', 0x46546C67, 2, 28 + len(js) + len(binary))
            + struct.pack('<II', len(js), 0x4E4F534A) + js
            + struct.pack('<II', len(binary), 0x004E4942) + binary)
    path = folder / 'source.glb'
    path.write_bytes(data)
    return path, arrays, paths


class ShellTextureGlbTests(unittest.TestCase):
    def test_append_keeps_other_part_materials_images_and_original_bytes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, arrays, images = source_fixture(root)
            before, old = read(source)
            arrays['TEXCOORD_0'] = arrays['TEXCOORD_0'] * .5 + .125
            output = root / 'retextured.glb'
            write_retextured(source, output, arrays, np.array([0, 1, 2]), images)
            after, packed = read(output)
            self.assertEqual(packed[:len(old)], old)
            for key in ('materials', 'images', 'textures', 'accessors', 'bufferViews'):
                self.assertEqual(after[key][:len(before[key])], before[key])
            for key in ('nodes', 'scenes', 'samplers'):
                self.assertEqual(after[key], before[key])
            self.assertEqual(after['meshes'][1], before['meshes'][1])
            shell = after['meshes'][0]['primitives'][0]
            np.testing.assert_array_equal(acc(after, packed, shell['attributes']['TEXCOORD_0']), arrays['TEXCOORD_0'])
            self.assertEqual(shell['material'], len(before['materials']))
            self.assertNotEqual(shell['material'], after['meshes'][1]['primitives'][0]['material'])
            first = output.read_bytes()
            write_retextured(source, output, arrays, np.array([0, 1, 2]), images)
            self.assertEqual(output.read_bytes(), first)

    def test_extract_preserves_png_bytes_by_role(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, _, original = source_fixture(root)
            extracted = extract_images(source, root / 'extracted')
            self.assertEqual(set(extracted), set(ROLES))
            for role in ROLES:
                self.assertEqual(extracted[role].read_bytes(), original[role].read_bytes())


if __name__ == '__main__':
    unittest.main()
