"""Material-aware visual meshbase invariants; execute on the CPU node."""
from __future__ import annotations

import importlib.util
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest

from tests.infrastructure.checkout import ROOT, require_checkout

require_checkout('scripts/build_visual_meshbase.py')
MISSING = [name for name in ('numpy', 'PIL') if importlib.util.find_spec(name) is None]


def generator():
    spec = importlib.util.spec_from_file_location('material_meshbase_generator', ROOT / 'scripts/build_visual_meshbase.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipIf(bool(MISSING), 'visual meshbase needs: ' + ', '.join(MISSING))
class MaterialMeshbaseTest(unittest.TestCase):
    def fixture(self, root, *, multiple):
        import numpy as np
        from PIL import Image
        packed, views, accessors = bytearray(), [], []

        def add(data, kind, width):
            packed.extend(b'\0' * ((-len(packed)) % 4))
            index = len(views)
            views.append({'buffer': 0, 'byteOffset': len(packed), 'byteLength': len(data)})
            packed.extend(data)
            accessors.append({'bufferView': index, 'componentType': kind,
                              'count': len(data) // (4 * width), 'type': {1: 'SCALAR', 2: 'VEC2', 3: 'VEC3'}[width]})
            return len(accessors) - 1

        position = add(np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype='<f4').tobytes(), 5126, 3)
        normal = add(np.array([[0, 0, 1]] * 3, dtype='<f4').tobytes(), 5126, 3)
        uv = add(np.array([[.1, .1], [.2, .1], [.1, .2]], dtype='<f4').tobytes(), 5126, 2)
        many = add(np.tile(np.array([0, 1, 2], dtype='<u4'), 256).tobytes(), 5125, 1)
        one = add(np.array([0, 1, 2], dtype='<u4').tobytes(), 5125, 1)
        images, source_images = [], []
        for color in ([(50, 60, 70, 64), (80, 90, 100, 255)] if multiple else [(50, 60, 70, 64)]):
            image = Image.new('RGBA', (8, 8), color)
            stream = io.BytesIO()
            image.save(stream, format='PNG')
            data = stream.getvalue()
            source_images.append(data)
            index = len(views)
            views.append({'buffer': 0, 'byteOffset': len(packed), 'byteLength': len(data)})
            packed.extend(data)
            images.append({'bufferView': index, 'mimeType': 'image/png'})
        materials = []
        for index in range(len(images)):
            slot = {'index': index}
            materials.append({'name': 'source_' + str(index), 'alphaMode': 'BLEND',
                              'pbrMetallicRoughness': {'baseColorTexture': slot, 'metallicRoughnessTexture': slot},
                              'normalTexture': slot, 'occlusionTexture': slot, 'emissiveTexture': slot,
                              'extensions': {'KHR_materials_specular': {'specularTexture': slot},
                                             'KHR_materials_emissive_strength': {'emissiveStrength': 10}}})
        attributes = {'POSITION': position, 'NORMAL': normal, 'TEXCOORD_0': uv}
        meshes = [{'name': 'control', 'primitives': [{'attributes': attributes, 'indices': many, 'material': 0}]}]
        objects = [{'file': 'control.obj', 'triangles': 256}]
        if multiple:
            meshes.append({'name': 'shell', 'primitives': [
                {'attributes': attributes, 'indices': one, 'material': 1},
                {'attributes': attributes, 'indices': one, 'material': 0}]})
            objects.append({'file': 'shell.obj', 'triangles': 2})
        document = {'asset': {'version': '2.0'}, 'buffers': [{'byteLength': len(packed)}],
                    'bufferViews': views, 'accessors': accessors, 'images': images,
                    'textures': [{'source': i, 'sampler': 0} for i in range(len(images))],
                    'samplers': [{'wrapS': 10497, 'wrapT': 10497}], 'materials': materials,
                    'meshes': meshes, 'nodes': [{'mesh': i, 'name': m['name']} for i, m in enumerate(meshes)],
                    'scenes': [{'nodes': list(range(len(meshes)))}], 'scene': 0}
        inventory = {'objects': objects, 'assembled_glb': 'fixture.glb', 'author': 'fixture author',
                     'license': 'CC-BY-4.0', 'source_url': 'https://example.invalid/fixture'}
        root.mkdir()
        (root / 'inventory.json').write_text(json.dumps(inventory))
        js = json.dumps(document, separators=(',', ':')).encode()
        js += b' ' * ((-len(js)) % 4)
        packed.extend(b'\0' * ((-len(packed)) % 4))
        payload = struct.pack('<III', 0x46546C67, 2, 28 + len(js) + len(packed))
        payload += struct.pack('<II', len(js), 0x4E4F534A) + js
        payload += struct.pack('<II', len(packed), 0x004E4942) + packed
        (root / 'fixture.glb').write_bytes(payload)
        return root / 'fixture.glb', source_images

    def test_multiple_materials_keep_images_roles_and_every_source_primitive(self):
        module = generator()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, images = self.fixture(root / 'input', multiple=True)
            manifest = module.build(root / 'output', source=source)
            document, binary = module.read_glb(root / 'output/visual_meshbase.glb')
            material = json.loads((root / 'output/materials.json').read_text())
            self.assertEqual(material['material_sources'], [0, 0, 1, 1])
            self.assertEqual(manifest['material_sources'], [0, 0, 1, 1])
            self.assertEqual([m['name'] for m in document['materials']],
                             ['material_0_OPAQUE', 'material_0_BLEND', 'material_1_OPAQUE', 'material_1_BLEND'])
            self.assertEqual([p['material'] for p in document['meshes'][0]['primitives']], [1])
            self.assertEqual([p['material'] for p in document['meshes'][1]['primitives']], [2, 1])
            for index, expected in enumerate(images):
                self.assertEqual(module.image_bytes(document, binary, index), expected)
            self.assertEqual(material['material_descriptions'][0]['texture_roles']['baseColor']['texture'], 0)
            self.assertEqual(material['material_descriptions'][1]['texture_roles']['baseColor']['texture'], 1)
            self.assertEqual(material['material_descriptions'][0]['constant_opacity']['value'], 64 / 255)
            self.assertIsNone(material['material_descriptions'][1]['constant_opacity']['value'])
            self.assertTrue(material['material_descriptions'][1]['constant_opacity']['missing_reason'])
            self.assertEqual(manifest['statistics']['triangles'], 258)
            self.assertTrue(manifest['checks']['k1']['passed'])
            self.assertTrue(manifest['seam_gate']['passed'])

    def test_single_material_retains_legacy_bytes_and_metadata_shape(self):
        module = generator()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, _ = self.fixture(root / 'input', multiple=False)
            document, binary = module.read_glb(source)
            inventory = json.loads((source.parent / 'inventory.json').read_text())
            partitions, _, coverage = module.classify(document, binary, inventory)
            expected, packed = module.split(document, binary, partitions)
            expected_material = module.material_description(document, expected, coverage)
            js = json.dumps(expected, separators=(',', ':')).encode()
            js += b' ' * ((-len(js)) % 4)
            packed.extend(b'\0' * ((-len(packed)) % 4))
            expected_glb = struct.pack('<III', 0x46546C67, 2, 28 + len(js) + len(packed))
            expected_glb += struct.pack('<II', len(js), 0x4E4F534A) + js
            expected_glb += struct.pack('<II', len(packed), 0x004E4942) + packed
            manifest = module.build(root / 'output', source=source)
            self.assertEqual((root / 'output/visual_meshbase.glb').read_bytes(), expected_glb)
            self.assertEqual((root / 'output/materials.json').read_text(), json.dumps(expected_material, indent=2) + '\n')
            self.assertEqual((root / 'output/README.md').read_text(), module.readme())
            self.assertNotIn('material_sources', manifest)
            self.assertNotIn('material_groups', manifest['parts'][0])


if __name__ == '__main__':
    unittest.main()
