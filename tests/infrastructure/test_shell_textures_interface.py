"""Shell-texture recipe and generated-resource interface checks.

Run on the compute node. To check an actual scratch generation, set
XGP_SHELL_TEXTURES_OUTPUT to its version directory and XGP_SHELL_TEXTURES_SOURCE
to the corrected input GLB. Missing integration inputs are skips, not passes.
"""
from __future__ import annotations

import hashlib
import io
import json
import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock

from xbox_gamepad_physics.builders.recipes import shell_textures as recipe

OUTPUT_GLB = 'xbox_one_s_controllergamepad_animated.retextured.glb'
ROLES = {'base_color', 'metallic_roughness', 'emissive', 'normal', 'specular_intensity'}
REQUIRED = {OUTPUT_GLB, 'manifest.json', 'README.md', 'version.json',
            'generation_recipe.json'}


class RecipeContractTest(unittest.TestCase):
    def test_fixed_cpu_correspondence_settings_are_independent_values(self):
        first = recipe.parameters()
        self.assertEqual(first['device'], 'CPU')
        self.assertEqual(first['cpu_threads'], 8)
        self.assertEqual((first['resolution'], first['output']), (4096, 2048))
        self.assertEqual(first['source_filter'], 'Linear')
        self.assertEqual(first['margin_type'], 'ADJACENT_FACES')
        self.assertEqual((first['padding_bake_pixels'], first['padding_output_pixels']), (32, 16))
        self.assertEqual(first['layout']['target_mikk_sign'], 1)
        self.assertEqual(first['layout']['overlap_isolation'], 'greedy_vertex_cover')
        first['device'] = 'GPU'
        first['normal_filter']['support_radius_mm'] = 99
        self.assertEqual(recipe.parameters()['device'], 'CPU')
        self.assertEqual(recipe.parameters()['normal_filter']['support_radius_mm'], 1.5)

    def test_generate_resolves_only_binding_dependencies(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            corrected = root / 'corrected_source' / 'corrected-version'
            correction = root / 'shell_correction_data' / 'correction-version'
            versions = mock.Mock()
            versions.resolve.side_effect = {'corrected_source': corrected,
                                            'shell_correction_data': correction}.__getitem__
            builder = mock.Mock(return_value='candidate')
            with mock.patch.object(recipe, 'builders', return_value=(builder,)):
                value = recipe.generate(root / 'candidate', versions=versions, blender='pinned-blender')
            self.assertEqual(value, 'candidate')
            self.assertEqual(versions.resolve.call_args_list,
                             [mock.call('corrected_source'), mock.call('shell_correction_data')])
            builder.assert_called_once_with(
                root / 'candidate', corrected_glb=corrected / recipe.CORRECTED_GLB,
                correction_data=correction, blender='pinned-blender', parameters=recipe.parameters())

    def test_disabled_corrected_source_does_not_rebake_upstream(self):
        versions = mock.Mock()
        versions.resolve.return_value = None
        with mock.patch.object(recipe, 'builders') as builders:
            with self.assertRaisesRegex(ValueError, 'disabled'):
                recipe.generate(Path('not-created'), versions=versions, blender='pinned-blender')
        builders.assert_not_called()
        versions.resolve.assert_called_once_with('corrected_source')

    def test_toolchain_preserves_pinned_blender_and_numeric_versions(self):
        with mock.patch.object(recipe, 'blender_tools', return_value={
                'python': 'host', 'blender': '4.5.9', 'gltf_addon': '4.5.51'}), \
                mock.patch.object(recipe, 'package_versions', return_value={
                    'python': 'host', 'numpy': 'numeric', 'scipy': 'filter', 'Pillow': 'image'}):
            tools = recipe.tools('pinned-blender')
        self.assertEqual(tools['blender'], '4.5.9')
        self.assertEqual(tools['gltf_addon'], '4.5.51')
        self.assertTrue({'numpy', 'scipy', 'Pillow'} <= tools.keys())


class AppendOnlyGlbTest(unittest.TestCase):
    """Real tiny GLBs distinguish original data from the new shell atlas."""

    def setUp(self):
        import numpy as np
        from PIL import Image
        from xbox_gamepad_physics.builders.shell_textures.glb import write_retextured
        from xbox_gamepad_physics.builders.shell_correction.glb import read

        self.np, self.read, self.write = np, read, write_retextured
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        data = bytearray()
        document = {
            'asset': {'version': '2.0', 'generator': 'unchanged fixture author'},
            'bufferViews': [], 'accessors': [], 'images': [], 'textures': [],
            'samplers': [{'wrapS': 10497, 'wrapT': 10497}],
            'materials': [], 'meshes': [],
            'nodes': [{'name': 'body', 'mesh': 0}, {'name': 'button', 'mesh': 1}],
            'scenes': [{'nodes': [0, 1]}], 'scene': 0,
        }

        def view(raw, target=None):
            data.extend(b'\0' * ((-len(data)) % 4))
            row = {'buffer': 0, 'byteOffset': len(data), 'byteLength': len(raw)}
            if target is not None:
                row['target'] = target
            document['bufferViews'].append(row)
            data.extend(raw)
            return len(document['bufferViews']) - 1

        def array(values, index=False):
            values = np.asarray(values, dtype='<u2' if index else '<f4')
            if index:
                values = values.reshape(-1, 1)
            row = {'bufferView': view(values.tobytes(), 34963 if index else 34962),
                   'componentType': 5123 if index else 5126, 'count': len(values),
                   'type': {1: 'SCALAR', 2: 'VEC2', 3: 'VEC3', 4: 'VEC4'}[values.shape[1]]}
            document['accessors'].append(row)
            return len(document['accessors']) - 1

        for offset, name in [(0, 'Controller Body_fixture'), (3, 'A Button_fixture')]:
            attributes = {
                'POSITION': array([[offset, 0, 0], [offset + 1, 0, 0], [offset, 1, 0]]),
                'NORMAL': array([[0, 0, 1]] * 3),
                'TEXCOORD_0': array([[0, 0], [1, 0], [0, 1]]),
                'TANGENT': array([[1, 0, 0, -1]] * 3),
            }
            document['meshes'].append({'name': name, 'primitives': [
                {'attributes': attributes, 'indices': array([0, 1, 2], True), 'material': 0}]})
        self.textures = {}
        for index, role in enumerate(sorted(ROLES)):
            raw = io.BytesIO()
            Image.new('RGBA', (2, 2), (index * 20, 77, 111, 255)).save(raw, format='PNG')
            document['images'].append({'bufferView': view(raw.getvalue()), 'mimeType': 'image/png'})
            document['textures'].append({'source': index, 'sampler': 0})
            self.textures[role] = self.root / (role + '.png')
            Image.new('RGBA', (2, 2), (255 - index * 10, 83, 119, 231)).save(self.textures[role])
        by_role = {role: index for index, role in enumerate(sorted(ROLES))}
        slot = lambda role: {'index': by_role[role]}
        document['materials'] = [{
            'name': 'original_shared', 'alphaMode': 'BLEND',
            'pbrMetallicRoughness': {'baseColorTexture': slot('base_color'),
                                   'metallicRoughnessTexture': slot('metallic_roughness')},
            'normalTexture': slot('normal'), 'emissiveTexture': slot('emissive'),
            'occlusionTexture': {**slot('metallic_roughness'), 'strength': 0.7},
            'extensions': {'KHR_materials_specular': {
                'specularTexture': slot('specular_intensity')}}}]
        data.extend(b'\0' * ((-len(data)) % 4))
        document['buffers'] = [{'byteLength': len(data)}]
        raw_json = json.dumps(document, separators=(',', ':')).encode()
        raw_json += b' ' * ((-len(raw_json)) % 4)
        self.source = self.root / 'corrected.glb'
        self.source.write_bytes(
            struct.pack('<III', 0x46546c67, 2, 28 + len(raw_json) + len(data))
            + struct.pack('<II', len(raw_json), 0x4e4f534a) + raw_json
            + struct.pack('<II', len(data), 0x004e4942) + data)
        self.original, self.original_binary = read(self.source)
        self.attributes = {
            'POSITION': np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype='f4'),
            'NORMAL': np.array([[0, 0, 1]] * 3, dtype='f4'),
            'TEXCOORD_0': np.array([[0.25, 0.25], [0.75, 0.25], [0.25, 0.75]], dtype='f4'),
            'TANGENT': np.array([[1, 0, 0, 1]] * 3, dtype='f4'),
        }

    def candidate(self, name='retextured.glb'):
        destination = self.root / name
        rows = self.write(self.source, destination, self.attributes,
                          self.np.array([0, 1, 2]), self.textures)
        return destination, rows, self.read(destination)

    def test_shared_input_bytes_and_other_mesh_are_untouched(self):
        _, _, (document, binary) = self.candidate()
        self.assertEqual(binary[:len(self.original_binary)], self.original_binary)
        for name in ('materials', 'images', 'textures', 'samplers', 'accessors', 'bufferViews'):
            self.assertEqual(document[name][:len(self.original[name])], self.original[name])
        for name in ('asset', 'nodes', 'scenes', 'scene'):
            self.assertEqual(document[name], self.original[name])
        self.assertEqual(document['meshes'][1], self.original['meshes'][1])
        self.assertEqual(document['meshes'][0]['primitives'][0]['material'], 1)

    def test_new_material_binds_exact_new_image_bytes(self):
        _, rows, (document, binary) = self.candidate()
        self.assertEqual({row['role'] for row in rows}, ROLES)
        material = document['materials'][1]
        refs = {
            'base_color': material['pbrMetallicRoughness']['baseColorTexture'],
            'metallic_roughness': material['pbrMetallicRoughness']['metallicRoughnessTexture'],
            'emissive': material['emissiveTexture'], 'normal': material['normalTexture'],
            'specular_intensity': material['extensions']['KHR_materials_specular']['specularTexture'],
        }
        for row in rows:
            texture = document['textures'][refs[row['role']]['index']]
            self.assertEqual(texture['source'], row['image_index'])
            view = document['bufferViews'][document['images'][row['image_index']]['bufferView']]
            start = view['byteOffset']
            self.assertEqual(binary[start:start + view['byteLength']], self.textures[row['role']].read_bytes())

    def test_append_serialization_is_deterministic(self):
        first, first_rows, _ = self.candidate('first.glb')
        second, second_rows, _ = self.candidate('second.glb')
        self.assertEqual(first.read_bytes(), second.read_bytes())
        self.assertEqual(first_rows, second_rows)


class ScratchResourceInterfaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        output = os.environ.get('XGP_SHELL_TEXTURES_OUTPUT')
        source = os.environ.get('XGP_SHELL_TEXTURES_SOURCE')
        if not output or not source:
            raise unittest.SkipTest('set XGP_SHELL_TEXTURES_OUTPUT and XGP_SHELL_TEXTURES_SOURCE for scratch output checks')
        cls.output = Path(output)
        cls.source = Path(source)
        from xbox_gamepad_physics.builders.shell_correction.glb import read
        cls.before, cls.before_binary = read(cls.source)
        cls.after, cls.after_binary = read(cls.output / OUTPUT_GLB)
        cls.body = next(index for index, mesh in enumerate(cls.before['meshes'])
                        if mesh.get('name', '').startswith('Controller Body'))
        cls.manifest = json.loads((cls.output / 'manifest.json').read_text())

    def test_required_files_and_version_provenance(self):
        self.assertFalse(REQUIRED - {path.name for path in self.output.iterdir() if path.is_file()})
        version = json.loads((self.output / 'version.json').read_text())
        generation = json.loads((self.output / 'generation_recipe.json').read_text())
        self.assertEqual(version['schema_version'], 1)
        self.assertEqual(version['resource'], 'shell_textures')
        self.assertEqual(set(version['upstream']), {'corrected_source', 'shell_correction_data'})
        self.assertEqual(generation['upstream versions'], version['upstream'])
        self.assertEqual(generation['parameters']['device'], 'CPU')
        self.assertEqual(generation['generator path'], recipe.GENERATOR)
        self.assertEqual(version['generator']['path'], recipe.GENERATOR)
        for relative, digest in version['files'].items():
            with self.subTest(file=relative):
                self.assertEqual(hashlib.sha256((self.output / relative).read_bytes()).hexdigest(), digest)

    def test_manifest_roles_images_and_cpu_device(self):
        from PIL import Image
        self.assertEqual(self.manifest['device'], 'CPU')
        self.assertEqual(self.manifest['bake_settings']['device'], 'CPU')
        images = self.manifest['images']
        self.assertEqual(len(images), 5)
        self.assertEqual({row['role'] for row in images}, ROLES)
        body = self.after['meshes'][self.body]['primitives'][0]
        self.assertGreaterEqual(body['material'], len(self.before['materials']))
        material = self.after['materials'][body['material']]
        self.assertEqual(material['name'], self.manifest['shell_material'])
        specular = material['extensions']['KHR_materials_specular']
        slots = {
            'base_color': material['pbrMetallicRoughness']['baseColorTexture'],
            'metallic_roughness': material['pbrMetallicRoughness']['metallicRoughnessTexture'],
            'emissive': material['emissiveTexture'],
            'normal': material['normalTexture'],
            'specular_intensity': specular.get('specularTexture') or specular['specularColorTexture'],
        }
        for row in images:
            with self.subTest(role=row['role']):
                path = self.output / row['file']
                data = path.read_bytes()
                self.assertEqual(hashlib.sha256(data).hexdigest(), row['sha256'])
                with Image.open(path) as image:
                    self.assertEqual(image.size, (2048, 2048))
                index = row['image_index']
                self.assertGreaterEqual(index, len(self.before['images']))
                self.assertEqual(self.after['textures'][slots[row['role']]['index']]['source'], index)
                info = self.after['images'][index]
                view = self.after['bufferViews'][info['bufferView']]
                start = view.get('byteOffset', 0)
                self.assertEqual(self.after_binary[start:start + view['byteLength']], data)
        self.assertEqual(self.after['textures'][material['occlusionTexture']['index']]['source'],
                         next(row['image_index'] for row in images if row['role'] == 'metallic_roughness'))

    def test_non_shell_data_materials_and_original_images_are_unchanged(self):
        from xbox_gamepad_physics.builders.shell_correction.glb import primitive_arrays
        self.assertEqual(self.after_binary[:len(self.before_binary)], self.before_binary)
        for key in ('materials', 'images', 'textures', 'samplers', 'accessors', 'bufferViews'):
            with self.subTest(original_array=key):
                self.assertEqual(self.after[key][:len(self.before[key])], self.before[key])
        for key in ('asset', 'nodes', 'scenes', 'scene', 'skins', 'animations'):
            with self.subTest(original_structure=key):
                self.assertEqual(self.after.get(key), self.before.get(key))
        self.assertEqual(len(self.after['meshes']), len(self.before['meshes']))
        for index, original in enumerate(self.before['meshes']):
            if index == self.body:
                continue
            with self.subTest(mesh=index):
                candidate = self.after['meshes'][index]
                self.assertEqual(candidate, original)
                for old, new in zip(original['primitives'], candidate['primitives']):
                    original_attributes, original_indices = primitive_arrays(self.before, self.before_binary, old)
                    new_attributes, new_indices = primitive_arrays(self.after, self.after_binary, new)
                    self.assertEqual(original_indices.tobytes(), new_indices.tobytes())
                    self.assertEqual(original_attributes.keys(), new_attributes.keys())
                    for name in original_attributes:
                        self.assertEqual(original_attributes[name].tobytes(), new_attributes[name].tobytes())

    def test_new_shell_uv_and_tangent_attributes_are_explicit(self):
        from xbox_gamepad_physics.builders.shell_correction.glb import acc
        before_primitive = self.before['meshes'][self.body]['primitives'][0]
        after_primitive = self.after['meshes'][self.body]['primitives'][0]
        attributes = after_primitive['attributes']
        self.assertEqual(attributes.keys(), before_primitive['attributes'].keys())
        self.assertTrue({'POSITION', 'NORMAL', 'TEXCOORD_0', 'TANGENT'} <= attributes.keys())
        uv = acc(self.after, self.after_binary, attributes['TEXCOORD_0'])
        tangent = acc(self.after, self.after_binary, attributes['TANGENT'])
        self.assertEqual(len(uv), len(tangent))
        self.assertEqual(set(tangent[:, 3].tolist()), {1.0})
        # UV seams may split vertex records, but every indexed source corner's
        # position/normal/other attribute must retain its original exact bytes.
        source_indices = acc(self.before, self.before_binary, before_primitive['indices']).reshape(-1)
        target_indices = acc(self.after, self.after_binary, after_primitive['indices']).reshape(-1)
        self.assertEqual(len(source_indices), len(target_indices))
        for name, index in before_primitive['attributes'].items():
            if name in {'TEXCOORD_0', 'TANGENT'}:
                continue
            with self.subTest(source_corner_attribute=name):
                source = acc(self.before, self.before_binary, index)[source_indices]
                target = acc(self.after, self.after_binary, attributes[name])[target_indices]
                self.assertEqual(target.tobytes(), source.tobytes())


if __name__ == '__main__':
    unittest.main()
