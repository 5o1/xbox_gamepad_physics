"""Material identity/image routing boundaries; execute only on the CPU node."""
from __future__ import annotations

import importlib.util
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

MISSING = [name for name in ('PIL',) if importlib.util.find_spec(name) is None]


def fixture():
    from PIL import Image
    payloads = []
    for pixel in ((180, 60, 20, 255), (20, 180, 60, 255), (70, 90, 110, 255), (128, 128, 255, 255)):
        stream = io.BytesIO()
        Image.new('RGBA', (2, 2), pixel).save(stream, format='PNG')
        payloads.append(stream.getvalue())
    payloads.append(payloads[0])  # Authored duplicate bytes, different image index.
    binary, views = bytearray(), []
    for payload in payloads:
        views.append({'buffer': 0, 'byteOffset': len(binary), 'byteLength': len(payload)})
        binary.extend(payload)
    original = {'name': 'Original', 'pbrMetallicRoughness': {
        'baseColorTexture': {'index': 0}, 'metallicRoughnessTexture': {'index': 2}},
        'normalTexture': {'index': 3}, 'emissiveTexture': {'index': 4},
        'emissiveFactor': [1, 1, 1]}
    shell = {'name': 'Shell', 'pbrMetallicRoughness': {
        'baseColorTexture': {'index': 1}, 'metallicRoughnessTexture': {'index': 2},
        'baseColorFactor': [.8, .9, 1, 1]}, 'normalTexture': {'index': 3}}
    document = {'materials': [shell, original],
                'images': [{'bufferView': i, 'mimeType': 'image/png'} for i in range(len(payloads))],
                'textures': [{'source': i, 'sampler': 0} for i in range(len(payloads))],
                'samplers': [{'wrapS': 10497, 'wrapT': 10497}], 'bufferViews': views}
    reviewed = {'material_descriptions': [
        {'authored_material': material, 'constant_opacity': {
            'value': None, 'missing_reason': 'No BLEND faces use this material.'}}
        for material in (original, shell)]}
    return document, bytes(binary), reviewed, payloads


@unittest.skipIf(bool(MISSING), 'material visual checks require Pillow')
class MaterialVisualTest(unittest.TestCase):
    def test_material_name_mapping_raw_image_preservation_and_content_dedup(self):
        from PIL import Image
        from xbox_gamepad_physics.builders.export_sim_visual_assets import _material_texture_sets
        document, binary, reviewed, payloads = fixture()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'textures').mkdir()
            sets, exported = _material_texture_sets(document, binary, reviewed, root)
            original, shell = sets['material_0'], sets['material_1']
            self.assertEqual(original['source_index'], 1)
            self.assertEqual(shell['source_index'], 0)
            self.assertEqual((root / original['texture_roles']['baseColor']['resource']).read_bytes(), payloads[0])
            self.assertEqual((root / shell['texture_roles']['baseColor']['resource']).read_bytes(), payloads[1])
            self.assertEqual(original['texture_roles']['emissive']['resource'],
                             original['texture_roles']['baseColor']['resource'])
            self.assertEqual(len(exported), 4)
            self.assertEqual(len({row['file'] for row in exported}), 4)
            self.assertEqual(original['sapien_material']['textures']['roughness_texture'],
                             shell['sapien_material']['textures']['roughness_texture'])
            with Image.open(root / shell['sapien_material']['textures']['roughness_texture']) as image:
                self.assertEqual(image.getpixel((0, 0)), 90)
            with Image.open(root / shell['sapien_material']['textures']['metallic_texture']) as image:
                self.assertEqual(image.getpixel((0, 0)), 110)

    def test_explicit_materials_bind_common_description_and_native_shapes(self):
        from xbox_gamepad_physics.builders.export_sim_visual_assets import _material_texture_sets
        from xbox_gamepad_physics.backends.common.appearance import appearance_from_manifest
        from xbox_gamepad_physics.robotwin.visual import _render_materials, _part_shapes
        document, binary, reviewed, _ = fixture()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'textures').mkdir()
            sets, images = _material_texture_sets(document, binary, reviewed, root)
            parts = [{'name': 'button', 'file': 'button.gltf', 'groups': [
                {'file': 'button_OPAQUE.gltf', 'alpha_mode': 'OPAQUE', 'constant_opacity': 1,
                 'material': 'material_0_OPAQUE', 'material_set': 'material_0', 'triangles': 1}]},
                {'name': 'shell', 'file': 'shell.gltf', 'groups': [
                {'file': 'shell_OPAQUE.gltf', 'alpha_mode': 'OPAQUE', 'constant_opacity': 1,
                 'material': 'material_1_OPAQUE', 'material_set': 'material_1', 'triangles': 1}]}]
            manifest = {'material_sets': sets, 'parts': parts, 'source_textures': images,
                        'meters_per_native_unit': .001}
            description = appearance_from_manifest(manifest)
            self.assertEqual([part.groups[0].material for part in description.parts],
                             ['material_0_OPAQUE', 'material_1_OPAQUE'])
            materials = {item.name: item for item in description.materials}
            self.assertEqual(materials['material_1_OPAQUE'].factors['baseColor'].value, [.8, .9, 1, 1])
            self.assertNotEqual(next(t.resource for t in materials['material_0_OPAQUE'].textures if t.role == 'baseColor'),
                                next(t.resource for t in materials['material_1_OPAQUE'].textures if t.role == 'baseColor'))
            class Material:
                def __init__(self, **kwargs): self.__dict__.update(kwargs)
            render = SimpleNamespace(RenderMaterial=Material,
                RenderTexture2D=lambda path, **kwargs: SimpleNamespace(path=path, **kwargs),
                RenderShapeTriangleMesh=lambda path, **kwargs: SimpleNamespace(path=path, **kwargs))
            native = _render_materials(render, root, manifest)
            original_shape = _part_shapes(render, root, parts[0], .001, native)[0]
            shell_shape = _part_shapes(render, root, parts[1], .001, native)[0]
            self.assertIs(original_shape.material, native['material_0_OPAQUE'])
            self.assertIs(shell_shape.material, native['material_1_OPAQUE'])
            self.assertNotEqual(original_shape.material.base_color_texture.path, shell_shape.material.base_color_texture.path)
            self.assertIs(original_shape.material.normal_texture, shell_shape.material.normal_texture)
            self.assertIs(original_shape.material.base_color_texture, original_shape.material.emission_texture)

    def test_missing_material_identity_is_not_replaced_with_material_zero(self):
        from xbox_gamepad_physics.robotwin.visual import _render_materials
        manifest = {'material_sets': {}, 'parts': [{'groups': [
            {'material': 'missing_OPAQUE', 'material_set': 'missing', 'constant_opacity': 1}]}]}
        with self.assertRaises(KeyError):
            _render_materials(SimpleNamespace(), Path('/unused'), manifest)


if __name__ == '__main__':
    unittest.main()
