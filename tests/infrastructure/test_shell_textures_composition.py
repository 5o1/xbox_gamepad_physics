"""Shell material composition preserves source bytes outside explicit ownership."""
import hashlib
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image

from xbox_gamepad_physics.builders.shell_textures.bake import ROLES
from xbox_gamepad_physics.builders.shell_textures.compose import (
    compose, composite_array, owned_coverage, raster, bake_support, extend_baked_values,
)
from xbox_gamepad_physics.builders.shell_textures.coverage import chain_footprint


class ShellTextureCompositionTests(unittest.TestCase):
    def test_owned_margin_changes_but_unowned_rgba_bytes_do_not(self):
        triangles = np.array([[[.25, .25], [.5, .25], [.5, .5]],
                              [[.25, .25], [.5, .5], [.25, .5]]])
        shell, owned, _ = owned_coverage(triangles, 16, 1)
        original = np.arange(16 * 16 * 4, dtype=np.uint8).reshape(16, 16, 4)
        baked = np.full((16, 16, 4), .75, np.float32)
        result = composite_array(original, baked, owned)
        self.assertTrue(np.array_equal(result[~owned], original[~owned]))
        self.assertTrue(np.any(owned & ~shell))
        self.assertTrue(np.all(result[owned] == 191))

    def test_role_encoding_and_source_files_are_preserved(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / 'source'
            source.mkdir()
            images = {}
            original = np.zeros((8, 8, 4), np.uint8)
            original[:, :, 0] = np.arange(8)[None, :] * 20
            original[:, :, 3] = 231
            for index, role in enumerate(ROLES):
                images[role] = source / (role + '.png')
                Image.fromarray(original).save(images[role])
                rgb = np.full((8, 8, 4), .5, np.float32)
                if role == 'normal':
                    rgb[:, :, :3] = [.5, .5, 1.]
                alpha = np.full((8, 8, 4), .25, np.float32)
                np.save(root / f'image_{index}_rgb.npy', rgb)
                np.save(root / f'image_{index}_alpha.npy', alpha)
            np.save(root / 'support.npy', np.ones((8, 8, 4), np.float32))
            before = {role: hashlib.sha256(path.read_bytes()).hexdigest()
                      for role, path in images.items()}
            triangles = np.array([[[.25, .25], [.5, .25], [.5, .5]],
                                  [[.25, .25], [.5, .5], [.25, .5]]])
            report = compose(root, images, triangles,
                             {'output': 8, 'padding_output_pixels': 1})
            masks = np.load(root / 'composition_masks.npz')
            owned = masks['owned'][::-1]
            expected = {
                'base_color': [188, 188, 188, 64],
                'metallic_roughness': [128, 128, 128, 64],
                'emissive': [188, 188, 188, 64],
                'normal': [128, 128, 255, 64],
                'specular_intensity': [128, 128, 128, 64],
            }
            for role in ROLES:
                actual = np.array(Image.open(root / 'textures' / (role + '.png')))
                self.assertTrue(np.all(actual[owned] == expected[role]), role)
                self.assertTrue(np.array_equal(actual[~owned], original[~owned]), role)
                self.assertEqual(hashlib.sha256(images[role].read_bytes()).hexdigest(), before[role])
                self.assertEqual(report['channels'][role]['changed_outside_owned_shell_coverage'], 0)
            self.assertEqual(report['changed_outside_owned_shell_coverage_union'], 0)
            self.assertEqual(report['other_part_coverage_on_new_material'], 0)

    def test_subtexel_sliver_without_center_hits_is_fully_owned(self):
        triangles = np.array([[[4., 4.49], [6., 4.49], [6., 4.499]]], np.float32) / 16
        self.assertFalse(raster(triangles, 16).any())
        shell, owned, _ = owned_coverage(triangles, 16, 0)
        self.assertTrue(shell.any())
        gltf = triangles.copy()
        gltf[:, :, 1] = 1 - gltf[:, :, 1]
        x, y = chain_footprint()(gltf[0], 16, 16)
        self.assertTrue(np.all(owned[15 - y % 16, x % 16]))

    def test_touching_cells_and_degenerate_footprints_use_chain_definition(self):
        for triangles in (np.array([[[.25, .25], [.5, .25], [.5, .5]]], np.float32),
                          np.array([[[.2, .2], [.3, .3], [.4, .4]]], np.float32)):
            _, owned, _ = owned_coverage(triangles, 16, 0)
            gltf = triangles.copy()
            gltf[:, :, 1] = 1 - gltf[:, :, 1]
            x, y = chain_footprint()(gltf[0], 16, 16)
            self.assertTrue(np.all(owned[15 - y % 16, x % 16]))

    def test_empty_target_coverage_is_invalid(self):
        with self.assertRaisesRegex(ValueError, 'nonempty UV triangles'):
            owned_coverage(np.empty((0, 3, 2)), 8, 1)

    def test_missing_and_partial_support_extend_existing_rgba_not_alpha_constant(self):
        baked = np.zeros((4, 4, 4), np.float32)
        baked[0, 0] = [.1, .2, .3, 0.]
        baked[3, 3] = [.7, .6, .5, .25]
        support = np.zeros((4, 4), np.float32)
        support[0, 0] = support[3, 3] = 1
        support[1, 0] = .5
        valid, missing, nearest = bake_support(support, np.ones((4, 4), bool))
        result = extend_baked_values(baked, missing, nearest)
        self.assertTrue(np.array_equal(result[valid], baked[valid]))
        self.assertTrue(np.array_equal(result[1, 0], baked[0, 0]))
        self.assertTrue(np.array_equal(result[3, 2], baked[3, 3]))
        self.assertEqual(result[0, 0, 3], 0.)  # Legitimate transparent data is valid.
        self.assertFalse(np.any(result[:, :, 3] == 1.))

    def test_missing_all_bake_values_is_invalid_without_fabricated_fallback(self):
        with self.assertRaisesRegex(ValueError, 'No fully supported bake values'):
            bake_support(np.zeros((4, 4)), np.ones((4, 4), bool))


if __name__ == '__main__':
    unittest.main()
