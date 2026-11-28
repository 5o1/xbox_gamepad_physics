"""Shell material composition preserves source bytes outside explicit ownership."""
import hashlib
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image

from xbox_gamepad_physics.builders.shell_textures.bake import ROLES
from xbox_gamepad_physics.builders.shell_textures.compose import (
    compose, composite_array, owned_coverage,
)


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

    def test_empty_target_coverage_is_invalid(self):
        triangles = np.array([[[.2, .2], [.3, .3], [.4, .4]]])
        with self.assertRaisesRegex(ValueError, 'no image texel centers'):
            owned_coverage(triangles, 8, 1)


if __name__ == '__main__':
    unittest.main()
