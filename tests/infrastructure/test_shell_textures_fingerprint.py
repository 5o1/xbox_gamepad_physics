"""The direct CLI and chain orchestration must inventory the same stage code."""
import importlib.util
import unittest
from unittest import mock

from tests.infrastructure.checkout import ROOT, source_checkout_test
from xbox_gamepad_physics.builders.recipes import shell_textures as recipe
from xbox_gamepad_physics.builders.shell_textures import build


class ShellTextureFingerprintTest(unittest.TestCase):
    @source_checkout_test('scripts/regenerate_assets.py', 'scripts/build_shell_textures.py')
    def test_direct_cli_matches_recipe_inventory_including_used_shared_reader(self):
        path = ROOT / 'scripts/regenerate_assets.py'
        spec = importlib.util.spec_from_file_location('shell_texture_chain_inventory', path)
        chain = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(chain)
        with mock.patch.object(chain, 'recipe', return_value=recipe), \
                mock.patch.object(chain, 'GENERATORS', {'shell_textures': recipe.GENERATOR}):
            self.assertEqual(build._blobs(), chain.generator_blobs('shell_textures'))
        command = build.maintainer_command()
        self.assertEqual(command[command.index('--python-exit-code') + 1], '1')
        self.assertTrue(command[-1].endswith('/shell_correction/glb.py'))
        self.assertIn('src/xbox_gamepad_physics/builders/shell_correction/glb.py', build._blobs())
        self.assertIn('src/xbox_gamepad_physics/builders/texture_coverage.py', build._blobs())


if __name__ == '__main__':
    unittest.main()
