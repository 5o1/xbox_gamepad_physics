"""Failure receipts outlive the regeneration driver's disposable directories."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from xbox_gamepad_physics.builders.recipes import shell_textures as recipe
from xbox_gamepad_physics.builders.shell_textures import build as stage


class PersistentLayoutDiagnostics(unittest.TestCase):
    def inputs(self, root):
        source = root / 'corrected_source/corrected-version/source.glb'
        source.parent.mkdir(parents=True)
        source.write_bytes(b'input is not read by these orchestration boundary tests')
        correction = root / 'shell_correction_data/data-version'
        correction.mkdir(parents=True)
        (correction / 'parameters.json').write_text('{}')
        return source, correction

    def failing_pack(self, work_dir, settings, *, failure_path):
        # The packer's real receipt writer is tested in the layout suite. Here
        # failure isolates whether the builder and recipe pass a surviving path.
        self.assertEqual(settings['residual_placement_resolution'], 4096)
        path = Path(failure_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({'phase': 'residual_placement', 'remaining_pairs': [[0, 1]],
                                    'error': 'No free chart bounding box at the retained scale'}))
        raise ValueError(f'No free chart bounding box; see {path}')

    def run_failure(self, operation):
        with mock.patch.object(stage, '_run_blender', return_value=0), \
                mock.patch('xbox_gamepad_physics.builders.shell_textures.glb.extract_images', return_value={}), \
                mock.patch('xbox_gamepad_physics.builders.shell_textures.layout.run_pack',
                           side_effect=self.failing_pack):
            with self.assertRaisesRegex(ValueError, 'No free chart bounding box'):
                operation()

    def test_cli_caller_work_receipt_survives_output_cleanup(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, data = self.inputs(root)
            work = root / 'caller-work'
            with tempfile.TemporaryDirectory(dir=root, prefix='output-') as disposable:
                self.run_failure(lambda: stage.build(
                    Path(disposable) / 'resource', corrected_glb=source, correction_data=data,
                    blender='pinned-blender', parameters=recipe.parameters(), work_dir=work))
            receipt = json.loads((work / 'layout_failure.json').read_text())
            self.assertEqual(receipt['remaining_pairs'], [[0, 1]])
            self.assertEqual(receipt['phase'], 'residual_placement')

    def test_chain_recipe_receipt_survives_both_temporary_trees(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, data = self.inputs(root)
            versions = mock.Mock()
            versions.resolve.side_effect = {
                'corrected_source': source.parent, 'shell_correction_data': data}.__getitem__
            # The recipe binds the normal corrected-source filename.
            source.rename(source.parent / recipe.CORRECTED_GLB)
            with tempfile.TemporaryDirectory(dir=root, prefix='chain-') as chain, \
                    tempfile.TemporaryDirectory(dir=root, prefix='shell_textures-') as disposable:
                inputs = Path(chain) / 'inputs'
                inputs.mkdir()
                with mock.patch.object(recipe, 'builders', return_value=(stage.build,)):
                    self.run_failure(lambda: recipe.generate(
                        Path(disposable) / 'resource', versions=versions,
                        inputs=inputs, blender='pinned-blender'))
            persistent = root / 'shell_textures_diagnostics/layout_failure.json'
            self.assertTrue(persistent.is_file())
            self.assertEqual(json.loads(persistent.read_text())['remaining_pairs'], [[0, 1]])


if __name__ == '__main__':
    unittest.main()
