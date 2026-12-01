"""Maintainer recipe invalidation: package contents, external tools and versions."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile
import types
import unittest
from unittest import mock

from tests.infrastructure.checkout import ROOT, require_checkout, source_checkout_test

require_checkout('scripts/regenerate_assets.py')
sys.path.insert(0, str(ROOT / 'scripts'))
import regenerate_assets as generator
from xbox_gamepad_physics.asset_versions import version_id

MISSING = [name for name in ('numpy', 'trimesh', 'scipy') if importlib.util.find_spec(name) is None]


class GeneratorInventoryTest(unittest.TestCase):
    def test_new_package_files_and_actual_external_command_are_discovered(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / 'fixture_package'
            package.mkdir()
            (package / '__init__.py').write_text('# fixture\n')
            (package / 'notes.txt').write_text('algorithm input\n')
            tool = root / 'external.py'
            tool.write_text('# external maintainer tool\n')
            entry = root / 'entry.py'
            entry.write_text('# entrypoint\n')
            module = types.ModuleType('fixture_package')
            module.__file__ = str(package / '__init__.py')
            module.__package__ = 'fixture_package'
            module.__path__ = [str(package)]
            module.maintainer_command = lambda: [sys.executable, str(tool)]
            def build():
                pass
            build.__module__ = 'fixture_package'
            with mock.patch.dict(sys.modules, fixture_package=module), \
                 mock.patch.object(generator, 'ROOT', root), \
                 mock.patch.dict(generator.GENERATORS, static_visual='entry.py'), \
                 mock.patch.object(generator, 'stage_builders', return_value=(build,)):
                before = set(generator.generator_files('static_visual'))
                self.assertIn(tool, before)
                self.assertIn(package / 'notes.txt', before)
                added = package / 'new_algorithm.py'
                added.write_text('# newly added implementation\n')
                self.assertEqual(set(generator.generator_files('static_visual')) - before, {added})
                cache = package / '__pycache__'
                cache.mkdir()
                (cache / 'runtime.pyc').write_bytes(b'cache')
                self.assertNotIn(cache / 'runtime.pyc', generator.generator_files('static_visual'))


@unittest.skipIf(bool(MISSING), 'maintainer inventory needs: ' + ', '.join(MISSING))
class CollisionFingerprintTest(unittest.TestCase):
    @source_checkout_test('scripts/regenerate_assets.py')
    def test_modifying_each_executed_package_file_changes_fingerprint(self):
        paths = generator.generator_files('collision_meshbase')
        package = ROOT / 'src/xbox_gamepad_physics/builders/collision_meshbase_auto'
        expected = {p for p in package.rglob('*') if p.is_file()
                    and '__pycache__' not in p.parts and p.suffix not in {'.pyc', '.pyo'}}
        self.assertTrue(expected <= set(paths))
        with tempfile.TemporaryDirectory() as directory:
            copied = Path(directory)
            for path in paths:
                target = copied / path.relative_to(ROOT)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(path, target)
            mirrored = tuple(copied / p.relative_to(ROOT) for p in paths)
            with mock.patch.object(generator, 'ROOT', copied), \
                 mock.patch.object(generator, 'generator_files', return_value=mirrored):
                def fingerprint():
                    return version_id('generator', generator.generator_blobs('collision_meshbase'),
                                      {'numpy': 'fixture'}, {}, {'static_visual': 'fixture'})
                baseline = fingerprint()
                # Every discovered file participates, not only a fixed subset.
                for path in mirrored:
                    with self.subTest(file=str(path.relative_to(copied))):
                        original = path.read_bytes()
                        path.write_bytes(original + b'\n# changed input\n')
                        self.assertNotEqual(fingerprint(), baseline)
                        path.write_bytes(original)

    def test_every_recorded_tool_version_changes_fingerprint(self):
        packages = {'numpy': '2.2.6', 'trimesh': '4.5.3', 'scipy': '1.15.3', 'manifold3d': '3.5.4'}
        with mock.patch.object(generator.importlib.metadata, 'version', side_effect=packages.__getitem__):
            tools = generator.tool_versions('collision_meshbase', generator.BLENDER)
        self.assertEqual(set(tools), {'python', *packages})
        baseline = version_id('generator', {'source': 'blob'}, tools, {}, {'static_visual': 'fixture'})
        for name in tools:
            with self.subTest(tool=name):
                changed = {**tools, name: tools[name] + '-changed'}
                self.assertNotEqual(version_id('generator', {'source': 'blob'}, changed, {},
                                              {'static_visual': 'fixture'}), baseline)


class NoForceFingerprintReuseTest(unittest.TestCase):
    def test_builder_output_path_is_not_treated_as_run_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'source/upstream'
            source.mkdir(parents=True)
            (source / 'version.json').write_text(json.dumps({
                'schema_version': 1, 'resource': 'source', 'version': 'upstream', 'upstream': {}}))
            (root / 'resource_versions.json').write_text(json.dumps({
                'schema_version': 1, 'resources': {
                    'source': {'version': 'upstream'}, 'corrected_source': {'version': 'none'}}}))

            def generate(output, **kwargs):
                output.mkdir()
                (output / 'fixture.txt').write_text('generated\n')
                return output

            with mock.patch.object(generator, 'tool_versions', return_value={'blender': '4.5.9'}), \
                 mock.patch.object(generator, 'generator_blobs', return_value={'code': 'fixture'}), \
                 mock.patch.object(generator.recipe('static_visual'), 'generate', side_effect=generate) as build:
                first = generator.regenerate(root, root / 'first', through='static_visual', update_config=True)
                repeated = generator.regenerate(root, root / 'second', through='static_visual')
            self.assertEqual(build.call_count, 1)
            self.assertEqual(first['stages'][0]['action'], 'generated')
            self.assertEqual(set(first['stages'][0]['run']), {'wall_s'})
            self.assertEqual(repeated['stages'][0]['action'], 'reuse fingerprint')
            self.assertEqual(first['stages'][0]['version'], repeated['stages'][0]['version'])

    def test_compatible_version_does_not_skip_current_recipe_without_force(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'source/upstream'
            source.mkdir(parents=True)
            (source / 'version.json').write_text(json.dumps({
                'schema_version': 1, 'resource': 'source', 'version': 'upstream', 'upstream': {}}))
            config = {'schema_version': 1, 'resources': {
                'source': {'version': 'upstream'}, 'corrected_source': {'version': 'none'}}}
            (root / 'resource_versions.json').write_text(json.dumps(config))
            calls = []
            def export(command, **kwargs):
                output = Path(command[command.index('--output') + 1])
                output.mkdir()
                (output / 'fixture.txt').write_text('generated\n')
                calls.append(command)
            with mock.patch.object(generator, 'tool_versions', return_value={'blender': '4.5.9'}), \
                 mock.patch.object(generator, 'generator_blobs', return_value={'code': 'one'}) as blobs, \
                 mock.patch.object(generator.subprocess, 'run', side_effect=export):
                first = generator.regenerate(root, root / 'run-one', through='static_visual', update_config=True)
                repeated = generator.regenerate(root, root / 'run-two', through='static_visual')
                self.assertEqual(repeated['stages'][0]['action'], 'reuse fingerprint')
                self.assertEqual(len(calls), 1)
                blobs.return_value = {'code': 'two'}
                changed = generator.regenerate(root, root / 'run-three', through='static_visual')
                self.assertNotEqual(changed['stages'][0]['version'], first['stages'][0]['version'])
                self.assertEqual(len(calls), 2)


if __name__ == '__main__':
    unittest.main()
