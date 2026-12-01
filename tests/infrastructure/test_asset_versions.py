"""Version selection, dependency compatibility, and immutable publication."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from datetime import date
from unittest import mock

from tests.infrastructure.checkout import ROOT, require_checkout, source_checkout_test
from xbox_gamepad_physics.asset_versions import AssetVersions, publish_version, selected_source, version_id
from xbox_gamepad_physics.errors import ResourceError


class AssetVersionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def version(self, resource, version, created, upstream=None):
        path = self.root / resource / version
        path.mkdir(parents=True)
        (path / 'version.json').write_text(json.dumps({
            'schema_version': 1, 'resource': resource, 'version': version,
            'created': created, 'generator': {'path': None, 'git_commit': None},
            'tools': {}, 'upstream': upstream or {}, 'files': {},
            'notes': 'Synthetic fixture; generator identity is unknown.',
        }))
        return path

    def config(self, **resources):
        path = self.root / 'resource_versions.json'
        path.write_text(json.dumps({'schema_version': 1, 'resources': {
            'corrected_source': {'version': 'none'},
            **{key: {'version': value} for key, value in resources.items()},
        }}))

    def test_latest_uses_created_date_and_upstream_compatibility(self):
        self.version('source', 'upstream', '2026-10-01')
        self.version('source', 'replacement', '2026-11-01')
        self.version('static_visual', 'z_older_compatible', '2026-10-07',
                     {'source': 'upstream'})
        selected = self.version('static_visual', 'a_newer_compatible', '2026-10-08',
                                {'source': 'upstream'})
        self.version('static_visual', 'newer_incompatible', '2026-11-28',
                     {'source': 'replacement'})
        for selection in ('', None):
            with self.subTest(selection=selection):
                self.config(source='upstream', **({} if selection is None else {'static_visual': selection}))
                self.assertEqual(AssetVersions(self.root).resolve('static_visual'), selected)

    def test_pin_supports_rollback_and_reports_both_mismatched_versions(self):
        self.version('source', 'upstream', '2026-10-01')
        self.version('source', 'replacement', '2026-11-01')
        old = self.version('static_visual', 'old', '2026-10-08', {'source': 'upstream'})
        self.version('static_visual', 'new', '2026-10-09', {'source': 'upstream'})
        self.config(source='upstream', static_visual='old')
        self.assertEqual(AssetVersions(self.root).resolve('static_visual'), old)
        self.config(source='replacement', static_visual='old')
        with self.assertRaises(ResourceError) as caught:
            AssetVersions(self.root).resolve('static_visual')
        self.assertIn('upstream', str(caught.exception))
        self.assertIn('replacement', str(caught.exception))

    def test_missing_compatible_version_names_regeneration_command(self):
        self.version('source', 'upstream', '2026-10-01')
        self.config(source='upstream')
        with self.assertRaises(ResourceError) as caught:
            AssetVersions(self.root).resolve('static_visual')
        self.assertIn('regenerate_assets.py', str(caught.exception))

    def test_corrected_source_none_disables_correction(self):
        self.config()
        self.assertIsNone(AssetVersions(self.root).resolve('corrected_source'))

    def test_generated_id_uses_canonical_generation_inputs(self):
        inputs = {
            'generator': 'scripts/generator.py', 'generator_blob_ids': {'b': '2', 'a': '1'},
            'tools': {'blender': '4.5.9'}, 'parameters': {'seed': 0},
            'upstream': {'source': 'upstream'}, 'created': '2026-11-28',
        }
        original = version_id(**inputs)
        self.assertRegex(original, r'^2026-11-28-[0-9a-f]{8}$')
        self.assertEqual(original, version_id(**{**inputs, 'generator_blob_ids': {'a': '1', 'b': '2'}}))
        self.assertNotEqual(original, version_id(**{**inputs, 'upstream': {'source': 'replacement'}}))

    def test_provenance_hash_is_not_an_identity_gate(self):
        selected = self.version('source', 'upstream', '2026-10-01')
        metadata = json.loads((selected / 'version.json').read_text())
        metadata['files'] = {'model.glb': 'historical provenance value'}
        (selected / 'version.json').write_text(json.dumps(metadata))
        (selected / 'model.glb').write_bytes(b'fixture payload')
        self.config(source='upstream')
        self.assertEqual(AssetVersions(self.root).resolve('source'), selected)

    def test_publication_reuses_identical_files_and_refuses_different_content(self):
        staged = self.root / 'staged'
        staged.mkdir()
        (staged / 'mesh.obj').write_text('fixture\n')
        destination = self.root / 'resource' / 'version'
        publish_version(staged, destination)
        identical = self.root / 'identical'
        identical.mkdir()
        (identical / 'mesh.obj').write_text('fixture\n')
        publish_version(identical, destination)
        changed = self.root / 'changed'
        changed.mkdir()
        (changed / 'mesh.obj').write_text('different\n')
        with self.assertRaises((ResourceError, FileExistsError, ValueError)):
            publish_version(changed, destination)
        self.assertEqual((destination / 'mesh.obj').read_text(), 'fixture\n')

    @source_checkout_test('scripts/regenerate_assets.py')
    def test_regeneration_reuses_recorded_fingerprint_across_days(self):
        import sys
        sys.path.insert(0, str(ROOT / 'scripts'))
        import regenerate_assets as generator
        from xbox_gamepad_physics import asset_versions
        source = self.version('source', 'upstream', '2026-10-01')
        (source / 'model.glb').write_bytes(b'synthetic source; not parsed by this test')
        self.config(source='upstream')
        def export(command, **kwargs):
            output = Path(command[command.index('--output') + 1])
            output.mkdir()
            (output / 'fixture.txt').write_text('unchanged generated payload\n')
        with mock.patch.object(generator, 'tool_versions', return_value={'blender': '4.5.9'}), \
             mock.patch.object(generator.subprocess, 'run', side_effect=export) as exporter:
            with mock.patch.object(asset_versions, 'date') as clock:
                clock.today.return_value = date(2026, 11, 28)
                first = generator.regenerate(self.root, self.root / 'run-one', force=True, through='static_visual')
            selected = self.root / 'static_visual' / first['stages'][0]['version']
            before = {path.name: path.read_bytes() for path in selected.iterdir()}
            with mock.patch.object(asset_versions, 'date') as clock:
                clock.today.return_value = date(2026, 11, 29)
                second = generator.regenerate(self.root, self.root / 'run-two', force=True, through='static_visual')
            self.assertEqual(exporter.call_count, 1)
        self.assertEqual(first['stages'][0]['version'], second['stages'][0]['version'])
        self.assertEqual(second['stages'][0]['action'], 'reuse fingerprint')
        self.assertEqual(len(list((self.root / 'static_visual').iterdir())), 1)
        self.assertEqual(before, {path.name: path.read_bytes() for path in selected.iterdir()})
        metadata = json.loads((selected / 'version.json').read_text())
        self.assertEqual(metadata['fingerprint'], selected.name.rsplit('-', 1)[1])


class AssetPackageSelectionTests(unittest.TestCase):
    def test_package_contains_only_selected_versions(self):
        require_checkout('scripts/package_release_resources.py', 'assets/xbox_one_s/resource_versions.json')
        root = ROOT
        spec = importlib.util.spec_from_file_location(
            'package_release_resources', root / 'scripts/package_release_resources.py')
        packager = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(packager)
        names = {name for _, name in packager.input_files(root)}
        versions = AssetVersions(root / 'assets/xbox_one_s')
        selected_resources = {name: path for name, path in versions.resolve_all().items()
                              if path is not None}
        for resource, selected in selected_resources.items():
            prefix = f'assets/xbox_one_s/{resource}/'
            self.assertIn(selected.relative_to(root).as_posix() + '/version.json', names)
            self.assertTrue(all(name.startswith(selected.relative_to(root).as_posix() + '/')
                                for name in names if name.startswith(prefix)))

    def test_packaged_inputs_resolve_the_selected_chain(self):
        # A user root built only from the packaged inputs must resolve every
        # selected resource, including the source the viewer and builders read.
        require_checkout('scripts/package_release_resources.py', 'assets/xbox_one_s/resource_versions.json')
        root = ROOT
        spec = importlib.util.spec_from_file_location(
            'package_release_resources', root / 'scripts/package_release_resources.py')
        packager = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(packager)
        expected = {name: path.relative_to(root) for name, path in
                    AssetVersions(root / 'assets/xbox_one_s').resolve_all().items() if path is not None}
        with tempfile.TemporaryDirectory() as directory:
            user = Path(directory)
            for path, name in packager.input_files(root):
                (user / name).parent.mkdir(parents=True, exist_ok=True)
                (user / name).symlink_to(path)
            resolved = AssetVersions(user / 'assets/xbox_one_s').resolve_all()
            self.assertEqual({name: path.relative_to(user) for name, path in resolved.items()
                              if path is not None}, expected)
            self.assertEqual(selected_source(user / 'assets/xbox_one_s').relative_to(user),
                             selected_source(root / 'assets/xbox_one_s').relative_to(root))
            # The viewer sidebar image for the selection ships too.
            from xbox_gamepad_physics.web.server import sidebar_reference
            checkout = sidebar_reference(root / 'assets/xbox_one_s')
            reference = sidebar_reference(user / 'assets/xbox_one_s')
            if checkout is None:
                self.assertIsNone(reference)
            else:
                self.assertTrue(reference.is_file(), reference)
                self.assertEqual(reference.relative_to(user), checkout.relative_to(root))


if __name__ == '__main__':
    unittest.main()
