"""Optional shell texture source selection and resource-stamp propagation."""
from __future__ import annotations
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

from tests.infrastructure.checkout import ROOT, require_checkout

require_checkout('scripts/regenerate_assets.py')
sys.path.insert(0, str(ROOT / 'scripts'))
from xbox_gamepad_physics.asset_versions import AssetVersions, selected_source
from xbox_gamepad_physics.errors import ResourceError
from tests.infrastructure.test_asset_store_validity import validate_asset_store
import regenerate_assets


class ShellTextureWiringTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.config = {'schema_version': 1, 'resources': {
            'source': {'version': 'upstream'}, 'shell_correction_data': {'version': 'data'},
            'corrected_source': {'version': 'corrected'}, 'shell_textures': {'version': 'none'}}}
        self.version('source', 'upstream', {})
        self.version('shell_correction_data', 'data', {})
        self.corrected = self.version('corrected_source', 'corrected',
                                      {'source': 'upstream', 'shell_correction_data': 'data'})
        self.texture_upstream = {'corrected_source': 'corrected', 'shell_correction_data': 'data'}
        self.write_config()

    def version(self, resource, version, upstream, created='2026-11-29'):
        path = self.root / resource / version
        path.mkdir(parents=True)
        (path / 'version.json').write_text(json.dumps({'schema_version': 1, 'resource': resource,
            'version': version, 'created': created, 'upstream': upstream}))
        (path / 'input.glb').write_bytes(version.encode())
        return path

    def write_config(self):
        (self.root / 'resource_versions.json').write_text(json.dumps(self.config))

    def test_disabled_and_automatic_disabled_sources_preserve_priority(self):
        self.assertIsNone(AssetVersions(self.root).resolve('shell_textures'))
        self.assertEqual(selected_source(self.root), self.corrected)
        self.config['resources']['corrected_source'] = {'version': 'none'}
        self.config['resources']['shell_textures'] = {'version': 'missing-but-automatically-disabled'}
        self.write_config()
        self.assertIsNone(AssetVersions(self.root).resolve('shell_textures'))
        self.assertEqual(selected_source(self.root), self.root / 'source/upstream')

    def test_missing_empty_and_pinned_versions_select_latest_compatible(self):
        self.version('shell_textures', 'old', self.texture_upstream, '2026-11-28')
        latest = self.version('shell_textures', 'latest', self.texture_upstream)
        self.version('shell_textures', 'incompatible', {**self.texture_upstream, 'corrected_source': 'other'}, '2026-11-30')
        for entry in (None, {}, {'version': ''}, {'version': None}, {'version': 'latest'}):
            with self.subTest(entry=entry):
                if entry is None:
                    self.config['resources'].pop('shell_textures', None)
                else:
                    self.config['resources']['shell_textures'] = entry
                self.write_config()
                versions = AssetVersions(self.root)
                self.assertEqual(versions.resolve('shell_textures'), latest)
                self.assertEqual(versions.upstream('shell_textures'), self.texture_upstream)
                self.assertEqual(versions.upstream('static_visual'), {'shell_textures': 'latest'})
                self.assertEqual(selected_source(self.root), latest)

    def test_store_checks_shell_texture_upstream_inputs(self):
        self.version('shell_textures', 'candidate', self.texture_upstream)
        self.assertEqual(validate_asset_store(self.root, resolve_default=False)['versions_checked'], 4)
        shutil.rmtree(self.root / 'shell_correction_data/data')
        with self.assertRaisesRegex(ResourceError, 'missing input shell_correction_data/data'):
            validate_asset_store(self.root, resolve_default=False)

    def test_missing_recipe_stops_generation_but_supplied_fixture_can_be_reused(self):
        self.config['resources'].pop('shell_textures')
        self.write_config()
        if regenerate_assets.recipe_available('shell_textures'):
            self.skipTest('D-3 implementation is present; missing-stage boundary no longer applies')
        with self.assertRaisesRegex(ResourceError, 'shell_textures: stage implementation missing'):
            regenerate_assets.regenerate(self.root, self.root / 'failed', through='shell_textures')
        supplied = self.version('shell_textures', 'prototype', self.texture_upstream)
        report = regenerate_assets.regenerate(self.root, self.root / 'supplied', through='shell_textures')
        self.assertIsNone(report['failure'])
        self.assertEqual(report['stages'][0]['action'], 'reuse supplied input')
        self.assertEqual(report['stages'][0]['version'], supplied.name)

    def test_switching_texture_config_invalidates_sim_visual_and_children(self):
        from xbox_gamepad_physics.builders import build_resources as dag
        from xbox_gamepad_physics.builders.paths import DATA_ROOT
        # Tiny input files exercise the real DAG composition and content stamps;
        # fake writers keep this boundary test independent of mesh processing.
        inputs = self.root / 'inputs'
        assets = inputs / 'assets/xbox_one_s'
        assets.mkdir(parents=True)
        for resource in ('source', 'shell_correction_data', 'corrected_source'):
            shutil.copytree(self.root / resource, assets / resource)
        config = json.loads(json.dumps(self.config))
        static = assets / 'static_visual/test-corrected'
        static.mkdir(parents=True)
        metadata = {'schema_version': 1, 'resource': 'static_visual', 'version': static.name,
                    'upstream': {'corrected_source': 'corrected'}}
        (static / 'version.json').write_text(json.dumps(metadata))
        (static / 'inventory.json').write_text('{}')
        (static / 'Xbox_One_S_BatonyRobson_STATIC_VISUAL_UNCALIBRATED.glb').write_bytes(b'static')
        visual = assets / 'visual_meshbase/test-corrected'
        visual.mkdir(parents=True)
        metadata = {'schema_version': 1, 'resource': 'visual_meshbase', 'version': visual.name,
                    'upstream': {'static_visual': static.name}}
        (visual / 'version.json').write_text(json.dumps(metadata))
        for name in ('visual_meshbase.glb', 'materials.json', 'manifest.json'):
            (visual / name).write_text('{}')
        config['resources'].update(static_visual={'version': static.name}, visual_meshbase={'version': visual.name})
        for resource, upstream in (('collision_meshbase', {'static_visual': static.name}),
                                   ('collision_coacd', {'collision_meshbase': 'test-corrected'})):
            directory = assets / resource / 'test-corrected'
            directory.mkdir(parents=True)
            (directory / 'version.json').write_text(json.dumps({
                'schema_version': 1, 'resource': resource, 'version': directory.name, 'upstream': upstream}))
            config['resources'][resource] = {'version': directory.name}
        path = assets / 'resource_versions.json'
        path.write_text(json.dumps(config))
        first_nodes = dag.nodes(inputs, evidence=DATA_ROOT)
        graph = []
        for node in first_nodes:
            def write(out, root, name=node.name):
                out.mkdir(parents=True)
                (out / 'input.txt').write_text(name)
            from dataclasses import replace
            graph.append(replace(node, generate=write))
        # Use the actual selected-source path as the stamp input under test;
        # kinematics remains independent when only the texture selection changes.
        sim = next(node for node in graph if node.name == 'sim_visual')
        corrected = assets / 'corrected_source/corrected'
        self.assertIn(str(corrected), sim.inputs)
        output = self.root / 'resources'
        dag.build(output, inputs=inputs, graph=graph)
        texture = assets / 'shell_textures/prototype'
        texture.mkdir(parents=True)
        (texture / 'input.glb').write_bytes(b'prototype fixture')
        (texture / 'version.json').write_text(json.dumps({'schema_version': 1, 'resource': 'shell_textures',
            'version': texture.name, 'upstream': {'corrected_source': 'corrected',
                                               'shell_correction_data': 'data'}}))
        config['resources']['shell_textures'] = {'version': texture.name}
        metadata = json.loads((static / 'version.json').read_text())
        metadata['upstream'] = {'shell_textures': texture.name}
        (static / 'version.json').write_text(json.dumps(metadata))
        path.write_text(json.dumps(config))
        second = next(node for node in dag.nodes(inputs, evidence=DATA_ROOT)
                      if node.name == 'sim_visual')
        self.assertIn(str(texture), second.inputs)
        self.assertNotIn(str(corrected), second.inputs)
        graph = [second if node.name == 'sim_visual' else node for node in graph]
        statuses = dag.node_status(output, inputs=inputs, graph=graph)
        stale = {row['name'] for row in statuses if row['stale']}
        self.assertEqual(stale, {'sim_visual', 'robotwin_left_stick', 'robotwin_full_controls',
                                 'mujoco_full_controls'})
        self.assertNotIn('kinematics', stale)
