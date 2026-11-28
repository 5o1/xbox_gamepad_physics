"""Generate a real versioned collision stage twice; run only on the CPU node.

Set XGP_STAGE_DETERMINISM_VISUAL to an existing sim_visual directory. The test
uses all real input primitives and P1e gates; no geometry builder is mocked.
"""
from __future__ import annotations

from contextlib import redirect_stdout
from datetime import date
import importlib.util
import io
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
VISUAL = os.environ.get('XGP_STAGE_DETERMINISM_VISUAL')
MISSING = [name for name in ('numpy', 'trimesh', 'scipy')
           if importlib.util.find_spec(name) is None]


def _json_keys(value):
    if isinstance(value, dict):
        for key, item in value.items():
            yield key
            yield from _json_keys(item)
    elif isinstance(value, list):
        for item in value:
            yield from _json_keys(item)


@unittest.skipIf(bool(MISSING), 'real-stage determinism needs: ' + ', '.join(MISSING))
@unittest.skipUnless(VISUAL, 'set XGP_STAGE_DETERMINISM_VISUAL for the full real collision-stage fixture')
class VersionedStageDeterminismTest(unittest.TestCase):
    def test_full_collision_versions_match_across_runs_and_creation_dates(self):
        sys.path.insert(0, str(ROOT / 'scripts'))
        import regenerate_assets as chain
        from xbox_gamepad_physics import asset_versions
        from xbox_gamepad_physics.builders.collision_meshbase_auto import build
        from xbox_gamepad_physics.builders.recipes import collision_meshbase as recipe
        from xbox_gamepad_physics.builders.recipes import common

        visual = Path(VISUAL).resolve()
        self.assertTrue((visual / 'manifest.json').is_file(),
                        f'missing input sim_visual manifest: {visual}')
        upstream = {'visual_meshbase': 'shared-direct-input-fixture'}
        blobs = chain.generator_blobs('collision_meshbase')
        tools = recipe.tools(chain.BLENDER)
        parameters = recipe.parameters()
        # Fix the identifier to isolate the output payload from the date prefix;
        # B2's separate reuse tests cover the normal cross-date resolver path.
        identifier = asset_versions.version_id(recipe.GENERATOR, blobs, tools,
                                                parameters, upstream, created='2026-11-28')
        fingerprint = identifier.rsplit('-', 1)[1]
        with tempfile.TemporaryDirectory(prefix='versioned-stage-determinism-') as directory:
            temporary = Path(directory)
            versions, reports = [], []
            for index, day in enumerate((date(2026, 11, 28), date(2026, 11, 29))):
                store = temporary / f'run-{index}'
                output = store / 'assets/xbox_one_s/collision_meshbase' / identifier
                run_report = {}
                log = io.StringIO()
                with mock.patch.object(asset_versions, 'date') as clock, redirect_stdout(log):
                    clock.today.return_value = day
                    # This is the actual full 17-component repair, including its
                    # independent repeat, serialization, manifold and SAT gates.
                    manifest = build(output, visual, run_report=run_report)
                    common.finish('collision_meshbase', output, generator=recipe.GENERATOR,
                                  upstream=upstream, blobs=blobs, tools=tools,
                                  parameters=parameters, identifier=identifier,
                                  fingerprint=fingerprint)
                self.assertNotIn('date', manifest['derived_from'])
                self.assertEqual(set(run_report['components']), set(manifest['meshes']))
                for component, timing in run_report['components'].items():
                    with self.subTest(run=index, component=component):
                        self.assertEqual(set(timing), {'component_wall_s', 'repeat_wall_s'})
                        self.assertEqual(len(timing['repeat_wall_s']), 2)
                        for value in (timing['component_wall_s'], *timing['repeat_wall_s']):
                            self.assertIsInstance(value, (int, float))
                            self.assertTrue(math.isfinite(value) and value >= 0)
                # External run receipts/logs are intentionally outside the asset
                # version. Clock values need not differ on every platform.
                (store / 'run_report.json').write_text(json.dumps(run_report, indent=2) + '\n')
                (store / 'run.log').write_text(log.getvalue())
                reports.append(run_report)
                files = {path.relative_to(output).as_posix(): path.read_bytes()
                         for path in output.rglob('*') if path.is_file()}
                self.assertTrue({'README.md', 'manifest.json', 'generation_details.json',
                                 'generation_recipe.json', 'version.json'} <= set(files))
                self.assertEqual({name for name in files if name.startswith('meshes/')},
                                 set(manifest['meshes'].values()))
                for name, payload in files.items():
                    if name.endswith('.json'):
                        keys = set(_json_keys(json.loads(payload)))
                        self.assertTrue({'component_wall_s', 'repeat_wall_s'}.isdisjoint(keys),
                                        f'{name} contains run timing data')
                    self.assertNotIn(str(store).encode(), payload,
                                     f'{name} contains its output root')
                versions.append(files)
            self.assertEqual(set(versions[0]), set(versions[1]))
            for name in versions[0]:
                with self.subTest(file=name):
                    if name == 'version.json':
                        first = json.loads(versions[0][name])
                        second = json.loads(versions[1][name])
                        self.assertEqual(first.pop('created'), '2026-11-28')
                        self.assertEqual(second.pop('created'), '2026-11-29')
                        self.assertEqual(first, second)
                    else:
                        self.assertEqual(versions[0][name], versions[1][name])
            # Both independently populated reports still expose timings to the
            # caller, while generation_details and all shipped files are stable.
            self.assertTrue(all(report['components'] for report in reports))


if __name__ == '__main__':
    unittest.main()
