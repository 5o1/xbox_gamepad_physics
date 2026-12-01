"""Stage-local recipes: invalidate execution inputs, not the generic loop.

Run on the CPU node. Mutations affect temporary byte copies only; the checkout's
source files and recipe modules are never modified by these controls.
"""
from __future__ import annotations

import importlib.util
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest import mock

from tests.infrastructure.checkout import ROOT, require_checkout, source_checkout_test

require_checkout('scripts/regenerate_assets.py')
sys.path.insert(0, str(ROOT / 'scripts'))
import regenerate_assets as generator
from xbox_gamepad_physics.asset_versions import version_id

MISSING = [name for name in ('numpy', 'trimesh', 'scipy')
           if importlib.util.find_spec(name) is None]


@unittest.skipIf(bool(MISSING), 'recipe discovery needs: ' + ', '.join(MISSING))
class StageRecipeFingerprintTest(unittest.TestCase):
    def setUp(self):
        if not Path(generator.shared_recipe.__file__).resolve().is_relative_to(ROOT / 'src'):
            return  # The source-inventory test wrapper will start the checkout subprocess.
        from xbox_gamepad_physics.builders.recipes import common

        self.stages = tuple(stage for stage in generator.STAGES if generator.recipe_available(stage))
        self.recipes = {stage: Path(generator.recipe(stage).__file__).resolve()
                        for stage in self.stages}
        self.common = Path(common.__file__).resolve()
        self.orchestrator = Path(generator.__file__).resolve()
        self.files = {stage: set(generator.generator_files(stage)) for stage in self.stages}
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.mirror = Path(self.temporary.name)
        # Include the orchestrator even though it must not be a recipe input, so
        # the negative control mutates real copied bytes through the same path.
        paths = {self.orchestrator, self.common, *self.recipes.values()}
        for files in self.files.values():
            paths.update(files)
        for path in paths:
            target = self.mirrored(path)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(path, target)
        actual_blob = generator.git_blob
        patcher = mock.patch.object(generator, 'git_blob',
                                    side_effect=lambda path: actual_blob(self.mirrored(Path(path))))
        patcher.start()
        self.addCleanup(patcher.stop)

    def mirrored(self, path):
        return self.mirror / Path(path).resolve().relative_to(ROOT)

    def mutate(self, path):
        target = self.mirrored(path)
        original = target.read_bytes()
        target.write_bytes(original + b'\n# changed recipe-control bytes\n')
        return original

    def direct_fingerprints(self):
        """Hold all declared upstream IDs fixed to isolate direct source inputs."""
        result = {}
        for index, stage in enumerate(self.stages):
            upstream = ({'source': 'fixed-source'} if index == 0 else
                        {self.stages[index - 1]: 'fixed-parent-' + self.stages[index - 1]})
            result[stage] = version_id(generator.GENERATORS[stage], generator.generator_blobs(stage),
                                       {'python': 'fixture'}, {}, upstream, created='2026-11-28')
        return result

    def chain_fingerprints(self):
        """Feed each generated ID to its child, without running any generator."""
        result = {}
        for index, stage in enumerate(self.stages):
            upstream = ({'source': 'fixed-source'} if index == 0 else
                        {self.stages[index - 1]: result[self.stages[index - 1]]})
            result[stage] = version_id(generator.GENERATORS[stage], generator.generator_blobs(stage),
                                       {'python': 'fixture'}, {}, upstream, created='2026-11-28')
        return result

    @source_checkout_test('scripts/regenerate_assets.py')
    def test_generic_orchestrator_bytes_change_no_stage_fingerprints(self):
        for stage, files in self.files.items():
            with self.subTest(stage=stage):
                self.assertNotIn(self.orchestrator, files)
        before = self.direct_fingerprints()
        self.mutate(self.orchestrator)
        self.assertEqual(self.direct_fingerprints(), before)

    @source_checkout_test('scripts/regenerate_assets.py')
    def test_each_recipe_changes_only_its_own_direct_fingerprint(self):
        before = self.direct_fingerprints()
        for changed_stage, path in self.recipes.items():
            with self.subTest(recipe=changed_stage):
                self.assertIn(path, self.files[changed_stage])
                for other_stage in self.stages:
                    if other_stage != changed_stage:
                        self.assertNotIn(path, self.files[other_stage])
                original = self.mutate(path)
                after = self.direct_fingerprints()
                self.assertEqual({stage for stage in self.stages if before[stage] != after[stage]},
                                 {changed_stage})
                self.mirrored(path).write_bytes(original)

    @source_checkout_test('scripts/regenerate_assets.py')
    def test_shared_recipe_common_changes_all_direct_fingerprints(self):
        for files in self.files.values():
            self.assertIn(self.common, files)
        before = self.direct_fingerprints()
        self.mutate(self.common)
        after = self.direct_fingerprints()
        self.assertEqual({stage for stage in self.stages if before[stage] != after[stage]},
                         set(self.stages))

    @source_checkout_test('scripts/regenerate_assets.py')
    def test_recipe_changes_reach_children_only_via_upstream_ids(self):
        before_direct = self.direct_fingerprints()
        before_chain = self.chain_fingerprints()
        for index, changed_stage in enumerate(self.stages):
            with self.subTest(recipe=changed_stage):
                path = self.recipes[changed_stage]
                original = self.mutate(path)
                after_direct = self.direct_fingerprints()
                after_chain = self.chain_fingerprints()
                # With fixed parents, a child recipe's own hash stays unchanged.
                self.assertEqual({stage for stage in self.stages
                                  if before_direct[stage] != after_direct[stage]}, {changed_stage})
                # Substituting the changed parent ID propagates through the DAG.
                self.assertEqual({stage for stage in self.stages
                                  if before_chain[stage] != after_chain[stage]},
                                 set(self.stages[index:]))
                self.mirrored(path).write_bytes(original)


if __name__ == '__main__':
    unittest.main()
