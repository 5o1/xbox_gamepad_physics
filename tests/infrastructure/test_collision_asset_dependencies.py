"""Check the collision stages' declared and published asset ancestry."""
import json
from pathlib import Path
import unittest

from xbox_gamepad_physics import asset_versions


ROOT = Path(asset_versions.__file__).resolve().parents[2] / 'assets/xbox_one_s'


def ancestors(name, version, upstream):
    pending = list(upstream(name, version).items())
    visited = set()
    while pending:
        parent, identifier = pending.pop()
        if identifier != 'none' and (parent, identifier) not in visited:
            visited.add((parent, identifier))
            pending.extend(upstream(parent, identifier).items())
    return {parent for parent, _ in visited}


class CollisionAssetDependenciesTest(unittest.TestCase):
    def test_visual_meshbase_is_absent_from_both_collision_chains(self):
        versions = asset_versions.AssetVersions(ROOT)

        def declared(resource, _):
            return versions.upstream(resource)

        def published(resource, identifier):
            record = ROOT / resource / identifier / 'version.json'
            return json.loads(record.read_text())['upstream']

        def generation_recipe(resource, identifier):
            record = ROOT / resource / identifier / 'generation_recipe.json'
            if record.is_file():
                return json.loads(record.read_text())['upstream versions']
            return published(resource, identifier)

        for upstream in (declared, published, generation_recipe):
            for name in ('collision_meshbase', 'collision_coacd'):
                with self.subTest(graph=upstream.__name__, resource=name):
                    pin = versions.config['resources'][name]['version']
                    upstream_names = ancestors(name, pin, upstream)
                    self.assertNotIn('visual_meshbase', upstream_names)
                    self.assertIn('static_visual', upstream_names)


if __name__ == '__main__':
    unittest.main()
