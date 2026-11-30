"""CoACD generation recipe with the existing frozen policy."""
import json
from pathlib import Path

from .common import ROOT, package_versions

GENERATOR = 'src/xbox_gamepad_physics/builders/maintainer_coacd.py'
POLICY = ROOT / 'src/xbox_gamepad_physics/build_data/references/full_controls.json'
BUILDER_ROOT = Path('src/xbox_gamepad_physics/builders')
SOURCES = tuple(BUILDER_ROOT / name for name in (
    'coacd_containment', 'common_collision.py', 'paths.py'))


def parameters():
    # The generator records the whole collision policy in its manifest, so all
    # consumed policy data, not only native call arguments, belongs to the recipe.
    return json.loads(POLICY.read_text())['collision_policy']


def builders():
    from xbox_gamepad_physics.builders.maintainer_coacd import build
    return (build,)


def tools(blender):
    versions = package_versions(('numpy', 'coacd', 'scipy', 'trimesh', 'Rtree'))
    if versions['coacd'] != '1.0.14':
        raise ValueError(f"requires coacd 1.0.14, found {versions['coacd']}")
    return versions


def generate(output, *, versions, **_):
    builders()[0](output, meshbase=versions.resolve('collision_meshbase'), policy=POLICY)
