"""Visual-meshbase generation recipe."""
from .common import package_versions

GENERATOR = 'scripts/build_visual_meshbase.py'


def parameters():
    return {}


def builders():
    from build_visual_meshbase import build
    return (build,)


def tools(blender):
    return package_versions(('numpy', 'Pillow'))


def generate(output, *, asset_root, **_):
    builders()[0](output, asset_root=asset_root)
