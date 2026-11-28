"""Reuse the maintainer chain's exact triangle/texel footprint definition."""
from functools import lru_cache
import importlib.util
from pathlib import Path
import sys


@lru_cache(maxsize=1)
def chain_module():
    """Load the actual checkout tool, not a second geometric implementation.

    Like the other stage recipes this is a maintainer-checkout operation; the
    shared script is included in the stage's generator source inventory.
    """
    path = Path(__file__).resolve().parents[4] / 'scripts/build_visual_meshbase.py'
    if not path.is_file():
        raise FileNotFoundError(f'missing chain footprint implementation: {path}')
    name = '_xgp_shell_texture_chain_coverage'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def chain_footprint():
    return chain_module().covered_texels
