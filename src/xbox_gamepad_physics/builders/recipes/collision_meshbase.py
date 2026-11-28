"""Direct-input collision meshbase and its sim_visual dependency recipe."""
from .common import package_versions

GENERATOR = 'scripts/build_collision_meshbase.py'


def parameters():
    return {}


def builders():
    from xbox_gamepad_physics.builders.build_resources import build as dag_build
    from build_collision_meshbase import build
    return dag_build, build


def tools(blender):
    return package_versions(('numpy', 'trimesh', 'scipy'))


def generate(output, *, inputs, **_):
    dag_build, build = builders()
    resources = output.parent / 'resources'
    dag_build(resources, inputs=inputs, targets=('sim_visual',))
    run = {}
    build(output, resources / 'common/xbox_one_s/visual', run_report=run)
    return run
