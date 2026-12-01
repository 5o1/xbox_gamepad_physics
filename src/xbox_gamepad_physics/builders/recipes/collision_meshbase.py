"""Build the collision meshbase from static OBJ geometry and motion."""
from pathlib import Path
import tempfile

from .common import package_versions

GENERATOR = 'scripts/build_collision_meshbase.py'
PACKAGE = Path('src/xbox_gamepad_physics')
SOURCES = (
    *(PACKAGE / 'builders' / name for name in (
        'collision_meshbase_auto', 'build_kinematics.py', 'build_common_motion.py',
        'asset_spec.py', 'paths.py', 'press_direction.py')),
    PACKAGE / 'state.py',
    PACKAGE / 'build_data/assets/asset_index.json',
    *(PACKAGE / 'build_data/references' / name for name in (
        'xbox_one_s_artist_animation_summary.json', '1708_dimensions.json',
        'stick_envelope.json', 'catalog.json', '1708_face_button_travel.json',
        'full_controls.json')),
)


def parameters():
    return {}


def builders():
    from xbox_gamepad_physics.builders.build_kinematics import build as kinematics
    from xbox_gamepad_physics.builders.build_common_motion import build as common_motion
    from xbox_gamepad_physics.builders.collision_meshbase_auto import build
    return kinematics, common_motion, build


def tools(blender):
    return package_versions(('numpy', 'trimesh', 'scipy', 'manifold3d'))


def generate(output, *, inputs, versions, motion=None, **_):
    kinematics, common_motion, build = builders()
    static = versions.resolve('static_visual')
    run = {}
    with tempfile.TemporaryDirectory(prefix='collision-motion-') as directory:
        profile_dir = Path(directory) / 'kinematics'
        _, profile = kinematics(profile_dir, inputs=inputs)
        if motion is None:
            motion = Path(directory) / 'full_controls.json'
            common_motion(motion, kinematics=profile_dir / 'xbox_one_s.json')
        build(output, static, scale=profile['visual']['meters_per_native_unit'],
              motion=motion, run_report=run)
    return run
