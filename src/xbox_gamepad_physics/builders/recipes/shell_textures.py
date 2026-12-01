"""CPU-only V2 shell correspondence re-bake recipe.

Dependency selection belongs to the version resolver; this recipe never falls
back from a disabled corrected source to the upstream author model.
"""
from pathlib import Path

from .common import package_versions
from .static_visual import tools as blender_tools

GENERATOR = 'scripts/build_shell_textures.py'
CORRECTED_GLB = 'xbox_one_s_controllergamepad_animated.corrected.glb'
BUILDER_ROOT = Path('src/xbox_gamepad_physics/builders')
SOURCES = (
    BUILDER_ROOT / 'shell_correction/glb.py',
    BUILDER_ROOT / 'texture_coverage.py',
    *(BUILDER_ROOT / 'shell_textures' / name for name in (
        '__init__.py', 'bake.py', 'blender_stage.py', 'build.py', 'compose.py',
        'glb.py', 'normal.py', 'normal_blender.py', 'layout/__init__.py',
        'layout/blender.py', 'layout/geometry.py', 'layout/packing.py')),
)


def parameters():
    """Return a fresh JSON-serializable copy of the fixed production method."""
    return {
        'method': 'V2 self-object UV correspondence',
        'device': 'CPU',
        'cpu_threads': 8,
        'frame': 0,
        'source_filter': 'Linear',
        'resolution': 4096,
        'output': 2048,
        'padding_bake_pixels': 32,
        'padding_output_pixels': 16,
        'margin_type': 'ADJACENT_FACES',
        'seed': 0,
        'samples': 1,
        'source_uv': 'UV_src',
        'target_uv': 'UV_new',
        'downsample': {
            'filter': 'Lanczos',
            'radius': 3,
            'color_space': 'linear',
            'normalize_normals': True,
        },
        'normal_filter': {
            'support_radius_mm': 1.5,
            'sigma_mm': 0.5,
            'feather_mm': 0.75,
            'source_minor_extent_pixels': 1.0,
            'source_valid_area_mm2': 1e-8,
        },
        'normal_carrier': 'Diffuse with bake-backface compensation',
        'source_rank_one_frame': 'SVD with nearest valid same-hemisphere Mikk sign',
        'layout': {
            'image_size': 2048,
            'padding_pixels': 16,
            'unwrap': 'ANGLE_BASED',
            'unwrap_margin': 0.001,
            'unwrap_iterations': 20,
            'unwrap_fill_holes': True,
            'unwrap_correct_aspect': False,
            'source_key_decimals': 7,
            'source_uv_degenerate_area_epsilon_texel2': 1e-8,
            'source_geometry_area_epsilon_mm2': 1e-12,
            'target_mikk_sign': 1,
            'overlap_isolation': 'greedy_vertex_cover',
            'overlap_isolation_max_passes': 8,
            'canonical_order': 'cyclic position and UV_src corner tuples',
            'unwrap_order': 'canonical proxy; native target corner order retained',
            'material_scope': 'shell_only',
            'model_scale_round_decimals': 5,
        },
        'composition': {
            'coverage': 'chain exact closed triangle/texel footprints plus margin',
            'bake_support': 'Auxiliary unit EMIT, identical UV/margin/filter',
            'missing_values': 'Nearest fully supported existing baked RGBA',
            'support_float32_epsilon_multiple': 8,
            'material_scope': 'shell_only',
            'preserve_other_materials': True,
        },
    }


def builders():
    from xbox_gamepad_physics.builders.shell_textures.build import build
    return (build,)


def tools(blender):
    """Record numeric/image dependencies and enforce the reviewed import tools."""
    return {**blender_tools(blender),
            **package_versions(('numpy', 'scipy', 'Pillow'))}


def generate(output, *, versions, blender, inputs=None, work_dir=None,
             diagnostics_dir=None, **_):
    corrected = versions.resolve('corrected_source')
    if corrected is None:
        raise ValueError('shell_textures is disabled because corrected_source is none')
    correction = versions.resolve('shell_correction_data')
    if correction is None:
        raise ValueError('shell_textures requires shell_correction_data')
    options = {}
    if work_dir is not None:
        options['work_dir'] = Path(work_dir)
    if diagnostics_dir is not None:
        options['diagnostics_dir'] = Path(diagnostics_dir)
    elif inputs is not None:
        # regenerate_assets places inputs at <caller work>/chain-*/inputs,
        # while the stage output and default work are in another temp tree.
        # Keep failure evidence beside those trees, where cleanup retains it.
        options['diagnostics_dir'] = Path(inputs).resolve().parent.parent / 'shell_textures_diagnostics'
    return builders()[0](
        Path(output), corrected_glb=Path(corrected) / CORRECTED_GLB,
        correction_data=Path(correction), blender=blender,
        parameters=parameters(), **options)
