"""Public scene construction and opt-in review rendering helpers."""

from __future__ import annotations

from contextlib import contextmanager
import copy

from .scene_flags import EXTERNAL_FORCES_OPTION


def require_sapien():
    """Import SAPIEN lazily so inspection commands need no GPU runtime."""
    from xbox_gamepad_physics.errors import MissingBackendDependencyError
    try:
        import sapien
    except ModuleNotFoundError as error:
        if error.name != "sapien":
            raise
        raise MissingBackendDependencyError(
            "This operation requires SAPIEN 3.0.3; install the [robotwin] extra."
        ) from error
    return sapien


def apply_review_rendering(*, shader="rt", samples_per_pixel=4, denoiser="oidn"):
    """Opt in to the renderer settings used for the package's review images.

    This changes SAPIEN GLOBAL camera shaders, renderer resource limits and
    ray-tracing settings, affecting all cameras in all scenes in this process.
    Call before creating the renderer/cameras, only to reproduce review images.
    Loading a gamepad and normal raster inspection do not require this helper.
    """
    if shader not in ("rt", "default") or samples_per_pixel < 1:
        raise ValueError("expected rt/default shader and positive samples_per_pixel")
    render = require_sapien().render
    render.set_global_config(max_num_materials=50000, max_num_textures=50000)
    render.set_camera_shader_dir(shader)
    render.set_ray_tracing_samples_per_pixel(samples_per_pixel)
    render.set_ray_tracing_path_depth(8)
    render.set_ray_tracing_denoiser(denoiser)


def _with_external_forces(config):
    """Copy of ``config`` with the option set, when bound and TGS; else ``config``."""
    if not hasattr(type(config), EXTERNAL_FORCES_OPTION) or not config.enable_tgs:
        return config
    creation = copy.copy(config)
    setattr(creation, EXTERNAL_FORCES_OPTION, True)
    return creation


@contextmanager
def _external_forces_for_creation(physx):
    """Enable the creation-time external-force option for one creation, then restore.

    Acts only when the installed SAPIEN binds the option (a4); yields
    ``_with_external_forces`` for creation paths that pass their own config,
    or None when the option is unbound (older builds stay exactly unchanged).
    The global PhysX scene config is set only under TGS (PhysX rejects the
    option with PGS) and the previous one is always restored, also on error.
    """
    config_type = getattr(physx, "PhysxSceneConfig", None)
    if not hasattr(config_type, EXTERNAL_FORCES_OPTION):
        yield None
        return
    previous = copy.copy(physx.get_scene_config())
    creation = _with_external_forces(previous)
    if creation is not previous:
        physx.set_scene_config(creation)
    try:
        yield _with_external_forces
    finally:
        physx.set_scene_config(previous)


def create_scene(*, timestep=0.004, render=True, lighting=True):
    """Create a standalone SAPIEN scene with optional review-style lighting.

    Uses the caller's current global renderer settings (SAPIEN defaults to
    rasterization); never selects a global shader or changes PhysX SDF settings.
    On SAPIEN builds that bind ``enable_external_forces_every_iteration``
    (3.0.3+concon.physx5.6.1.a4 and later) with a TGS global config, that option is
    temporarily set to True for this scene's creation only, and the previous
    global PhysX scene config is restored afterwards (also on error). PhysX
    fixes the option at creation, so the new scene keeps it; scenes created
    later are unaffected. With rendering, the scene uses SAPIEN's default
    ``SceneConfig`` as before, plus this option. Other builds are left exactly
    unchanged, PGS configs get no option, and ``load_into_scene`` then warns
    that the option is off or unconfirmed.
    For an existing experiment, pass its scene directly to ``load_into_scene``.
    No support plane is added: SDF support must be a static box, not add_ground.
    ``apply_review_rendering`` is a separate, explicitly global opt-in.
    """
    sapien = require_sapien()
    with _external_forces_for_creation(getattr(sapien, "physx", None)) as enable:
        if render:
            engine = sapien.Engine()
            renderer = sapien.SapienRenderer()
            engine.set_renderer(renderer)
            # Engine.create_scene applies this config globally before creating the scene.
            config = sapien.SceneConfig()
            scene = engine.create_scene(enable(config) if enable else config)
        else:
            scene = sapien.Scene()
    scene.set_timestep(timestep)
    if render and lighting:
        scene.set_ambient_light([0.5, 0.5, 0.5])
        scene.add_directional_light([0, 0.5, -1], [0.5, 0.5, 0.5], shadow=True)
        scene.add_point_light([1, 0, 1.8], [1, 1, 1], shadow=True)
        scene.add_point_light([-1, 0, 1.8], [1, 1, 1], shadow=True)
    return scene
