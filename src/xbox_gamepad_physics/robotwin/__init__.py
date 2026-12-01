"""RoboTwin/SAPIEN integration for the Xbox One S asset."""

from .articulation import XboxOneSArticulation
from .install import NativeInstallResult, install_native_assets
from .loader import load_into_scene, recommended_scene_config
from .scene_flags import SceneFlags, SceneFlagWarning
from .snap import SnapUpdateWarning, update_snap
from .scene import create_scene, apply_review_rendering
from .diagnostics import diagnose_scene
from .visual import XboxOneSVisual, load_visual_into_scene


def bind_gpu_batch(pads):
    """Return a named CUDA batch after the caller initializes its SAPIEN system."""
    from .gpu_batch import bind_gpu_batch as bind

    return bind(pads)


def bind_gpu_render(pads, *, cameras=(), picture_names=("Color",)):
    """Bind GPU body poses to SAPIEN render systems and optional batched cameras."""
    from .gpu_batch import bind_gpu_render as bind

    return bind(pads, cameras=cameras, picture_names=picture_names)


def gpu_force_composer(system):
    """Return the owner for direct-GPU qf writes in the system."""
    from .gpu import gpu_force_composer as composer

    return composer(system)


__all__ = [
    "bind_gpu_batch",
    "bind_gpu_render",
    "gpu_force_composer",
    "create_scene",
    "apply_review_rendering",
    "diagnose_scene",
    "NativeInstallResult",
    "XboxOneSArticulation",
    "install_native_assets",
    "load_into_scene",
    "recommended_scene_config",
    "SceneFlags",
    "SceneFlagWarning",
    "SnapUpdateWarning",
    "update_snap",
    "load_visual_into_scene",
    "XboxOneSVisual",
]
