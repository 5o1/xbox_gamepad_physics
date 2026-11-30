"""Load-time readback of SAPIEN scene options that affect gamepad dynamics.

The SAPIEN ``3.0.3+concon.physx5.6.1.a4`` port binds the PhysX TGS creation
flag ``eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`` as the scene option
``enable_external_forces_every_iteration``. PhysX fixes it when the scene is
created; like upstream, it defaults to False. The party that creates the scene
enables it. This package only reads the created scene back and warns; it never
blocks loading or changes the scene.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any
import warnings


EXTERNAL_FORCES_OPTION = "enable_external_forces_every_iteration"
EXTERNAL_FORCES_SAPIEN_VERSION = "3.0.3+concon.physx5.6.1.a4"


class SceneFlagWarning(RuntimeWarning):
    """A recommended scene creation option is off or cannot be read back."""


@dataclass(frozen=True)
class SceneFlags:
    """Scene creation options read once from the created PhysX scene.

    ``enable_external_forces_every_iteration`` is the readback from
    ``PxScene::getFlags()``, or None when the installed SAPIEN exposes no
    readback (a3, upstream 3.0.3). ``source`` is ``"physx_scene_readback"`` or
    ``"unavailable"``. ``sapien_version`` is the installed distribution version,
    or None if it is not installed as a distribution. ``enable_tgs`` is the
    solver type read from ``scene.physx_system.config`` (None if unreadable);
    the external-forces option only exists for TGS scenes.
    """

    enable_external_forces_every_iteration: bool | None
    source: str
    sapien_version: str | None
    enable_tgs: bool | None = None


def read_scene_flags(scene: Any, sapien_version: str | None) -> SceneFlags:
    """Read the creation-time options from ``scene.physx_system`` (no writes)."""

    system = getattr(scene, "physx_system", None)
    tgs = getattr(getattr(system, "config", None), "enable_tgs", None)
    tgs = None if tgs is None else bool(tgs)
    reader = getattr(system, "get_" + EXTERNAL_FORCES_OPTION, None)
    if not callable(reader):
        return SceneFlags(None, "unavailable", sapien_version, tgs)
    return SceneFlags(bool(reader()), "physx_scene_readback", sapien_version, tgs)


def warn_if_external_forces_off(flags: SceneFlags, *, stacklevel: int = 2) -> None:
    """Warn when the option is False or unreadable; return silently when True."""

    value = flags.enable_external_forces_every_iteration
    if value is True:
        return
    if value is False:
        state = "is False in this scene"
    else:
        state = (
            f"cannot be confirmed: scene.physx_system has no get_{EXTERNAL_FORCES_OPTION}() "
            f"readback (installed SAPIEN: {flags.sapien_version or 'not installed'}; the option "
            f"and its readback exist from {EXTERNAL_FORCES_SAPIEN_VERSION})"
        )
    warnings.warn(
        f"SAPIEN scene option {EXTERNAL_FORCES_OPTION} {state}. Without it, PhysX TGS "
        "applies joint and external forces (set_qf, add_force) as one impulse at the "
        "start of each step instead of spreading them over the position iterations, "
        "which biases spring-force equilibria of the buttons: the snap-button study "
        "measured static equilibrium errors up to 76.7% of travel at the project "
        "iteration policy (A button at 1 ms: 12.8% of travel, 6e-6 % with the option). "
        "Enable it when creating the scene, before the PhysX system exists: "
        "sapien.physx.set_scene_config(enable_tgs=True, "
        "enable_external_forces_every_iteration=True); see recommended_scene_config(). "
        "Loading continues unchanged.",
        SceneFlagWarning,
        stacklevel=stacklevel + 1,
    )
