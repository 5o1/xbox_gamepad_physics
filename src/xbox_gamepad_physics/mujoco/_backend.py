"""Lazy dependency boundary for the native MuJoCo backend."""

from __future__ import annotations

import importlib

from xbox_gamepad_physics.backends.registry import MUJOCO_VERSION
from xbox_gamepad_physics.errors import MissingBackendDependencyError


def require_mujoco():
    """Load the optional engine at the exact supported version."""
    try:
        module = importlib.import_module("mujoco")
    except ImportError as exc:
        raise MissingBackendDependencyError(
            f"Install the [mujoco] extra for official MuJoCo {MUJOCO_VERSION}."
        ) from exc
    if module.__version__ != MUJOCO_VERSION:
        raise MissingBackendDependencyError(
            f"MuJoCo requires {MUJOCO_VERSION}; imported {module.__version__}. "
            "Install the [mujoco] extra."
        )
    return module
