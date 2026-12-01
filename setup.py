"""Compatibility shim for RoboTwin environments with pre-PEP-621 setuptools.

The canonical metadata remains in ``pyproject.toml``.  Some existing RoboTwin
Python 3.10 environments ship setuptools 59, which ignores ``[project]`` and
otherwise installs an ``UNKNOWN`` editable package.  Keep this small mirror
until the supported RoboTwin environment provides a modern build backend.
"""

import re
from pathlib import Path

from setuptools import find_packages, setup


# pyproject.toml is the single source of the version; setuptools 59 cannot read it itself.
_PYPROJECT = (Path(__file__).resolve().parent / "pyproject.toml").read_text(encoding="utf-8")
_VERSION = re.search(r'^version\s*=\s*"([^"]+)"', _PYPROJECT, re.M).group(1)


setup(
    name="xbox-gamepad-physics",
    version=_VERSION,
    description="Evidence-bound Xbox One S physical asset and simulator adapters",
    python_requires=">=3.10",
    license="MIT",
    package_dir={"": "src"},
    packages=find_packages("src"),
    include_package_data=False,
    package_data={"xbox_gamepad_physics": ["_resource_lock.json", "build_data/*", "build_data/**/*", "build_data/**/**/*"],
                  "xbox_gamepad_physics.examples": ["templates/*"],
                  "xbox_gamepad_physics.robotwin": ["cap_letter_templates/*/*", "cap_letter_templates/*/*/*"],
                  "xbox_gamepad_physics.web": ['static/ui/index.html', 'static/ui/*.mjs', 'static/ui/gamepad_overlay/*', 'static/ui/gamepad_overlay/demo/*', 'static/vendor/three/*', 'static/vendor/three/build/*', 'static/vendor/three/examples/jsm/controls/*', 'static/vendor/three/examples/jsm/loaders/*', 'static/vendor/three/examples/jsm/utils/*', 'static/*.json'],
                  "xbox_gamepad_physics.teleop": ["web/*", "templates/*", "windows_relay.ps1"]},
    extras_require={
        "build": ["numpy>=1.24", "trimesh>=4.4", "Pillow>=9", "manifold3d==3.5.4"],
        "teleop": ["aiohttp>=3.9", "PyYAML>=6", "numpy>=1.24", "Pillow>=9", "transforms3d>=0.4", "opencv-python>=4.8", "trimesh>=4.4", "manifold3d==3.5.4"],
        "maintainer": ["coacd==1.0.14", "scipy==1.15.3", "trimesh>=4.4", "Rtree"],
        "robotwin": [
            'sapien @ https://github.com/5o1/SAPIEN/releases/download/3.1.0.dev0-concon.physx5.11.a6/sapien-3.1.0.dev0%2Bconcon.physx5.11.a6-cp311-cp311-manylinux_2_35_x86_64.whl#sha256=2dafde57e7e79d66e495bdf93e43992e7bee37efd8eede6a617be462d9e2693d ; python_version >= "3.11" and python_version < "3.12" and platform_system == "Linux" and platform_machine == "x86_64" and platform_python_implementation == "CPython"',
            'sapien @ https://github.com/5o1/SAPIEN/releases/download/3.1.0.dev0-concon.physx5.11.a6/sapien-3.1.0.dev0%2Bconcon.physx5.11.a6-cp312-cp312-manylinux_2_35_x86_64.whl#sha256=c8794e5eef877d245ef819402cce65e98ebf6d579c157201f2605cb316562c56 ; python_version >= "3.12" and python_version < "3.13" and platform_system == "Linux" and platform_machine == "x86_64" and platform_python_implementation == "CPython"',
        ],
        "mujoco": [
            'mujoco @ https://files.pythonhosted.org/packages/f9/db/360108471f993658d6a4f070fd521ace85d37a97a5c055144ac5a7eedfa3/mujoco-3.17.0-cp310-cp310-manylinux_2_27_x86_64.manylinux_2_28_x86_64.whl#sha256=0fa2b5731e2bee273e52e93fd3349d0b2651d2cb95ee30da0e7c5c1af1e6f125 ; python_version == "3.10" and platform_system == "Linux" and platform_machine == "x86_64"',
            'mujoco @ https://files.pythonhosted.org/packages/90/b8/1d1ccbee32bf9ffc26fe2f62207c4bae173c8791ee0da437c821c12a5c26/mujoco-3.17.0-cp311-cp311-manylinux_2_27_x86_64.manylinux_2_28_x86_64.whl#sha256=d66928d86a2d1b601bbaa4dc11db50214d17d5301bb8afd84721313b67ff0874 ; python_version == "3.11" and platform_system == "Linux" and platform_machine == "x86_64"',
        ],
        # External Isaac preview stack: Python 3.12, Isaac Sim 6.2.0, Isaac Lab 3.0.0,
        # compatible torch, and NVIDIA Linux driver >= 595.58.03 (NVIDIA-tested baseline).
        "isaac": [],
        "example": ["PyYAML>=6", "numpy>=1.24", "Pillow>=9", "transforms3d>=0.4"],
        "vdev": ['evdev>=1.6 ; platform_system == "Linux"'],
    },
    entry_points={
        "console_scripts": [
            "xbox-gamepad-physics=xbox_gamepad_physics.cli:main",
        ]
    },
)
