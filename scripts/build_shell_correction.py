#!/usr/bin/env python3
"""Build one version of corrected author GLB with the pinned Blender toolchain."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from xbox_gamepad_physics.builders.shell_correction.build import main

if __name__ == "__main__":
    main()
