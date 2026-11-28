#!/usr/bin/env python3
"""Build a CPU shell-texture scratch version with pinned Blender 4.5.9."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from xbox_gamepad_physics.builders.shell_textures.build import main

if __name__ == '__main__':
    main()
