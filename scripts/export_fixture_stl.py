"""Export source or corrected-source GLB fixture STLs; see --help."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from xbox_gamepad_physics.builders.fixture_stl import main

if __name__ == "__main__":
    main()
