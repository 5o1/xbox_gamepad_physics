"""Build an immutable direct-input automatic collision meshbase review candidate.

The regeneration chain supplies version metadata and publishes with make_version /
publish_version. This maintainer entrypoint never runs during user builds.
"""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from xbox_gamepad_physics.builders.collision_meshbase_auto import build, load_part as _load_part

DEFAULT_OUTPUT = ROOT / 'build/review/collision_meshbase'
VISUAL_REL = 'build/resources/common/xbox_one_s/visual'
MOTION_REL = 'build/resources/common/xbox_one_s/motion/full_controls.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--visual', type=Path, default=ROOT / VISUAL_REL)
    parser.add_argument('--motion', type=Path, default=ROOT / MOTION_REL,
                        help='motion contract whose Guide joint defines the carved swept range')
    args = parser.parse_args()
    build(args.output, args.visual, motion=args.motion)


if __name__ == '__main__':
    main()
