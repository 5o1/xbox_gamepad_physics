"""Build an immutable direct-input automatic collision meshbase review candidate.

The regeneration chain supplies version metadata and publishes with make_version /
publish_version. This maintainer entrypoint never runs during user builds.
"""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from xbox_gamepad_physics.asset_versions import AssetVersions
from xbox_gamepad_physics.builders.recipes.collision_meshbase import generate

DEFAULT_OUTPUT = ROOT / 'build/review/collision_meshbase'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--inputs', type=Path, default=ROOT,
                        help='checkout or input snapshot containing assets/xbox_one_s')
    parser.add_argument('--motion', type=Path,
                        help='override the generated motion contract for the Guide swept carve')
    args = parser.parse_args()
    versions = AssetVersions(args.inputs / 'assets/xbox_one_s')
    generate(args.output, inputs=args.inputs, versions=versions, motion=args.motion)


if __name__ == '__main__':
    main()
