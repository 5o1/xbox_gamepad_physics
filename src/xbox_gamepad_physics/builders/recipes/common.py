"""Small shared recipe helpers; this file participates in every fingerprint."""
import importlib.metadata
import json
from pathlib import Path
import sys

from xbox_gamepad_physics.asset_versions import make_version

ROOT = Path(__file__).resolve().parents[4]


def package_versions(packages):
    return {'python': '.'.join(map(str, sys.version_info[:3])),
            **{name: importlib.metadata.version(name) for name in packages}}


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def finish(stage, output, *, generator, upstream, blobs, tools, parameters, identifier, fingerprint):
    """Write all shared files that form part of a generated version's output."""
    if not (output / 'README.md').is_file():
        (output / 'README.md').write_text(
            f'# Xbox One S {stage}\n\n'
            f'Automatically generated from `{json.dumps(upstream, sort_keys=True)}`. '
            'See version.json and manifest.json (or inventory.json) for generator, '
            'toolchain and file provenance. Model by BatonyRobson under '
            '[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode).\n\n'
            'This is a generated candidate, with no new appearance or contact-physics '
            'approval implied. Existing versions remain intact; select a version in '
            'resource_versions.json to roll back. Regenerate with '
            '`python3 scripts/regenerate_assets.py`.\n')
    write_json(output / 'generation_recipe.json', {
        'generator path': generator, 'generator git blob ids': blobs,
        'tool versions': tools, 'parameters': parameters, 'upstream versions': upstream,
    })
    make_version(output, stage, identifier, upstream, generator, tools,
                 'Automatically regenerated; no new visual/contact approval implied. '
                 'git_commit is null because source-only copies need not include Git metadata; '
                 'generation_recipe.json records the generator Git blob identities.',
                 fingerprint=fingerprint)
