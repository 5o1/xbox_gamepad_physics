"""Run the real appearance chain under two fake metadata dates on the CPU node."""
from datetime import date
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'scripts'))
import regenerate_assets
from xbox_gamepad_physics import asset_versions


def run(output):
    output.mkdir(parents=True, exist_ok=False)
    assets = output / 'assets/xbox_one_s'
    assets.mkdir(parents=True)
    shutil.copytree(ROOT / 'assets/xbox_one_s/source', assets / 'source')
    shutil.copyfile(ROOT / 'assets/xbox_one_s/resource_versions.json', assets / 'resource_versions.json')
    def state():
        return {path.relative_to(assets).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                for path in assets.rglob('*') if path.is_file()}
    results = []
    for day in (date(2026, 11, 28), date(2026, 11, 29)):
        with mock.patch.object(asset_versions, 'date') as clock:
            clock.today.return_value = day
            results.append(regenerate_assets.regenerate(
                assets, output / day.isoformat(), force=True, through='visual_meshbase'))
        if len(results) == 1:
            first_state = state()
    first, second = results
    assert [entry['version'] for entry in first['stages']] == [entry['version'] for entry in second['stages']]
    assert all(entry['action'] == 'reuse fingerprint' for entry in second['stages'])
    assert first_state == state(), 'second-day generation changed resource files'
    records = {}
    for entry in first['stages']:
        directory = assets / entry['resource'] / entry['version']
        metadata = json.loads((directory / 'version.json').read_text())
        assert metadata['fingerprint'] == entry['version'].rsplit('-', 1)[1]
        assert metadata['created'] == '2026-11-28'
        assert len(list(directory.parent.iterdir())) == 1
        records[entry['resource']] = {'version': entry['version'], 'fingerprint': metadata['fingerprint'],
                                      'version_directories': 1}
    result = {'passed': True, 'first_date': '2026-11-28', 'second_date': '2026-11-29',
              'first_stages': first['stages'], 'second_stages': second['stages'],
              'files_unchanged': True, 'resources': records}
    (output / 'fingerprint-days.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='new node-only scratch directory')
    run(parser.parse_args().output.resolve())
