"""CPU-node evidence commands for the version-store migration (no simulators)."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
from xbox_gamepad_physics.asset_versions import make_version


def rollback(root, output):
    from xbox_gamepad_physics.asset_versions import AssetVersions, publish_version
    from xbox_gamepad_physics.builders.common_collision import build_sdf
    from xbox_gamepad_physics.errors import ResourceError
    import tempfile
    assets = root / 'assets/xbox_one_s'
    config = json.loads((assets / 'resource_versions.json').read_text())
    config['resources']['collision_meshbase']['version'] = '2026-10-10'
    versions = AssetVersions(assets, config)
    old = versions.resolve('collision_meshbase')
    output.mkdir(parents=True, exist_ok=True)
    sdf = build_sdf(output / 'rollback_sdf', meshbase=old)
    source = old / json.loads((old / 'manifest.json').read_text())['meshes']['shell']
    built = output / 'rollback_sdf/shell_0.obj'
    report = {'rollback': {'selected': str(old), 'sdf_components': len(sdf),
                           'shell_bytes_equal': source.read_bytes() == built.read_bytes()}}
    try:
        versions.resolve('collision_coacd')
    except ResourceError as error:
        report['rollback']['incompatible_current_hulls'] = str(error)
    else:
        raise AssertionError('old meshbase must not silently use hulls of the new version')
    config['resources']['collision_meshbase']['version'] = ''
    report['latest'] = str(AssetVersions(assets, config).resolve('collision_meshbase'))
    with tempfile.TemporaryDirectory(dir=output) as directory:
        staged = Path(directory) / 'staged'
        staged.mkdir()
        (staged / 'fixture.txt').write_text('original\n')
        destination = Path(directory) / 'version'
        publish_version(staged, destination)
        publish_version(staged, destination)
        (staged / 'fixture.txt').write_text('different\n')
        try:
            publish_version(staged, destination)
        except ResourceError as error:
            report['never_overwrite'] = {'error': str(error), 'original_intact': (destination / 'fixture.txt').read_text() == 'original\n'}
        else:
            raise AssertionError('different content must fail')
    (output / 'g4.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


def consume_coacd(root, output):
    from xbox_gamepad_physics.asset_versions import AssetVersions
    from xbox_gamepad_physics.builders.common_collision import build
    versions = AssetVersions(root / 'assets/xbox_one_s')
    hulls = versions.resolve('collision_coacd')
    metadata = json.loads((hulls / 'manifest.json').read_text())
    assert 'collision_policy' in metadata
    assert all((hulls / entry['file']).is_file() for entry in metadata['components'].values())
    result = build(output / 'collision', meshbase=versions.resolve('collision_meshbase'), frozen=hulls)
    report = {'selected': str(hulls), 'components': len(result['components']),
              'hull_counts': {name: entry['hull_count'] for name, entry in result['components'].items()},
              'runtime_files_present': all((output / 'collision' / name).is_file() for name in result['required_files'])}
    (output / 'coacd-consumer.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


def corrected_scratch(root, output, dryrun):
    """Import the reviewer-provided GLB into a node-only diagnostic store."""
    import shutil
    assets = output / 'assets/xbox_one_s'
    shutil.copytree(root / 'assets/xbox_one_s', assets)
    data = assets / 'shell_correction_data/dryrun-import'
    data.mkdir(parents=True)
    shutil.copyfile(dryrun / 'correction/v10b_displacement.npz', data / 'v10b_displacement.npz')
    make_version(data, 'shell_correction_data', 'dryrun-import', {}, None, {},
                 'Imported reviewer-provided displacement for a scratch chain diagnostic only. '
                 'Generator commit, physical parameters and their uncertainties are not available here; '
                 'this import does not reproduce or validate session C correction generation.')
    corrected = assets / 'corrected_source/dryrun-import'
    corrected.mkdir(parents=True)
    shutil.copyfile(dryrun / 'correction/xbox_one_s_controllergamepad_animated.corrected.glb',
                    corrected / 'xbox_one_s_controllergamepad_animated.corrected.glb')
    make_version(corrected, 'corrected_source', 'dryrun-import',
                 {'source': 'upstream', 'shell_correction_data': 'dryrun-import'}, None, {},
                 'Imported reviewer-provided corrected GLB unchanged for a scratch chain diagnostic. '
                 'Creation date is this import date. Original generator commit and tool versions are unknown. '
                 'Full correction-stage provenance and implementation belong to session C.')
    config = json.loads((assets / 'resource_versions.json').read_text())
    config['resources']['corrected_source'] = {'version': 'dryrun-import'}
    config['resources']['shell_correction_data'] = {'version': 'dryrun-import'}
    (assets / 'resource_versions.json').write_text(json.dumps(config, indent=2) + '\n')


def rollback_coacd(root, output):
    """Exercise full backend rollback in a scratch copy with newly generated hulls."""
    from xbox_gamepad_physics.asset_versions import AssetVersions
    from xbox_gamepad_physics.builders.build_resources import build
    config_path = root / 'assets/xbox_one_s/resource_versions.json'
    original = config_path.read_bytes()
    config = json.loads(original)
    report = {}
    try:
        for label, pin in [('latest', ''), ('rollback', 'v0.2.0')]:
            config['resources']['collision_coacd'] = {'version': pin}
            config_path.write_text(json.dumps(config, indent=2) + '\n')
            chosen = AssetVersions(config_path.parent).resolve('collision_coacd')
            built = output / label
            build(built, inputs=root, backends=('robotwin',))
            stamp = json.loads((built / '.stamps/collision.json').read_text())
            report[label] = {'selected': str(chosen), 'output': str(built),
                             'receipt_hull_inputs': [key for key in stamp['fingerprint']['inputs'] if '/collision_coacd/' in key]}
    finally:
        config_path.write_bytes(original)
    (output / 'rollback-coacd.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


def migration_identity(baseline, root, output):
    assets = root / 'assets/xbox_one_s'
    old_assets = baseline / 'assets/xbox_one_s'
    mappings = [('source', 'source/upstream'), ('visual', 'static_visual/2026-10-08'),
                ('visual_meshbase', 'visual_meshbase/2026-10-16'),
                ('collision_meshbase', 'collision_meshbase/2026-10-11'),
                ('archive/collision_meshbase_2026-10-10', 'collision_meshbase/2026-10-10'),
                ('collision_coacd', 'collision_coacd/v0.2.0')]
    records = []
    for old, new in mappings:
        for path in sorted((old_assets / old).rglob('*')):
            if path.is_file():
                target = assets / new / path.relative_to(old_assets / old)
                records.append({'old': str(path.relative_to(baseline)), 'new': str(target.relative_to(root)),
                                'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                                'identical': path.read_bytes() == target.read_bytes()})
    report = {'passed': all(row['identical'] for row in records), 'files': records}
    output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'passed': report['passed'], 'files': len(records)}))
    return 0 if report['passed'] else 1


def regression_summary(main_log, branch_log, output):
    import re
    sys.path.insert(0, str(ROOT))
    from tests.acceptance import load_suite
    case_ids = [case.case_id for case in load_suite().cases]
    def skips(path):
        result, current, historical_index = {}, None, 0
        for line in path.read_text().splitlines():
            match = re.match(r'^(test_\S+ \([^\n)]+\)) \.\.\. (.*)$', line)
            if match:
                current, status = match.groups()
            else:
                status = line
            if status.startswith('skipped ') and current:
                name = current
                if 'test_historical_points_directions_steps_and_scores' in current:
                    name += f' [case={case_ids[historical_index]}]'
                    historical_index += 1
                result[name] = status.removeprefix('skipped ')
        return result
    a, b = skips(main_log), skips(branch_log)
    report = {'main_skips': a, 'branch_skips': b,
              'new_skips': {name: reason for name, reason in b.items() if name not in a},
              'removed_skips': {name: reason for name, reason in a.items() if name not in b}}
    output.write_text(json.dumps(report, indent=2) + '\n')
    lines = ['## G2 skip comparison', '',
             f'Main: {len(a)} skips; branch: {len(b)} skips; new: {len(report["new_skips"])}; removed: {len(report["removed_skips"])}.', '',
             '| Test | Main reason | Branch reason |', '|---|---|---|']
    for name in sorted(set(a) | set(b)):
        lines.append(f'| `{name}` | {a.get(name, "ran")} | {b.get(name, "ran")} |')
    output.with_suffix('.md').write_text('\n'.join(lines) + '\n')
    print(json.dumps({'main_skips': len(a), 'branch_skips': len(b), 'new_skips': len(report['new_skips'])}))


def source_scan(root, output):
    """Inventory every requested source hit without scanning generated trees."""
    import subprocess
    pattern = r'assets/xbox_one_s/visual|visual_meshbase|collision_meshbase|collision_coacd|archive/'
    result = subprocess.run(['rg', '-n', pattern, 'src', 'scripts', 'tests', 'examples', 'experiments'],
                            cwd=root, text=True, capture_output=True)
    if result.returncode not in (0, 1):
        raise RuntimeError(result.stderr)
    output.with_suffix('.txt').write_text(result.stdout)
    records = []
    for line in result.stdout.splitlines():
        path, number, content = line.split(':', 2)
        if path.startswith(('experiments/', 'scripts/archive/', 'tests/archive/')):
            disposition = 'Intentionally historical experiment/archive reference; unchanged.'
        elif '/build_data/' in path:
            disposition = 'Intentionally historical evidence/registry text; preserved for provenance and G1, not a live asset open.'
        elif path.endswith(('backends/common/appearance.py', 'backends/common/collision.py')):
            disposition = 'Intentionally stable provenance label; callers supply resolver-selected data.'
        elif path.endswith('builders/build_kinematics.py') or (path.endswith('builders/export_sim_visual_assets.py') and "'assets/xbox_one_s/" in content):
            disposition = 'Intentionally stable output provenance label for G1; actual reads resolve configured versions.'
        elif path.endswith('builders/build_resources.py') and 'if appearance_only' in content:
            disposition = 'Inactive graph placeholder; omitted from the appearance-only closure and never opened.'
        elif path.endswith('scripts/build_collision_meshbase.py') and '2026-10-10' in content:
            disposition = 'Fixed historical link to the migrated version directory.'
        elif path.endswith('scripts/build_visual_meshbase.py') and 'EXPERIMENT =' in content:
            disposition = 'Historical algorithm evidence locator; not a current asset input.'
        elif path.startswith('tests/'):
            disposition = 'Current resolver-based test/audit or synthetic/historical expected fixture; no legacy checkout open.'
        elif path.endswith('robotwin/diagnostics.py'):
            disposition = 'Filename diagnostic token only; no resource path selection.'
        else:
            disposition = 'Current versioned resource name, generator, or output filename; inputs use the resolver.'
        records.append({'path': path, 'line': int(number), 'content': content, 'disposition': disposition})
    records.sort(key=lambda row: (row['path'], row['line']))
    output.write_text(json.dumps(records, indent=2) + '\n')
    lines = ['## Requested repository-wide path scan', '',
             f'CPU-node scan of src/, scripts/, tests/, examples/ and experiments/: {len(records)} textual hits. '
             'Generated trees were not searched. No experiment file was edited.', '',
             '| Location | Disposition | Matched line |', '|---|---|---|']
    for row in records:
        content = row['content'].strip().replace('|', '&#124;').replace('`', '&#96;')
        lines.append(f'| {row["path"]}:{row["line"]} | {row["disposition"]} | `{content}` |')
    output.with_suffix('.md').write_text('\n'.join(lines) + '\n')
    print(json.dumps({'hits': len(records), 'output': str(output)}))


def migrate(root):
    assets = root / 'assets/xbox_one_s'
    rows = [
        ('source', 'upstream', {}, None, {}, None),
        ('static_visual', '2026-10-08', {'source': 'upstream'}, 'scripts/export_xbox_one_s_visual_parts.py', {'blender': '4.5.9', 'gltf_addon': None}, '2026-10-08'),
        ('visual_meshbase', '2026-10-16', {'static_visual': '2026-10-08'}, 'scripts/build_visual_meshbase.py', {'python': None, 'numpy': None, 'Pillow': None}, '2026-10-16'),
        ('collision_meshbase', '2026-10-10', {'visual_meshbase': '2026-10-16'}, 'scripts/build_collision_meshbase.py', {'python': None, 'trimesh': None}, '2026-10-10'),
        ('collision_meshbase', '2026-10-11', {'visual_meshbase': '2026-10-16'}, 'scripts/build_collision_meshbase.py', {'python': None, 'trimesh': None}, '2026-10-11'),
        ('collision_coacd', 'v0.2.0', {'collision_meshbase': '2026-10-11'}, 'src/xbox_gamepad_physics/builders/maintainer_coacd.py', {'coacd': '1.0.14'}, None),
    ]
    for name, version, upstream, generator, tools, created in rows:
        path = assets / name / version
        notes = ('Migration only: original snapshot files are unchanged. Metadata comes from the existing inventory, manifest and README. '
                 'Null generator commit/tool versions/creation date mean not recorded in surviving evidence; no simulator defaults were inferred.')
        if name == 'source':
            notes += ' Original upstream author GLB by BatonyRobson, CC BY 4.0; no local generator or creation date is recorded.'
        if name == 'static_visual':
            notes += ' Blender 4.5.9 is documented by the material-validation toolchain; historical glTF add-on revision is not recorded.'
        if name == 'collision_meshbase':
            notes += (' The visual_meshbase link is a retrospective dependency registration to the unchanged STATIC_VISUAL ancestor, '
                      'not a claim that the later 2026-10-16 face-group split existed on the collision creation date. '
                      'Historical generator commit is 9bf91a3 for 2026-10-10 per the archive README; full SHA is not recorded there.')
        metadata = make_version(path, name, version, upstream, generator, tools, notes, created=created)
        metadata['created'] = created
        if name == 'collision_meshbase' and version == '2026-10-10':
            metadata['generator']['git_commit'] = '9bf91a3'
        (path / 'version.json').write_text(json.dumps(metadata, indent=2) + '\n')


def compare(left, right, output):
    def files(root):
        return {p.relative_to(root).as_posix(): p for p in root.rglob('*') if p.is_file() and 'inputs' not in p.relative_to(root).parts}
    a, b = files(left), files(right)
    excluded = []
    differences = []
    identical = 0
    for name in sorted(set(a) | set(b)):
        if name.startswith('.stamps/'):
            excluded.append({'file': name, 'reason': 'private build receipt contains generator hashes and input paths; not a resource output'})
            continue
        if name not in a or name not in b:
            differences.append({'file': name, 'reason': 'missing in ' + ('baseline' if name not in a else 'branch')})
        elif a[name].read_bytes() == b[name].read_bytes():
            identical += 1
        else:
            av, bv = a[name].read_bytes(), b[name].read_bytes()
            differences.append({'file': name, 'left_sha256': hashlib.sha256(av).hexdigest(), 'right_sha256': hashlib.sha256(bv).hexdigest()})
    report = {'left': str(left), 'right': str(right), 'identical_files': identical, 'differences': differences, 'excluded': excluded, 'passed': not differences}
    output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return 0 if not differences else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    migration = sub.add_parser('migration-metadata')
    migration.add_argument('--root', type=Path, default=ROOT)
    comparison = sub.add_parser('compare-builds')
    comparison.add_argument('--left', type=Path, required=True)
    comparison.add_argument('--right', type=Path, required=True)
    comparison.add_argument('--output', type=Path, required=True)
    demo = sub.add_parser('rollback-demo')
    demo.add_argument('--root', type=Path, default=ROOT)
    demo.add_argument('--output', type=Path, required=True)
    consumer = sub.add_parser('coacd-consumer')
    consumer.add_argument('--root', type=Path, required=True)
    consumer.add_argument('--output', type=Path, required=True)
    corrected = sub.add_parser('prepare-corrected-scratch')
    corrected.add_argument('--root', type=Path, default=ROOT)
    corrected.add_argument('--output', type=Path, required=True)
    corrected.add_argument('--dryrun', type=Path, required=True)
    hull_rollback = sub.add_parser('rollback-coacd')
    hull_rollback.add_argument('--root', type=Path, required=True)
    hull_rollback.add_argument('--output', type=Path, required=True)
    audit = sub.add_parser('migration-identity')
    audit.add_argument('--baseline', type=Path, required=True)
    audit.add_argument('--root', type=Path, default=ROOT)
    audit.add_argument('--output', type=Path, required=True)
    summary = sub.add_parser('regression-summary')
    summary.add_argument('--main-log', type=Path, required=True)
    summary.add_argument('--branch-log', type=Path, required=True)
    summary.add_argument('--output', type=Path, required=True)
    scan = sub.add_parser('source-path-scan')
    scan.add_argument('--root', type=Path, default=ROOT)
    scan.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'migration-metadata':
        migrate(args.root)
        return 0
    if args.command == 'rollback-demo':
        rollback(args.root, args.output)
        return 0
    if args.command == 'coacd-consumer':
        args.output.mkdir(parents=True, exist_ok=True)
        consume_coacd(args.root, args.output)
        return 0
    if args.command == 'prepare-corrected-scratch':
        corrected_scratch(args.root, args.output, args.dryrun)
        return 0
    if args.command == 'rollback-coacd':
        args.output.mkdir(parents=True, exist_ok=True)
        rollback_coacd(args.root.resolve(), args.output.resolve())
        return 0
    if args.command == 'migration-identity':
        return migration_identity(args.baseline, args.root, args.output)
    if args.command == 'regression-summary':
        regression_summary(args.main_log, args.branch_log, args.output)
        return 0
    if args.command == 'source-path-scan':
        source_scan(args.root, args.output)
        return 0
    return compare(args.left, args.right, args.output)

if __name__ == '__main__':
    raise SystemExit(main())
