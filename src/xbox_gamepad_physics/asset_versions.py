"""Versioned asset selection and immutable maintainer publication.

Hashes in version.json describe provenance. Resolution checks declared dependency
versions and input validity, never file hashes or historical approval flags.
"""
from __future__ import annotations

from datetime import date
import hashlib
import json
from pathlib import Path
import shutil

from .errors import ResourceError

DEPENDENCIES = {
    'source': (), 'shell_correction_data': (),
    'corrected_source': ('source', 'shell_correction_data'),
    'shell_textures': ('corrected_source', 'shell_correction_data'),
    'static_visual': ('corrected_source',),
    'visual_meshbase': ('static_visual',),
    'collision_meshbase': ('visual_meshbase',),
    'collision_coacd': ('collision_meshbase',),
}
REGENERATE = 'python3 scripts/regenerate_assets.py'


def load_config(asset_root: Path, config=None) -> dict:
    if isinstance(config, dict):
        value = config
    else:
        path = Path(config) if config is not None else Path(asset_root) / 'resource_versions.json'
        try:
            value = json.loads(path.read_text())
        except (OSError, ValueError) as error:
            raise ResourceError(f'cannot load asset versions {path}: {error}') from error
    if not isinstance(value, dict) or value.get('schema_version') != 1 or not isinstance(value.get('resources'), dict):
        raise ResourceError('asset version config requires schema_version=1 and a resources object')
    return value


def _component(value: str) -> str:
    if not isinstance(value, str) or not value or value in ('.', '..') or '/' in value or '\\' in value:
        raise ResourceError(f'invalid resource/version component: {value!r}')
    return value


class AssetVersions:
    def __init__(self, asset_root: Path, config=None):
        self.root = Path(asset_root)
        self.config = load_config(self.root, config)
        self._resolved = {}

    def upstream(self, name: str) -> dict[str, str]:
        if name not in DEPENDENCIES:
            raise ResourceError(f'unknown asset resource: {name}')
        dependencies = DEPENDENCIES[name]
        if name == 'static_visual':
            if self.resolve('shell_textures') is not None:
                dependencies = ('shell_textures',)
            elif self.resolve('corrected_source') is not None:
                dependencies = ('corrected_source',)
            else:
                dependencies = ('source',)
        result = {}
        for dependency in dependencies:
            path = self.resolve(dependency)
            result[dependency] = path.name if path is not None else 'none'
        return result

    def _metadata(self, path: Path, name: str) -> dict:
        if not (path / 'version.json').is_file():
            raise ResourceError(f'missing input {name}/{path.name}: {path}/version.json')
        try:
            value = json.loads((path / 'version.json').read_text())
        except (OSError, ValueError) as error:
            raise ResourceError(f'invalid asset version {path}: {error}') from error
        if value.get('schema_version') != 1 or value.get('resource') != name or value.get('version') != path.name or not isinstance(value.get('upstream'), dict):
            raise ResourceError(f'invalid version metadata: {path}/version.json')
        return value

    def resolve(self, name: str) -> Path | None:
        if name in self._resolved:
            return self._resolved[name]
        if name not in DEPENDENCIES:
            raise ResourceError(f'unknown asset resource: {name}')
        entry = self.config['resources'].get(name, {})
        if entry is None:
            entry = {}
        if not isinstance(entry, dict):
            raise ResourceError(f'{name}: expected an object containing version')
        pin = entry.get('version')
        if pin is not None and not isinstance(pin, str):
            raise ResourceError(f'{name}: version must be a string or null')
        if name == 'corrected_source' and pin == 'none':
            self._resolved[name] = None
            return None
        if name == 'shell_textures' and (pin == 'none' or self.resolve('corrected_source') is None):
            self._resolved[name] = None
            return None
        expected = self.upstream(name)
        if pin:
            path = self.root / name / _component(pin)
            metadata = self._metadata(path, name)
            if metadata['upstream'] != expected:
                details = ', '.join(f'{key}: recorded={metadata["upstream"].get(key)!r}, resolved={expected.get(key)!r}' for key in sorted(set(expected) | set(metadata['upstream'])))
                raise ResourceError(f'incompatible {name}/{pin}: {details}; run {REGENERATE}')
        else:
            candidates = []
            folder = self.root / name
            if folder.is_dir():
                for path in folder.iterdir():
                    if path.is_dir() and (path / 'version.json').is_file():
                        metadata = self._metadata(path, name)
                        if metadata['upstream'] == expected:
                            candidates.append((metadata.get('created') or '', path.name, path))
            if not candidates:
                raise ResourceError(f'no compatible latest {name} for upstream {expected}; run {REGENERATE}')
            path = max(candidates)[2]
        self._resolved[name] = path
        return path

    def resolve_all(self) -> dict[str, Path | None]:
        for name in DEPENDENCIES:
            if name == 'shell_correction_data' and name not in self.config['resources'] and not (self.root / name).is_dir():
                continue
            if name == 'shell_correction_data' and self.config['resources'].get('corrected_source', {}).get('version') == 'none':
                continue
            self.resolve(name)
        return dict(self._resolved)


def resolve_asset(asset_root: Path, name: str) -> Path:
    path = AssetVersions(asset_root).resolve(name)
    if path is None:
        raise ResourceError(f'{name} is disabled')
    return path


def selected_source(asset_root: Path) -> Path:
    versions = AssetVersions(asset_root)
    return (versions.resolve('shell_textures') or versions.resolve('corrected_source')
            or versions.resolve('source'))


def version_id(generator: str, generator_blob_ids: dict, tools: dict, parameters: dict,
               upstream: dict, created=None) -> str:
    payload = {'generator path': generator, 'generator git blob ids': generator_blob_ids,
               'tool versions': tools, 'parameters': parameters, 'upstream versions': upstream}
    canonical = json.dumps(payload, sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False)
    return f'{created or date.today().isoformat()}-{hashlib.sha256(canonical.encode()).hexdigest()[:8]}'


def find_version_by_fingerprint(asset_root: Path, resource: str, fingerprint: str) -> Path | None:
    """Reuse the oldest recorded matching generation, independently of its date."""
    matches = []
    for record in (Path(asset_root) / resource).glob('*/version.json'):
        value = json.loads(record.read_text())
        if value.get('fingerprint') == fingerprint:
            if value.get('resource') != resource or value.get('version') != record.parent.name:
                raise ResourceError(f'invalid version metadata: {record}')
            matches.append((value.get('created') or '', record.parent.name, record.parent))
    return min(matches)[2] if matches else None


def make_version(staged: Path, resource: str, version: str, upstream: dict,
                 generator: str, tools: dict, notes: str, created=None, git_commit=None,
                 fingerprint=None):
    staged = Path(staged)
    value = {'schema_version': 1, 'resource': resource, 'version': version,
             'created': created or date.today().isoformat(),
             'fingerprint': fingerprint,
             'generator': {'path': generator, 'git_commit': git_commit},
             'tools': tools, 'upstream': upstream,
             'files': {p.relative_to(staged).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in sorted(staged.rglob('*')) if p.is_file() and p.name != 'version.json'},
             'notes': notes}
    if fingerprint is None:
        value['fingerprint_reason'] = 'Migrated or imported snapshot; no generator input fingerprint was recorded.'
    (staged / 'version.json').write_text(json.dumps(value, indent=2) + '\n')
    return value


def publish_version(staged: Path, destination: Path) -> Path:
    staged, destination = Path(staged), Path(destination)
    if destination.exists():
        def content(root):
            return {p.relative_to(root).as_posix(): p.read_bytes() for p in root.rglob('*') if p.is_file()}
        if content(staged) != content(destination):
            raise ResourceError(f'never overwrite: existing version {destination} has different content')
        return destination
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        # mkdir reserves a version id even when another maintainer publishes concurrently.
        destination.mkdir()
    except FileExistsError:
        return publish_version(staged, destination)
    try:
        shutil.copytree(staged, destination, dirs_exist_ok=True)
    except BaseException:
        shutil.rmtree(destination)
        raise
    return destination
