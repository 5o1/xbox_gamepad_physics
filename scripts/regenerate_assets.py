#!/usr/bin/env python3
"""Orchestrate immutable maintainer generations using stage-owned recipes.

User builds never call this command. Recipe/code/tool fingerprints determine
reuse; generic orchestration and config/report formatting are not stage inputs.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib
import importlib.metadata
import importlib.util
import inspect
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from xbox_gamepad_physics.asset_versions import (
    AssetVersions, DEPENDENCIES, find_version_by_fingerprint, publish_version, version_id,
)
from xbox_gamepad_physics.errors import ResourceError
from xbox_gamepad_physics.builders.recipes import common as shared_recipe

# Maintainers pass --blender or set BLENDER; never record one machine's install path.
BLENDER = Path(os.environ.get('BLENDER') or shutil.which('blender') or 'blender')
STAGES = ('shell_textures', 'static_visual', 'visual_meshbase', 'collision_meshbase', 'collision_coacd')


def recipe_available(stage):
    return importlib.util.find_spec('xbox_gamepad_physics.builders.recipes.' + stage) is not None


def recipe(stage):
    if stage not in STAGES:
        raise ValueError(f'unknown generation stage: {stage}')
    if not recipe_available(stage):
        raise ResourceError(f'{stage}: stage implementation missing: '
                            f'src/xbox_gamepad_physics/builders/recipes/{stage}.py')
    return importlib.import_module('xbox_gamepad_physics.builders.recipes.' + stage)


GENERATORS = {stage: recipe(stage).GENERATOR for stage in STAGES if recipe_available(stage)}


def git_blob(path):
    content = path.read_bytes()
    return hashlib.sha1(b'blob ' + str(len(content)).encode() + b'\0' + content).hexdigest()


def stage_builders(stage):
    return recipe(stage).builders()


def generator_files(stage):
    """Inventory the recipe's source inputs and exclude interpreter caches."""
    current = recipe(stage)
    recipe_root = Path(shared_recipe.__file__).resolve().parent
    paths = {ROOT / GENERATORS[stage], Path(current.__file__).resolve(),
             Path(shared_recipe.__file__).resolve()}
    if hasattr(current, 'SOURCES'):
        for relative in current.SOURCES:
            path = ROOT / relative
            if path.is_dir():
                paths.update(file for file in path.rglob('*') if file.is_file()
                             and '__pycache__' not in file.parts and file.suffix not in {'.pyc', '.pyo'})
            else:
                paths.add(path)
        return tuple(sorted(paths))
    for builder in stage_builders(stage):
        module = inspect.getmodule(builder)
        if module.__package__:
            package = importlib.import_module(module.__package__)
            directory = Path(package.__file__).resolve().parent
            paths.update(path for path in directory.rglob('*')
                         if path.is_file() and '__pycache__' not in path.parts
                         and path.suffix not in {'.pyc', '.pyo'}
                         and recipe_root not in path.parents)
        else:
            paths.add(Path(inspect.getfile(builder)).resolve())
        command_factory = getattr(module, 'maintainer_command', None)
        if command_factory is not None:
            paths.update(Path(argument).resolve() for argument in command_factory()
                         if Path(argument).suffix == '.py')
    return tuple(sorted(paths))


def generator_blobs(stage):
    return {path.relative_to(ROOT).as_posix(): git_blob(path) for path in generator_files(stage)}


def tool_versions(stage, blender):
    return recipe(stage).tools(blender)


def write_config(path, config):
    path.write_text(json.dumps(config, indent=2) + '\n')


def regeneration_stages(through):
    if through is None:
        return STAGES
    selected = {through}
    for stage in reversed(STAGES):
        if stage in selected:
            selected.update(DEPENDENCIES[stage])
            if stage == 'static_visual':
                # Static export uses the shell texture stage when enabled.
                selected.add('shell_textures')
    return tuple(stage for stage in STAGES if stage in selected)


def regenerate(asset_root: Path, work_dir: Path, *, blender: Path = BLENDER,
               force: bool = False, through: str | None = None,
               update_config: bool = False, force_resource: str | None = None):
    asset_root, work_dir = asset_root.resolve(), work_dir.resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    initial = json.loads((asset_root / 'resource_versions.json').read_text())
    report = {'asset_root': str(asset_root), 'stages': [], 'disabled_stages': [], 'failure': None}
    with tempfile.TemporaryDirectory(prefix='chain-', dir=work_dir) as directory:
        inputs = Path(directory) / 'inputs'
        working = inputs / 'assets/xbox_one_s'
        working.mkdir(parents=True)
        for child in asset_root.iterdir():
            if child.name != 'resource_versions.json':
                (working / child.name).symlink_to(child, target_is_directory=child.is_dir())
        config = json.loads(json.dumps(initial))
        config_path = working / 'resource_versions.json'
        write_config(config_path, config)
        for stage in regeneration_stages(through):
            started = time.perf_counter()
            try:
                versions = AssetVersions(working)
                if stage == 'shell_textures':
                    try:
                        supplied = versions.resolve(stage)
                    except ResourceError as error:
                        if not recipe_available(stage):
                            raise ResourceError(
                                f'{stage}: stage implementation missing: '
                                f'src/xbox_gamepad_physics/builders/recipes/{stage}.py; '
                                f'no compatible supplied input: {error}') from error
                    else:
                        if supplied is None:
                            report['disabled_stages'].append(stage)
                            print(f'{stage}: disabled', flush=True)
                            if stage == through:
                                break
                            continue
                        if not recipe_available(stage):
                            config.setdefault('resources', {})[stage] = {'version': supplied.name}
                            write_config(config_path, config)
                            report['stages'].append({'resource': stage, 'version': supplied.name,
                                                    'upstream': versions.upstream(stage),
                                                    'action': 'reuse supplied input'})
                            print(f'{stage}: reuse supplied input: {supplied.name}', flush=True)
                            if stage == through:
                                break
                            continue
                upstream = versions.upstream(stage)
                current = recipe(stage)
                tools = tool_versions(stage, blender)
                parameters = current.parameters()
                blobs = generator_blobs(stage)
                identifier = version_id(current.GENERATOR, blobs, tools, parameters, upstream)
                fingerprint = identifier.rsplit('-', 1)[1]
                destination = asset_root / stage / identifier
                selected = find_version_by_fingerprint(asset_root, stage, fingerprint)
                if selected is not None:
                    action = 'reuse fingerprint'
                    run = {}
                else:
                    with tempfile.TemporaryDirectory(prefix=stage + '-', dir=work_dir) as temporary:
                        output = Path(temporary) / 'resource'
                        run = current.generate(output, asset_root=working, inputs=inputs,
                                               versions=versions, blender=blender) or {}
                        # Standalone maintainer builders may return the output
                        # path; only mapping results contain per-run metadata.
                        if isinstance(run, Path):
                            run = {}
                        shared_recipe.finish(
                            stage, output, generator=current.GENERATOR, upstream=upstream,
                            blobs=blobs, tools=tools, parameters=parameters,
                            identifier=identifier, fingerprint=fingerprint)
                        selected = publish_version(output, destination)
                    action = 'generated'
                if not (working / stage).exists():
                    (working / stage).symlink_to(asset_root / stage, target_is_directory=True)
                config.setdefault('resources', {})[stage] = {'version': selected.name}
                write_config(config_path, config)
                report['stages'].append({'resource': stage, 'version': selected.name,
                                         'upstream': upstream, 'action': action,
                                         'run': {'wall_s': time.perf_counter() - started, **run}})
                print(f'{stage}: {action}: {selected.name}', flush=True)
                if stage == through:
                    break
            except Exception as error:
                report['failure'] = {'resource': stage, 'type': type(error).__name__, 'message': str(error)}
                report['resolved_config'] = config
                write_config(work_dir / 'regeneration_report.json', report)
                print(f'Regeneration stopped at {stage}: {type(error).__name__}: {error}. '
                      'Downstream resources were not generated and the input config was not changed.',
                      file=sys.stderr, flush=True)
                raise
        report['resolved_config'] = config
        if update_config:
            write_config(asset_root / 'resource_versions.json', config)
        write_config(work_dir / 'regeneration_report.json', report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset-root', type=Path, default=ROOT / 'assets/xbox_one_s')
    parser.add_argument('--work-dir', type=Path, default=ROOT / 'build/regeneration')
    parser.add_argument('--blender', type=Path, default=BLENDER)
    parser.add_argument('--force', action='store_true', help='compatibility option; current recipes are checked by default')
    parser.add_argument('--force-resource', choices=STAGES, help='compatibility option; matching fingerprints remain reusable')
    parser.add_argument('--through', choices=STAGES, help='regenerate a stage and its ancestors; default: all stages')
    parser.add_argument('--update-config', action='store_true', help='pin completed outputs after the requested chain succeeds')
    args = parser.parse_args()
    try:
        regenerate(**vars(args))
    except Exception:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
