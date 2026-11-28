"""Blender static-visual recipe and pinned import toolchain."""
import json
import os
import subprocess

from .common import ROOT, package_versions

GENERATOR = 'scripts/export_xbox_one_s_visual_parts.py'


def parameters():
    return {'frame': 0, 'disable_bone_shape': True}


def builders():
    # This script executes inside Blender and must not be imported here.
    return ()


def tools(blender):
    expression = ("import bpy, io_scene_gltf2, json; "
                  "print('XGP_TOOLCHAIN=' + json.dumps({'blender': '.'.join(map(str, bpy.app.version)), "
                  "'gltf_addon': '.'.join(map(str, io_scene_gltf2.bl_info['version']))}))")
    output = subprocess.check_output(
        [str(blender), '--background', '--python-exit-code', '1', '--python-expr', expression],
        text=True, env={**os.environ, 'CUDA_VISIBLE_DEVICES': ''})
    record = next(line.split('=', 1)[1] for line in output.splitlines() if line.startswith('XGP_TOOLCHAIN='))
    versions = {**package_versions(()), **json.loads(record)}
    if versions['blender'] != '4.5.9' or versions['gltf_addon'] != '4.5.51':
        raise ValueError(f'requires Blender 4.5.9 and glTF add-on 4.5.51; found {versions}')
    return versions


def generate(output, *, asset_root, blender, **_):
    command = [str(blender), '--background', '--python-exit-code', '1',
               '--python', str(ROOT / GENERATOR), '--', '--asset-root', str(asset_root), '--output', str(output)]
    subprocess.run(command, check=True, cwd=ROOT, env={**os.environ, 'CUDA_VISIBLE_DEVICES': ''})
