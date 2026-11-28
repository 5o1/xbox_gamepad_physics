"""Maintainer-only direct-input P3 orchestration, with no GPL module imports.

User resource builds consume versioned meshes; they do not call this generator.
"""
from datetime import date
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
import trimesh

from xbox_gamepad_physics.asset_versions import publish_version
from .geometry import load_part, preprocess, select_components, obj_bytes
from .openings import opening_report
from .validity import validate_component

ROOT = Path(__file__).resolve().parents[4]
GENERATOR = 'scripts/build_collision_meshbase.py'
PART_BY_CONTROL = {
    'a': '00_A_Button_VISUAL_UNCALIBRATED', 'b': '01_B_Button_VISUAL_UNCALIBRATED',
    'left_shoulder': '02_Bumper_L_VISUAL_UNCALIBRATED', 'right_shoulder': '03_Bumper_R_VISUAL_UNCALIBRATED',
    'pair': '04_Connect_Button_VISUAL_UNCALIBRATED', 'shell': '05_Controller_Body_VISUAL_UNCALIBRATED',
    'dpad': '06_D-Pad_VISUAL_UNCALIBRATED', 'view': '07_Menu_L_VISUAL_UNCALIBRATED',
    'menu': '08_Menu_R_VISUAL_UNCALIBRATED', 'left_stick': '09_Stick_L_VISUAL_UNCALIBRATED',
    'right_stick': '10_Stick_R_VISUAL_UNCALIBRATED', 'left_trigger': '11_Trigger_L_VISUAL_UNCALIBRATED',
    'right_trigger': '12_Trigger_R_VISUAL_UNCALIBRATED', 'x': '13_X_Button_VISUAL_UNCALIBRATED',
    'guide': '14_XboxButton_VISUAL_UNCALIBRATED', 'y': '15_Y_Button_VISUAL_UNCALIBRATED',
}


def maintainer_command(tool=None):
    """The executable command shared by repair and recipe input discovery."""
    script = Path(tool) if tool is not None else ROOT / 'scripts/maintainer_tools/pymeshlab_repair.py'
    return [sys.executable, str(script)]


def _repair(piece, directory, tool):
    source, output, receipt = (directory / name for name in ('input.obj', 'output.obj', 'receipt.json'))
    source.write_bytes(obj_bytes(piece, precision=17))
    command = maintainer_command(tool) + ['--input', str(source), '--output', str(output), '--receipt', str(receipt)]
    try:
        subprocess.run(command, check=True, capture_output=True, text=True,
                       env={**os.environ, 'CUDA_VISIBLE_DEVICES': '', 'OMP_NUM_THREADS': '1'})
    except subprocess.CalledProcessError as error:
        raise RuntimeError(f'P3 maintainer tool failed ({error.returncode}): {error.stderr[-4000:]}') from error
    result = trimesh.load(output, process=False, force='mesh')
    trimesh.repair.fix_normals(result, multibody=True)
    return result, json.loads(receipt.read_text())


def build(output, visual, repair_tool=None):
    """Validate two independent repair runs before publishing any output directory.

    The chain owns make_version and the final version ID; standalone output is
    an immutable review candidate, exactly as required by regenerate_assets.
    """
    output, visual = Path(output).resolve(), Path(visual).resolve()
    tool = Path(maintainer_command(repair_tool)[1])
    if not tool.is_file():
        raise ValueError(f'maintainer-only P3 tool missing: {tool}; user builds consume frozen outputs')
    source = json.loads((visual / 'manifest.json').read_text())
    scale = source['meters_per_native_unit']
    if not isinstance(scale, (float, int)) or not np.isfinite(scale) or scale <= 0:
        raise ValueError('meters_per_native_unit must be finite and positive')
    parts = {part['name']: part for part in source['parts']}
    meshes = {name: load_part(visual, parts[part], scale) for name, part in PART_BY_CONTROL.items()}
    selected, selection = select_components(meshes)
    details = {'algorithm': 'A-2/P3', 'selection': selection,
               'parameters': {'weld_m': 1e-6, 'degeneracy_height_m': 1e-8,
                              'serialization_decimals_m': 9, 'repeat_runs': 2},
               'openings': opening_report(selected, meshes, selection), 'components': {}}
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.collision-meshbase-', dir=output.parent) as temporary:
        temporary = Path(temporary)
        staged = temporary / 'resource'
        (staged / 'meshes').mkdir(parents=True)
        paths = {}
        for name, shells in selected.items():
            payloads, receipts, metrics = [], [], []
            for repeat in range(2):
                repaired, receipts = [], []
                for index, piece in enumerate(shells):
                    directory = temporary / f'{name}-{repeat}-{index}'
                    directory.mkdir()
                    mesh, receipt = _repair(piece, directory, tool)
                    repaired.append(mesh)
                    receipts.append(receipt)
                if name in ("left_stick", "right_stick"):
                    repaired.sort(key=lambda mesh: -abs(mesh.volume))
                combined = trimesh.util.concatenate(repaired)
                combined = trimesh.Trimesh(np.round(combined.vertices, 9), combined.faces.copy(), process=False)
                metrics.append(validate_component(name, combined))
                payloads.append(obj_bytes(combined))
            if payloads[0] != payloads[1]:
                raise RuntimeError(f'{name}: deterministic byte gate failed across two P3 runs')
            relative = f'meshes/{name}.obj'
            (staged / relative).write_bytes(payloads[0])
            paths[name] = relative
            details['components'][name] = {**metrics[0], 'deterministic': True,
                'sha256': hashlib.sha256(payloads[0]).hexdigest(), 'repair': receipts}
            print(f'{name}: P3 topology/SAT/determinism PASS', flush=True)
        manifest = {'meshes': paths, 'derived_from': {'source': 'common/xbox_one_s/visual/manifest.json',
                    'generator': GENERATOR, 'date': date.today().isoformat()},
                    'license': source['license'], 'author': source['author'], 'source_url': source['source_url'],
                    'changes': 'Automatic all-primitives selection, 1 um weld, P3 repair and independent shell closure; '
                               'recess detail retained; no author face IDs or frozen geometry consumed.',
                    'previous_versions': [], 'coordinate_frame': 'simulation: (x,-z,y); Z up; -y toward grip ends',
                    'units': 'm', 'components': {name: selection['shell' if name == 'shell_front_plate' else name]['rule']
                                               for name in selected}}
        (staged / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        (staged / 'generation_details.json').write_text(json.dumps(details, indent=2) + '\n')
        (staged / 'README.md').write_text(
            '# Xbox One S automatic collision mesh base\n\n'
            'Generated from direct sim_visual geometry using all triangle primitives and A-2/P3. '
            'The body shell and front plate are area-ranked; ABXY use the largest capped-volume piece; '
            'stick body and grip ring remain separate overlapping closed shells.\n\n'
            'P3 retains decorative recess detail. The reviewed 2026-10-11 meshbase filled the underside '
            'connector recess; this version does not implement that fill policy. Occupied openings and '
            'openings closed only for watertightness are recorded separately in generation_details.json. '
            'Branched boundaries have unresolved occupancy and are reported explicitly.\n\n'
            'Two independent P3 runs must produce identical OBJ bytes. Every rounded output shell must '
            'be closed, manifold, consistently wound, outward, with zero frozen-test SAT pairs. '
            'These geometry gates do not establish contact-physics readiness or appearance approval.\n\n'
            'Model by BatonyRobson, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode). '
            'Package/orchestration code is MIT. The separate scripts/maintainer_tools/pymeshlab_repair.py '
            'program is GPL-3.0-or-later and uses PyMeshLab 2025.7.post1; users consume these versioned '
            'mesh outputs without running that tool. Regenerate with scripts/regenerate_assets.py.\n')
        publish_version(staged, output)
    return manifest
