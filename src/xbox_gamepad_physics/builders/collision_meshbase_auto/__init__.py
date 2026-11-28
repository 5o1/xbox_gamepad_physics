# SPDX-License-Identifier: MIT
"""Maintainer-only direct-input P1e repair, implemented entirely in MIT code.

User resource builds consume versioned meshes; they do not call this generator.
"""
import hashlib
import json
from pathlib import Path
import tempfile
import time

import numpy as np
import trimesh

from xbox_gamepad_physics.asset_versions import publish_version
from .geometry import load_part, preprocess, select_components, serialization_gate
from .openings import opening_report
from .validity import validate_component
from .repair import repair, MAX_SAT_PASSES, ADJACENCY_RINGS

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


def build(output, visual, *, run_report=None):
    """Validate two independent repair runs before publishing any output directory.

    The chain owns make_version and the final version ID; standalone output is
    an immutable review candidate, exactly as required by regenerate_assets.
    """
    output, visual = Path(output).resolve(), Path(visual).resolve()
    if run_report is not None:
        run_report['components'] = {}
    source = json.loads((visual / 'manifest.json').read_text())
    scale = source['meters_per_native_unit']
    if not isinstance(scale, (float, int)) or not np.isfinite(scale) or scale <= 0:
        raise ValueError('meters_per_native_unit must be finite and positive')
    parts = {part['name']: part for part in source['parts']}
    meshes = {name: load_part(visual, parts[part], scale) for name, part in PART_BY_CONTROL.items()}
    selected, selection = select_components(meshes)
    details = {'algorithm': 'A-5/P1e', 'license': 'MIT', 'selection': selection,
               'parameters': {'weld_m': 1e-6, 'degeneracy_height_m': 1e-8,
                              'serialization_decimals_m': 9, 'repeat_runs': 2,
                              'quantization': 'Python round(float(value), 9) immediately after weld/cleanup',
                              'max_sat_passes': MAX_SAT_PASSES, 'adjacency_rings': list(ADJACENCY_RINGS)},
               'openings': opening_report(selected, meshes, selection), 'components': {}}
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.collision-meshbase-', dir=output.parent) as temporary:
        temporary = Path(temporary)
        staged = temporary / 'resource'
        (staged / 'meshes').mkdir(parents=True)
        paths = {}
        for name, shells in selected.items():
            component_started = time.perf_counter()
            payloads, receipts, metrics, serialization, times = [], [], [], [], []
            for repeat in range(2):
                started = time.perf_counter()
                repaired, receipts = [], []
                for piece in shells:
                    mesh, receipt = repair(piece.copy())
                    trimesh.repair.fix_normals(mesh, multibody=True)
                    repaired.append(mesh)
                    receipts.append(receipt)
                combined = trimesh.util.concatenate(repaired)
                parsed, payload, audit = serialization_gate(name, combined)
                serialization.append(audit)
                metrics.append(validate_component(name, parsed))
                payloads.append(payload)
                times.append(time.perf_counter() - started)
            if payloads[0] != payloads[1]:
                raise RuntimeError(f'{name}: deterministic byte gate failed across two P1e runs')
            relative = f'meshes/{name}.obj'
            (staged / relative).write_bytes(payloads[0])
            paths[name] = relative
            details['components'][name] = {**metrics[0], 'deterministic': True,
                'sha256': hashlib.sha256(payloads[0]).hexdigest(), 'repair': receipts,
                'serialization': serialization, 'idempotent': True}
            timing = {'repeat_wall_s': times, 'component_wall_s': time.perf_counter() - component_started}
            if run_report is not None:
                run_report['components'][name] = timing
            print(f'{name}: run timings {json.dumps(timing)}', flush=True)
            print(f'{name}: P1e topology/SAT/serialization/determinism PASS', flush=True)
        manifest = {'meshes': paths, 'derived_from': {'source': 'common/xbox_one_s/visual/manifest.json',
                    'generator': GENERATOR},
                    'license': source['license'], 'author': source['author'], 'source_url': source['source_url'],
                    'changes': 'Automatic all-primitives selection, 1 um weld, scalar-grid P1e repair and independent shell closure; '
                               'recess detail retained; no author face IDs or frozen geometry consumed.',
                    'previous_versions': [], 'coordinate_frame': 'simulation: (x,-z,y); Z up; -y toward grip ends',
                    'units': 'm', 'components': {name: selection['shell' if name == 'shell_front_plate' else name]['rule']
                                               for name in selected}}
        (staged / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        (staged / 'generation_details.json').write_text(json.dumps(details, indent=2) + '\n')
        (staged / 'README.md').write_text(
            '# Xbox One S automatic collision mesh base\n\n'
            'Generated from direct sim_visual geometry using all triangle primitives and A-5/P1e. '
            'The body shell and front plate are area-ranked; ABXY use the largest capped-volume piece; '
            'stick body and grip ring remain separate overlapping closed shells.\n\n'
            'P1e uses zero-displacement pinch splitting, minimum-area DP caps, and at most six '
            'SAT repair passes with adjacency rings 1,2,3,3,3,3. Scalar Python round(value,9) '
            'runs immediately after the unchanged weld/cleanup and before piece selection. '
            'No post-quantization weld, smoothing or centroid-fan repair is used.\n\n'
            'Decorative recess detail is not systematically removed. The reviewed 2026-10-11 meshbase filled the underside '
            'connector recess; this version does not implement that fill policy. Occupied openings and '
            'openings closed only for watertightness are recorded separately in generation_details.json. '
            'Branched boundaries have unresolved occupancy and are reported explicitly.\n\n'
            'Two independent P1e runs must produce identical OBJ bytes. Raw repair coordinates '
            'must match manually parsed output float64 bytes, including sign-zero; serialization '
            'must be idempotent. Every parsed output shell must '
            'be closed, manifold, consistently wound, outward, with zero frozen-test SAT pairs. '
            'These geometry gates do not establish contact-physics readiness or appearance approval.\n\n'
            'Model by BatonyRobson, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode). '
            'The repair path is MIT and calls no GPL code. Model licensing is independent '
            'of the repair implementation. Regenerate with scripts/regenerate_assets.py.\n')
        publish_version(staged, output)
    return manifest
