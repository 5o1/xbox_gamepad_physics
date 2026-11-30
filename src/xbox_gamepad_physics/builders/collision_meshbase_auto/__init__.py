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
from . import swept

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


def _button_solid(shells):
    """The button's P1e collision solid exactly as this run serializes it."""
    repaired = []
    for piece in shells:
        mesh, _ = repair(piece.copy())
        trimesh.repair.fix_normals(mesh, multibody=True)
        repaired.append(mesh)
    parsed, _, _ = serialization_gate('swept button', trimesh.util.concatenate(repaired))
    return parsed


def build(output, static, *, scale, motion=None, run_report=None):
    """Validate two independent repair runs before publishing any output directory.

    The chain owns make_version and the final version ID; standalone output is
    an immutable review candidate, exactly as required by regenerate_assets.
    """
    output, static = Path(output).resolve(), Path(static).resolve()
    if run_report is not None:
        run_report['components'] = {}
    source = json.loads((static / 'inventory.json').read_text())
    if not isinstance(scale, (float, int)) or not np.isfinite(scale) or scale <= 0:
        raise ValueError('meters_per_native_unit must be finite and positive')
    parts = {Path(part['file']).stem: part['file'] for part in source['objects']}
    meshes = {name: load_part(static / parts[part], scale) for name, part in PART_BY_CONTROL.items()}
    selected, selection = select_components(meshes)
    sweeps = {}
    if motion is not None:
        contract = json.loads(Path(motion).read_text())
        for button, joint_name in swept.CARVED_BUTTONS.items():
            joint, axis, travel, lower = swept.joint_record(contract, joint_name)
            solid = _button_solid(selected[button])
            volume, sampling = swept.sweep(solid, axis, lower, travel)
            sweeps[button] = {'joint': joint_name, 'axis': axis.tolist(), 'lower_m': lower, 'travel_m': travel,
                              'step_m': swept.STEP_M, **sampling, 'sweep_volume_m3': float(volume.volume()),
                              'button_volume_m3': float(solid.volume), '_volume': volume, '_solid': solid,
                              '_axis': axis}
    details = {'algorithm': 'A-5/P1e' + (' + swept carve' if sweeps else ''), 'license': 'MIT', 'selection': selection,
               'parameters': {'weld_m': 1e-6, 'degeneracy_height_m': 1e-8,
                              'serialization_decimals_m': 9, 'repeat_runs': 2,
                              'quantization': 'Python round(float(value), 9) immediately after weld/cleanup',
                              'max_sat_passes': MAX_SAT_PASSES, 'adjacency_rings': list(ADJACENCY_RINGS)},
               'openings': opening_report(selected, meshes, selection), 'components': {}}
    if sweeps:
        details['swept_carve'] = {
            'rule': ('Owner 2026-11-30: remove every shell collision face inside the button\'s swept range, rest to '
                     'full travel (original faces included), and close at the full-travel outline; applied only '
                     'to the Guide. S - V by manifold3d in double precision; V = convex hull of the P1e button solid '
                     'translated along the motion-contract axis at steps <= step_m (the solid is convex within '
                     'CONVEXITY_TOLERANCE; hull minus union is recorded).'),
            'motion_contract': 'common/xbox_one_s/motion/full_controls.json',
            'buttons': {button: {k: v for k, v in record.items() if not k.startswith('_')}
                        for button, record in sweeps.items()},
            'provenance': ('components.<shell>.swept_carve.final_face_source indexes the pre-carve P1e face order '
                           '(repair.final_face_patch_id) through explicit per-triangle manifold3d face ids; -1 marks '
                           'closure faces on the sweep boundary. gate_provenance checks input faces against their '
                           'source triangle and clipped faces against its plane.')}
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
                carve_record = None
                if name in ('shell', 'shell_front_plate') and sweeps:
                    precarve, _, _ = serialization_gate(name + ' before carve', combined)
                    for button, record in sweeps.items():
                        carved, provenance = swept.carve(precarve, record['_volume'])
                        if carved is None:
                            continue
                        carve_record = {'button': button, 'removed_volume_m3': provenance['removed_volume_m3'],
                                        'faces_before': int(len(precarve.faces)), 'faces_after': int(len(carved.faces)),
                                        'final_face_source': provenance['source_face'],
                                        'final_face_kind': provenance['kind'], 'cap_flips': provenance['cap_flips'],
                                        'gate_provenance': provenance['gate_provenance'],
                                        'kind_counts': {k: provenance['kind'].count(k) for k in sorted(set(provenance['kind']))},
                                        'gate_untouched_identity': swept.untouched_identity(precarve, carved, record['_volume'])}
                        combined = carved
                parsed, payload, audit = serialization_gate(name, combined)
                if carve_record is not None:
                    record = sweeps[carve_record['button']]
                    carve_record['gate_completeness'] = swept.completeness(parsed, record['_solid'], record['_axis'],
                                                                           record['lower_m'], record['travel_m'])
                    if len(carve_record['final_face_source']) != len(parsed.faces):
                        raise RuntimeError(f'{name}: carve provenance does not cover every face')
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
            if carve_record is not None:
                details['components'][name]['swept_carve'] = carve_record
            timing = {'repeat_wall_s': times, 'component_wall_s': time.perf_counter() - component_started}
            if run_report is not None:
                run_report['components'][name] = timing
            print(f'{name}: run timings {json.dumps(timing)}', flush=True)
            print(f'{name}: P1e topology/SAT/serialization/determinism PASS', flush=True)
        manifest = {'meshes': paths, 'derived_from': {
                    'source': f'assets/xbox_one_s/static_visual/{static.name}/inventory.json',
                    'generator': GENERATOR},
                    'license': source['license'], 'author': source['author'], 'source_url': source['source_url'],
                    'changes': 'Automatic component selection, 1 um weld, scalar-grid P1e repair and independent shell closure; '
                               'recess detail retained; no author face IDs or frozen geometry consumed.',
                    'previous_versions': [], 'coordinate_frame': 'simulation: source world axes; Z up; -y toward grip ends',
                    'units': 'm', 'components': {name: selection['shell' if name == 'shell_front_plate' else name]['rule']
                                               for name in selected}}
        (staged / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        (staged / 'generation_details.json').write_text(json.dumps(details, indent=2) + '\n')
        (staged / 'README.md').write_text(
            '# Xbox One S automatic collision mesh base\n\n'
            'Generated from the static_visual part OBJs using A-5/P1e. '
            'The body shell and front plate are area-ranked; ABXY use the largest capped-volume piece; '
            'stick body and grip ring remain separate overlapping closed shells.\n\n'
            'P1e uses zero-displacement pinch splitting, minimum-area DP caps, and at most six '
            'SAT repair passes with adjacency rings 1,2,3,3,3,3. Scalar Python round(value,9) '
            'runs immediately after the unchanged weld/cleanup and before piece selection. '
            'No post-quantization weld, smoothing or centroid-fan repair is used.\n\n'
            + ('The Guide\'s prismatic swept range (rest to full travel, from the motion contract) is carved '
               'out of the shell pieces it intersects (owner 2026-11-30); see swept_carve in generation_details.json.\n\n'
               if sweeps else '') +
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
