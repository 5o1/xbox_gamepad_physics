# SPDX-License-Identifier: MIT
"""Maintainer-only H1 repair of the unchanged 10 um vertex-containment gate.

The accepted A-6 algorithm certifies stored meshbase vertices only. It does not
adopt the stronger one-hull continuous-triangle surface certificate or certify
solid-volume containment. User resource builds consume the versioned result.
"""
from __future__ import annotations

import hashlib
import numpy as np

from .core import gate, hull_changes, obj_bytes, read_hulls, repair_hulls

LIMITATION = (
    'Certifies only meshbase vertices under the repository normalized-halfspace '
    '10 um gate; continuous triangle-surface coverage and solid-volume containment '
    'are not certified. The stronger one-hull triangle certificate is not adopted.'
)


def repair_obj(vertices, original_payload):
    """Return complete shipped OBJ bytes and deterministic H1 growth metadata.

    Passing inputs retain their original bytes, including comments and spacing.
    Repaired rows preserve the ordinal hull list and all old hull coordinates as
    convex-hull inputs. Every result is reparsed and rechecked before returning.
    """
    vertices = np.asarray(vertices, np.float64)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices)
            or not np.isfinite(vertices).all()):
        raise ValueError('H1 requires finite, nonempty (n,3) meshbase vertices')
    if not isinstance(original_payload, bytes):
        raise TypeError('H1 original OBJ payload must be bytes')
    original = read_hulls(original_payload)
    baseline = gate(vertices, original)
    if not baseline['convexity_pass']:
        raise ValueError('H1 input hull convexity/signed-volume identity gate failed')
    repaired, receipt = repair_hulls(vertices, original)
    same = len(repaired) == len(original) and all(a is b for a, b in zip(repaired, original))
    payload = original_payload if same else obj_bytes(repaired)
    shipped = read_hulls(payload)
    final = gate(vertices, shipped)
    if len(shipped) != len(original):
        raise RuntimeError('H1 hull-count preservation gate failed after serialization')
    if not final['containment_pass'] or not final['convexity_pass']:
        raise RuntimeError('H1 stored-byte containment or convexity/signed-volume identity gate failed')
    changes = hull_changes(original, shipped)
    metadata = {
        'method': 'H1', 'license': 'MIT', 'tolerance_m': final['tolerance_m'],
        'assignment': 'batch nearest true Euclidean outside distance; lowest hull ordinal on exact ties',
        'serialization': 'original whole-file bytes for no-op; canonical changed hulls, 17 significant digits otherwise',
        'limitation': LIMITATION, 'baseline': baseline, 'stored_output': final,
        'repair': receipt, 'no_op': same, 'byte_identical_to_input': payload == original_payload,
        'input_sha256': hashlib.sha256(original_payload).hexdigest(),
        'output_sha256': hashlib.sha256(payload).hexdigest(),
        'hull_count_change': len(shipped) - len(original),
        'changed_hull_ids': [row['hull'] for row in changes if row['changed']],
        'per_hull': changes,
        'total_old_hull_volume_m3': sum(row['old_volume_m3'] for row in changes),
        'total_volume_increase_m3': sum(row['volume_increase_m3'] for row in changes),
        'max_surface_displacement_m': max(row['max_surface_displacement_m'] for row in changes),
        'acceptable_physical_growth_budget_m': None,
        'physical_growth_budget_reason': 'No physical/contact growth budget was supplied; geometry repair is not contact validation.',
    }
    return payload, metadata
