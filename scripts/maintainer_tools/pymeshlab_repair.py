#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 xbox_gamepad_physics contributors
# This separate maintainer program is free software under GNU GPL v3 or later.
# It is provided WITHOUT ANY WARRANTY. License text:
# https://www.gnu.org/licenses/gpl-3.0.html
"""P3 mesh-file repair process. Never imported by the MIT package or user builds."""
import argparse
import importlib.metadata
import json
from pathlib import Path

import numpy as np
import pymeshlab
import trimesh


def repair(source, destination, receipt):
    version = importlib.metadata.version('pymeshlab')
    if version != '2025.7.post1':
        raise ValueError(f'P3 requires pymeshlab 2025.7.post1; found {version}')
    mesh = trimesh.load(source, process=False, force='mesh')
    state = pymeshlab.MeshSet()
    state.add_mesh(pymeshlab.Mesh(vertex_matrix=np.ascontiguousarray(mesh.vertices, dtype=np.float64),
                                 face_matrix=np.ascontiguousarray(mesh.faces, dtype=np.int32)))
    filters = ('meshing_remove_duplicate_vertices', 'meshing_remove_duplicate_faces',
               'meshing_remove_null_faces', 'meshing_remove_unreferenced_vertices',
               'meshing_re_orient_faces_coherently', 'meshing_remove_folded_faces')
    for name in filters:
        state.apply_filter(name)
    maximum = 3 * len(mesh.faces) + 1
    passes = []
    for iteration in range(3):
        state.apply_filter('compute_selection_by_self_intersections_per_face')
        selected = int(np.count_nonzero(state.current_mesh().face_selection_array()))
        if selected:
            state.apply_filter('meshing_remove_selected_faces')
        state.apply_filter('meshing_remove_unreferenced_vertices')
        info = state.apply_filter('meshing_close_holes', maxholesize=maximum,
                                  selected=False, newfaceselected=False, selfintersection=True)
        passes.append({'pass': iteration + 1, 'selected_faces_deleted': selected, 'cap_info': info})
    state.apply_filter('meshing_re_orient_faces_coherently')
    out = state.current_mesh()
    # Full float precision at the process boundary; only final outputs round to nm.
    text = ''.join('v %.17g %.17g %.17g\n' % tuple(v) for v in out.vertex_matrix())
    text += ''.join('f %d %d %d\n' % tuple(f + 1) for f in out.face_matrix())
    destination.write_text(text)
    receipt.write_text(json.dumps({'package': 'pymeshlab', 'version': version,
        'license': 'GPL-3.0-or-later', 'initial_filters': filters,
        'parameters': {'passes': 3, 'maxholesize': maximum,
                       'maxholesize_rule': '3 * input_face_count + 1 boundary edges',
                       'selected': False, 'newfaceselected': False, 'selfintersection': True},
        'passes': passes}, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--receipt', type=Path, required=True)
    args = parser.parse_args()
    repair(args.input, args.output, args.receipt)
