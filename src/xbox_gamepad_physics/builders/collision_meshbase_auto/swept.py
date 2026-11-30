# SPDX-License-Identifier: MIT
"""Carve a button's swept range out of the shell collision (owner rule 2026-11-30).

Owner, 2026-11-30: remove every shell collision face inside the button's swept range, from rest
to full travel (original faces included), and close the shell at the button's full-travel outline.
Scope decided the same day: "只对guide用这一修复" (apply this fix only to the Guide).

The swept range of a prismatic control is its closed P1e collision solid translated along the
motion-contract joint axis over [lower, upper], sampled at steps of at most ``STEP_M``. The sampled
copies are combined by their convex hull, not by a boolean union: a union of overlapping translated
copies leaves thousands of sliver triangles (< 1e-14 m^2) that collapse to zero area under the
meshbase's 9-decimal grid. The hull equals the exact sweep for a convex solid, so the stage requires
the button solid to be convex within ``CONVEXITY_TOLERANCE`` and records hull minus union.
Each shell piece it intersects becomes S - V by a manifold3d (Apache-2.0) boolean in double
precision. The boolean keeps untouched input vertices bit-exact, so faces away from V stay
byte-identical; the closure is the part of the sweep boundary inside S, which meets the shell
along the exact intersection curve. Render meshes are not inputs or outputs of this stage.
"""
import math

import numpy as np
import trimesh

CARVED_BUTTONS = {'guide': 'guide_press'}  # owner 2026-11-30: Guide only
STEP_M = 25e-6
VERIFY_SUBDIVISION = 4  # completeness gate samples 4x finer than the sweep
CONVEXITY_TOLERANCE = 1e-4  # 1 - volume(solid) / volume(hull(solid))
CAP_ALTITUDE_M = 1e-7  # boolean faces thinner than this are flipped away (CoACD aborts on such caps)
MAX_CAP_FLIPS = 100
PROVENANCE_PLANE_TOLERANCE_M = 2 * CAP_ALTITUDE_M  # clipped faces in their source plane (quantization + cap flips)
QUANTIZATION_DECIMALS = 9


def _manifold(mesh, original_id=None):
    """Manifold of a closed trimesh; with ``original_id`` the triangles carry their own index as face_id.

    Explicit per-triangle face ids (not ``as_original``, which merges coplanar triangles into one id
    and renumbers them) keep the boolean's provenance exact.
    """
    import manifold3d
    count = len(mesh.faces)
    relation = {} if original_id is None else {
        'run_index': np.array([0, 3 * count], dtype=np.uint64),
        'run_original_id': np.array([original_id], dtype=np.uint32),
        'face_id': np.arange(count, dtype=np.uint64)}
    solid = manifold3d.Manifold(manifold3d.Mesh64(
        vert_properties=np.ascontiguousarray(mesh.vertices, dtype=np.float64),
        tri_verts=np.ascontiguousarray(mesh.faces, dtype=np.uint64), **relation))
    if solid.status() != manifold3d.Error.NoError:
        raise RuntimeError(f'swept carve: input is not a valid manifold ({solid.status()})')
    return solid


def _trimesh(solid):
    mesh = solid.to_mesh64()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3],
                           np.asarray(mesh.tri_verts, dtype=np.int64), process=False), mesh


def joint_record(motion, joint_name):
    joint = next(j for j in motion['joints'] if j['name'] == joint_name)
    if joint['type'] != 'prismatic' or joint['parent'] != 'controller_body':
        raise ValueError(f'{joint_name}: swept carve supports prismatic joints on controller_body only')
    axis = np.asarray(joint['axis'], float)
    axis /= np.linalg.norm(axis)
    return joint, axis, float(joint['upper']) - float(joint['lower']), float(joint['lower'])


def offsets(lower, travel, step):
    count = max(1, math.ceil(travel / step))
    return [lower + travel * i / count for i in range(count + 1)]


def sweep(button_mesh, axis, lower, travel, step=STEP_M):
    """Swept range of the button solid over the sampled joint positions (motion-contract frame)."""
    import manifold3d
    base = _manifold(button_mesh)
    concavity = 1.0 - base.volume() / base.hull().volume()
    if concavity > CONVEXITY_TOLERANCE:
        raise ValueError(f'swept carve: button solid is not convex within {CONVEXITY_TOLERANCE} (concavity {concavity:.3e})')
    copies = [base.translate(tuple(float(x) for x in axis * position)) for position in offsets(lower, travel, step)]
    volume = manifold3d.Manifold.batch_hull(copies)
    union = manifold3d.Manifold.batch_boolean(copies, manifold3d.OpType.Add)
    return volume, {'copies': len(copies), 'combination': 'convex hull of the sampled copies',
                    'button_concavity': concavity, 'hull_minus_union_m3': float(volume.volume() - union.volume())}


def _altitudes(vertices, faces):
    t = vertices[faces]
    edges = np.stack([t[:, 1] - t[:, 0], t[:, 2] - t[:, 1], t[:, 0] - t[:, 2]], 1)
    lengths = np.linalg.norm(edges, axis=2)
    return np.linalg.norm(np.cross(edges[:, 0], -edges[:, 2]), axis=1) / lengths.max(1), lengths


def flip_caps(vertices, faces, kinds, source):
    """Remove near-collinear boolean triangles ("caps") by flipping their longest edge.

    Only triangles the boolean created or clipped are candidates; the neighbour across the longest
    edge is re-split at the cap's apex, which lies on that edge within ``CAP_ALTITUDE_M``, so the
    surface moves by at most that altitude. Both resulting triangles lie in the neighbour's plane and
    take its provenance: its source face (``input_clipped``) or, for a closure neighbour, ``carve_closure``.
    """
    faces = faces.copy()
    kinds = list(kinds)
    source = np.asarray(source, dtype=np.int64).copy()
    flips = []
    for _ in range(MAX_CAP_FLIPS):
        altitude, lengths = _altitudes(vertices, faces)
        candidates = [i for i in np.argsort(altitude) if altitude[i] < CAP_ALTITUDE_M and kinds[i] != 'input']
        if not candidates:
            return faces, kinds, source, flips
        index = int(candidates[0])
        k = int(np.argmax(lengths[index]))
        a, b, c = (int(faces[index][(k + j) % 3]) for j in range(3))  # longest edge a->b, apex c
        owners = np.nonzero(((faces == b) | (faces == a)).sum(1) == 2)[0]
        neighbours = [int(j) for j in owners if j != index and
                      any(faces[j][m] == b and faces[j][(m + 1) % 3] == a for m in range(3))]
        if len(neighbours) != 1:
            raise RuntimeError(f'swept carve: cap {index} has no unique neighbour across its longest edge')
        other = neighbours[0]
        d = next(int(v) for v in faces[other] if v not in (a, b))
        edges = {tuple(sorted(edge)) for face in faces for edge in ((face[0], face[1]), (face[1], face[2]), (face[2], face[0]))}
        if tuple(sorted((c, d))) in edges:
            raise RuntimeError(f'swept carve: flipping cap {index} would create a non-manifold edge')
        faces[index] = [a, d, c]
        faces[other] = [d, b, c]
        kind = 'carve_closure' if source[other] < 0 else 'input_clipped'
        flips.append({'cap_face': index, 'cap_kind': kinds[index], 'neighbour_face': other,
                      'neighbour_kind': kinds[other], 'cap_altitude_m': float(altitude[index])})
        kinds[index] = kinds[other] = kind
        source[index] = source[other]
    raise RuntimeError('swept carve: cap flips did not converge')


def carve(piece, volume):
    """S - V for one closed shell piece; returns (mesh, provenance) or (None, None) if V misses it."""
    import manifold3d
    shell_id = int(manifold3d.Manifold.reserve_ids(1))
    shell = _manifold(piece, original_id=shell_id)
    if (shell ^ volume).is_empty():
        return None, None
    result = shell - volume
    raw = result.to_mesh64()
    run_original = np.asarray(raw.run_original_id)
    run_index = np.asarray(raw.run_index)
    face_id = np.asarray(raw.face_id)
    from_shell = np.zeros(len(face_id), bool)
    for run, original in enumerate(run_original):
        if original == shell_id:
            from_shell[run_index[run] // 3:run_index[run + 1] // 3] = True
    source = np.where(from_shell, face_id, -1).astype(np.int64)
    # Quantize only coordinates the boolean created; untouched input vertices are already on the grid.
    vertices = np.round(np.array(raw.vert_properties, dtype=np.float64)[:, :3], QUANTIZATION_DECIMALS)
    mesh = trimesh.Trimesh(vertices, np.array(raw.tri_verts, dtype=np.int64), process=False)
    original_keys = {tuple(sorted(map(tuple, piece.vertices[face]))) for face in piece.faces}
    kinds = []
    for index, face in enumerate(mesh.faces):
        if source[index] < 0:
            kinds.append('carve_closure')
        else:
            key = tuple(sorted(map(tuple, mesh.vertices[face])))
            kinds.append('input' if key in original_keys else 'input_clipped')
    faces, kinds, source, flips = flip_caps(mesh.vertices, np.asarray(mesh.faces), kinds, source)
    mesh = trimesh.Trimesh(mesh.vertices, faces, process=False)
    return mesh, {'source_face': source.tolist(), 'kind': kinds, 'cap_flips': flips,
                  'gate_provenance': provenance_gate(piece, mesh, source, kinds),
                  'removed_volume_m3': float(piece.volume - mesh.volume)}


def provenance_gate(piece, mesh, source, kinds, plane_tolerance_m=PROVENANCE_PLANE_TOLERANCE_M):
    """Gate G6: 'input' faces equal their source triangle; clipped faces lie in their source's plane."""
    source = np.asarray(source, dtype=np.int64)
    kinds = np.asarray(kinds)
    if ((source < 0) != (kinds == 'carve_closure')).any():
        raise RuntimeError('swept carve: closure kind and source disagree')
    key = lambda vertices, face: tuple(sorted(map(tuple, vertices[face])))
    inputs = np.nonzero(kinds == 'input')[0]
    mismatched = sum(key(mesh.vertices, mesh.faces[i]) != key(piece.vertices, piece.faces[source[i]]) for i in inputs)
    if mismatched:
        raise RuntimeError(f'swept carve: {mismatched} input faces differ from their recorded source triangle')
    clipped = np.nonzero(kinds == 'input_clipped')[0]
    distance = 0.0
    if len(clipped):
        triangles = piece.vertices[piece.faces[source[clipped]]]
        normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        offsets_m = ((mesh.vertices[mesh.faces[clipped]] - triangles[:, :1]) * normals[:, None]).sum(-1)
        distance = float(np.abs(offsets_m).max())
        if distance > plane_tolerance_m:
            raise RuntimeError(f'swept carve: a clipped face lies {distance:.3g} m off its source plane')
    return {'input_faces_matching_source': int(len(inputs)), 'clipped_faces': int(len(clipped)),
            'clipped_max_source_plane_distance_m': distance, 'plane_tolerance_m': plane_tolerance_m}


def completeness(carved, button_mesh, axis, lower, travel, step=STEP_M / VERIFY_SUBDIVISION, tolerance_m3=1e-15):
    """Gate G2: intersection volume of the carved shell with the button at fine positions."""
    shell = _manifold(carved)
    base = _manifold(button_mesh)
    worst = 0.0
    for position in offsets(lower, travel, step):
        worst = max(worst, (shell ^ base.translate(tuple(float(x) for x in axis * position))).volume())
    if worst > tolerance_m3:
        raise RuntimeError(f'swept carve completeness gate failed: overlap volume {worst:.3e} m^3')
    return {'positions': len(offsets(lower, travel, step)), 'max_overlap_volume_m3': worst, 'tolerance_m3': tolerance_m3}


def untouched_identity(piece, carved, volume, margin=1e-6):
    """Gate G3: every input face whose bounds clear the sweep's bounds by ``margin`` survives byte-identically."""
    lo, hi = (np.asarray(volume.bounding_box()[:3]) - margin, np.asarray(volume.bounding_box()[3:]) + margin)
    tri = piece.vertices[piece.faces]
    clear = (tri.max(1) < lo).any(1) | (tri.min(1) > hi).any(1)
    output = {tuple(sorted(map(tuple, carved.vertices[face]))) for face in carved.faces}
    missing = [int(i) for i in np.nonzero(clear)[0]
               if tuple(sorted(map(tuple, piece.vertices[piece.faces[i]]))) not in output]
    if missing:
        raise RuntimeError(f'swept carve identity gate failed: {len(missing)} faces away from the sweep changed')
    return {'faces_away_from_sweep': int(clear.sum()), 'unchanged': int(clear.sum())}
