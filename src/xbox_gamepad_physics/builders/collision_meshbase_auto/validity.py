"""Generator output invariants; SAT is copied unchanged from the frozen asset test."""
import numpy as np
import trimesh

def _self_crossings(vertices, faces) -> list[tuple[int, int]]:
    """Non-adjacent triangle pairs that touch or cross (separating-axis test, AABB broad phase)."""

    import numpy as np

    triangles = vertices[faces]
    lower, upper = triangles.min(1), triangles.max(1)
    edges = np.roll(triangles, -1, axis=1) - triangles
    normals = np.cross(edges[:, 0], edges[:, 1])
    pairs = []
    for i in range(len(triangles) - 1):
        others = np.arange(i + 1, len(triangles))
        others = others[np.all(lower[i] <= upper[others], axis=1) & np.all(lower[others] <= upper[i], axis=1)]
        others = others[~np.isin(faces[others], faces[i]).any(axis=1)]
        if not len(others):
            continue
        axes = np.concatenate([
            np.broadcast_to(normals[i], (len(others), 1, 3)), normals[others][:, None],
            np.cross(edges[i][None, :, None], edges[others][:, None, :]).reshape(-1, 9, 3),
            # In-plane edge normals separate coplanar pairs.
            np.broadcast_to(np.cross(normals[i], edges[i]), (len(others), 3, 3)),
            np.cross(normals[others][:, None], edges[others]),
        ], axis=1)
        a = np.einsum("vc,nac->nav", triangles[i], axes)
        b = np.einsum("nvc,nac->nav", triangles[others], axes)
        valid = np.linalg.norm(axes, axis=2) > 1e-24
        separated = ((a.max(2) < b.min(2)) | (b.max(2) < a.min(2))) & valid
        pairs.extend((i, int(j)) for j in others[~separated.any(1)])
    return pairs



self_crossings = _self_crossings


def validate_component(name, mesh):
    if not len(mesh.vertices) or not len(mesh.faces) or not np.isfinite(mesh.vertices).all():
        raise RuntimeError(f'{name}: empty or nonfinite geometry')
    if np.any(mesh.faces < 0) or np.any(mesh.faces >= len(mesh.vertices)):
        raise RuntimeError(f'{name}: triangle index outside the vertex array')
    triangles = mesh.vertices[mesh.faces]
    zero_area = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                       triangles[:, 2] - triangles[:, 0]), axis=1) == 0
    if np.any(zero_area):
        raise RuntimeError(f'{name}: validity gate failed: {int(zero_area.sum())} exact-zero-area faces')
    _, counts = np.unique(mesh.edges_sorted, axis=0, return_counts=True)
    links = [[] for _ in mesh.vertices]
    for face in mesh.faces:
        for k in range(3):
            links[int(face[k])].append((int(face[(k + 1) % 3]), int(face[(k + 2) % 3])))
    manifold = True
    for link in links:
        graph = {}
        for a, b in link:
            graph.setdefault(a, []).append(b)
            graph.setdefault(b, []).append(a)
        if not graph or any(len(v) != 2 for v in graph.values()):
            manifold = False
            break
        seen, stack = set(), [next(iter(graph))]
        while stack:
            v = stack.pop()
            if v not in seen:
                seen.add(v)
                stack.extend(graph[v])
        if len(seen) != len(graph):
            manifold = False
            break
    groups = trimesh.graph.connected_components(mesh.face_adjacency, nodes=np.arange(len(mesh.faces)))
    volumes = [float(mesh.submesh([g], append=True, repair=False).volume) for g in groups]
    closed = bool(np.all(counts == 2))
    record = {'closed': closed, 'manifold': bool(closed and manifold),
              'winding': bool(mesh.is_winding_consistent),
              'outward': all(v > 0 for v in volumes), 'volumes_m3': volumes,
              'shells': len(groups), 'faces': len(mesh.faces), 'zero_area_free': True}
    if not all(record[k] for k in ('closed', 'manifold', 'winding', 'outward')):
        raise RuntimeError(f'{name}: validity gate failed: {record}')
    # Deliberately separate shells: stick body/ring overlap is preserved.
    count = sum(len(self_crossings(mesh.vertices, mesh.faces[g])) for g in groups)
    record['self_intersections'] = count
    if count:
        raise RuntimeError(f'{name}: validity gate failed: {count} same-shell SAT pairs')
    return record
