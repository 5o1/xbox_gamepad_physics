"""Direct sim_visual geometry, in simulation metres. No author-face provenance."""
import json
import numpy as np
import trimesh
from scipy.spatial import cKDTree

WELD_M = 1e-6
DEGENERATE_HEIGHT_M = 1e-8


def load_part(visual, part, scale):
    document = json.loads((visual / part['file']).read_text())
    if document['nodes'] != [{'mesh': 0, 'name': part['name']}]:
        raise ValueError(f"unexpected scene transform in {part['file']}")

    def accessor(index):
        record = document['accessors'][index]
        if record.get('sparse') or record.get('normalized'):
            raise ValueError('sparse/normalized accessors are unsupported')
        view = document['bufferViews'][record['bufferView']]
        data = (visual / document['buffers'][view['buffer']]['uri']).read_bytes()
        dtype = np.dtype({5126: '<f4', 5123: '<u2', 5125: '<u4'}[record['componentType']])
        width = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3}[record['type']]
        offset = view.get('byteOffset', 0) + record.get('byteOffset', 0)
        stride = view.get('byteStride', width * dtype.itemsize)
        return np.ndarray((record['count'], width), dtype=dtype, buffer=data,
                          offset=offset, strides=(stride, dtype.itemsize)).astype(float)

    vertices, faces, offset = [], [], 0
    for primitive in document['meshes'][0]['primitives']:
        if primitive.get('mode', 4) != 4:
            raise ValueError('only TRIANGLES primitives supported')
        points = accessor(primitive['attributes']['POSITION'])
        triangles = (accessor(primitive['indices']).astype(np.int64).reshape(-1, 3)
                     if 'indices' in primitive else np.arange(len(points)).reshape(-1, 3))
        if not np.isfinite(points).all() or np.any(triangles < 0) or np.any(triangles >= len(points)):
            raise ValueError('invalid primitive positions or indices')
        vertices.append(np.column_stack((points[:, 0], -points[:, 2], points[:, 1])) * scale)
        faces.append(triangles + offset)
        offset += len(points)
    if not vertices:
        raise ValueError('part has no triangle primitives')
    return trimesh.Trimesh(np.vstack(vertices), np.vstack(faces), process=False)


def preprocess(mesh):
    """A's transitive Euclidean weld: deterministic lowest-index representative."""
    parent = np.arange(len(mesh.vertices))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b in sorted(cKDTree(mesh.vertices).query_pairs(WELD_M)):
        a, b = root(a), root(b)
        parent[max(a, b)] = min(a, b)
    used, inverse = np.unique([root(i) for i in range(len(parent))], return_inverse=True)
    result = trimesh.Trimesh(mesh.vertices[used], inverse[mesh.faces], process=False)
    result.update_faces(result.nondegenerate_faces(height=DEGENERATE_HEIGHT_M))
    result.update_faces(result.unique_faces())
    result.remove_unreferenced_vertices()
    return result


def pieces(mesh):
    mesh = preprocess(mesh)
    groups = trimesh.graph.connected_components(mesh.face_adjacency, nodes=np.arange(len(mesh.faces)))
    return sorted([mesh.submesh([g], append=True, repair=False) for g in groups],
                  key=lambda p: (-p.area, -len(p.faces)))


def boundary_loops(mesh):
    edges = np.asarray(mesh.edges)
    _, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True, return_counts=True)
    if np.any(counts > 2):
        raise ValueError('nonmanifold source edge')
    boundary = edges[counts[inverse] == 1]
    following = {int(a): int(b) for a, b in boundary}
    if len(following) != len(boundary):
        raise ValueError('branched boundary')
    loops = []
    while following:
        start = min(following)
        ring, current = [start], following.pop(start)
        while current != start:
            if current not in following:
                raise ValueError('inconsistent boundary half edges')
            ring.append(current)
            current = following.pop(current)
        loops.append(np.array(ring))
    return loops


def capped_volume(mesh):
    vertices, faces = mesh.vertices.tolist(), mesh.faces.tolist()
    for ring in boundary_loops(mesh):
        center = len(vertices)
        vertices.append(mesh.vertices[ring].mean(0).tolist())
        faces.extend([[int(b), int(a), center] for a, b in zip(ring, np.roll(ring, -1))])
    capped = trimesh.Trimesh(vertices, faces, process=False)
    trimesh.repair.fix_normals(capped, multibody=True)
    return abs(float(capped.volume))


def select_components(meshes):
    selected, selection = {}, {}
    for name, mesh in meshes.items():
        candidates = pieces(mesh)
        if not candidates:
            raise ValueError(f'{name}: no nondegenerate connected geometry')
        if name == 'shell':
            if len(candidates) < 2:
                raise ValueError('body needs distinct shell and front plate')
            selected['shell'], selected['shell_front_plate'] = [candidates[0]], [candidates[1]]
            selection[name] = {'rule': 'largest two by area; smaller liners excluded',
                               'areas_m2': [float(p.area) for p in candidates]}
        elif name in ('a', 'b', 'x', 'y'):
            scores = []
            for candidate in candidates:
                try:
                    scores.append(capped_volume(candidate))
                except ValueError:
                    scores.append(0.)
            if max(scores) <= 0:
                raise ValueError(f'{name}: no positive capped-volume keycap candidate')
            chosen = int(np.argmax(scores))
            selected[name] = [candidates[chosen]]
            selection[name] = {'rule': 'largest absolute centroid-capped volume',
                               'volumes_m3': scores, 'selected_piece': chosen}
        else:
            selected[name] = candidates
            selection[name] = {'rule': 'retain all connected shells'}
    return selected, selection


def obj_bytes(mesh, precision=9):
    vertex_format = 'v ' + ' '.join([f'%.{precision}f'] * 3) + '\n'
    return ('# Xbox One S collision mesh base; simulation coordinates; metres; Z up\n'
            + ''.join(vertex_format % tuple(v) for v in mesh.vertices)
            + ''.join('f %d %d %d\n' % tuple(f + 1) for f in mesh.faces)).encode('ascii')
