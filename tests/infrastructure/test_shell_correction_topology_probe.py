"""Node-only Blender investigation of the correction's final topology boundary."""
import json
from pathlib import Path
import sys
import os
import subprocess
import unittest


def probe(data, output):
    import bpy
    import bmesh
    import numpy as np
    from xbox_gamepad_physics.builders.shell_correction.stage import apply
    root = Path(output)
    root.mkdir(parents=True, exist_ok=True)
    stats = apply(data)
    body = next(obj for obj in bpy.context.scene.objects if obj.name.startswith("Controller Body") and obj.name.endswith("_v10"))
    mesh, world = body.data, body.matrix_world
    scale = stats["scale_mm_per_native_unit"]
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    points = {vertex: np.array(world @ vertex.co) * scale for vertex in bm.verts}
    pieces = {}
    for vertex in bm.verts:
        if vertex in pieces:
            continue
        identity = len(set(pieces.values()))
        pending = [vertex]
        pieces[vertex] = identity
        while pending:
            other = pending.pop()
            for edge in other.link_edges:
                partner = edge.other_vert(other)
                if partner not in pieces:
                    pieces[partner] = identity
                    pending.append(partner)
    slivers = []
    for loops in bm.calc_loop_triangles():
        vertices = [loop.vert for loop in loops]
        triangle = np.array([points[vertex] for vertex in vertices])
        lengths = np.linalg.norm(triangle - np.roll(triangle, -1, axis=0), axis=1)
        height = np.linalg.norm(np.cross(triangle[1]-triangle[0], triangle[2]-triangle[0])) / max(lengths)
        if height < 1e-5:
            slivers.append({"face": loops[0].face.index, "vertices": [v.index for v in vertices],
                            "pad_mm": triangle.tolist(), "height_mm": float(height),
                            "edge_lengths_mm": lengths.tolist(), "piece": pieces[vertices[0]]})
    edges = [edge for edge in bm.edges if edge.is_boundary]
    vertices = list({v for edge in edges for v in edge.verts})
    tjunctions = []
    for edge in edges:
        a,b = edge.verts
        pa,pb = points[a],points[b]
        line = pb-pa
        if line @ line == 0:
            continue
        for vertex in vertices:
            if vertex in edge.verts or pieces[vertex] == pieces[a]:
                continue
            fraction = float((points[vertex]-pa) @ line / (line @ line))
            if fraction <= 0 or fraction >= 1:
                continue
            separation = float(np.linalg.norm(pa+line*fraction-points[vertex]))
            if separation <= 1e-4:
                tjunctions.append({"edge": edge.index, "edge_vertices": [a.index,b.index], "vertex": vertex.index,
                    "pad_mm": points[vertex].tolist(), "edge_pad_mm": [pa.tolist(),pb.tolist()],
                    "fraction": fraction,"separation_mm": separation,
                    "endpoint_distance_mm": float(min(np.linalg.norm(points[vertex]-pa),np.linalg.norm(points[vertex]-pb))),
                    "pieces": [pieces[a],pieces[vertex]]})
    result = {"vertices":len(bm.verts),"faces":len(bm.faces),"pieces":len(set(pieces.values())),
              "unwelded_boundary_edges":len(edges),"slivers":slivers,"partner_tjunctions":tjunctions,
              "stage":stats}
    (root/'probe.json').write_text(json.dumps(result,indent=2)+'\n')
    np.savez(root/'before.npz',vertices_mm=np.array([points[v] for v in bm.verts]),
             triangles=np.array([[loop.vert.index for loop in triangle] for triangle in bm.calc_loop_triangles()]),
             pieces=np.array([pieces[v] for v in bm.verts]))
    bpy.ops.wm.save_as_mainfile(filepath=str(root/'before.blend'))
    print('PROBE',json.dumps({key:result[key] for key in ['vertices','faces','pieces','unwelded_boundary_edges']}),
          'slivers',len(slivers),'tjunctions',len(tjunctions))
    bm.free()


def synthetic_regression():
    """Long sliver sides cannot be collapsed directly within the move budget."""
    import bpy
    import bmesh
    from mathutils import Matrix
    from xbox_gamepad_physics.builders.shell_correction.topology_cleanup import topology_cleanup
    points = [(0, 0, 0), (1, 0, 0), (.3, 5e-6, 0), (0, -1, 0)]
    # Coincident but unwelded duplicate pieces must remain distinct.
    mesh = bpy.data.meshes.new("long_sliver_regression")
    mesh.from_pydata(points + points, [], [(0, 1, 2), (1, 0, 3), (4, 5, 6), (5, 4, 7)])
    mesh.update()
    report = topology_cleanup(mesh, Matrix.Identity(4), 1.0,
                              {"minimum_triangle_height_mm": 1e-5, "maximum_vertex_move_mm": 1e-4})
    assert report["original_piece_count"] == report["remaining_piece_count"] == 2
    assert report["max_original_vertex_displacement_mm"] <= 1e-4
    assert any(event.get("reason") == "sliver_altitude_foot" for event in report["events"])
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.triangulate(bm, faces=list(bm.faces), quad_method="FIXED", ngon_method="BEAUTY")
    for face in bm.faces:
        a, b, c = [vertex.co for vertex in face.verts]
        longest = max((a-b).length, (b-c).length, (c-a).length)
        assert (b-a).cross(c-a).length / longest >= 1e-5
    bm.free()
    print("Synthetic long-sliver / neighbor-diagonal / distinct-piece regression PASS")


class CleanupBlenderRegression(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("XGP_TOPOLOGY_BLENDER"), "XGP_TOPOLOGY_BLENDER not set")
    def test_long_sliver_altitude_collapse_keeps_partner_pieces_unwelded(self):
        subprocess.run([os.environ["XGP_TOPOLOGY_BLENDER"], "-b", "--python-exit-code", "1",
                        "--python", str(Path(__file__).resolve()), "--", "--synthetic"], check=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


if __name__=='__main__':
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
    import bpy
    args = sys.argv[sys.argv.index('--')+1:]
    if args == ["--synthetic"]:
        synthetic_regression()
    else:
        source,data,output=args
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.import_scene.gltf(filepath=source)
        probe(data,output)
