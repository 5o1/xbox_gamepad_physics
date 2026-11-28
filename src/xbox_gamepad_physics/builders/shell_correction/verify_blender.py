"""Blender import verification ported from verify_corrected_glb.py.

Run with Blender --python-exit-code 1 --python THIS_FILE -- AUTHOR CORRECTED REPORT.
The report records observations; tests/ owns the acceptance assertions.
"""
import json
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector, kdtree


def load(path):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(path))
    sc = bpy.context.scene
    sc.frame_set(0)
    graph = bpy.context.evaluated_depsgraph_get()
    result = {}
    for obj in sc.objects:
        chain = []
        parent = obj
        while parent is not None:
            chain.append(parent.name)
            parent = parent.parent
        evaluated = obj.evaluated_get(graph)
        matrix = np.array(evaluated.matrix_world)
        vertices = None
        if obj.type == "MESH":
            mesh = evaluated.to_mesh()
            vertices = np.array([tuple(matrix[:3, :3] @ np.array(v.co) + matrix[:3, 3])
                                 for v in mesh.vertices])
            evaluated.to_mesh_clear()
        result[obj.name] = dict(type=obj.type, chain=chain, matrix=matrix, V=vertices)
    return result


def nearest(ref, query):
    tree = kdtree.KDTree(len(ref))
    for index, vertex in enumerate(ref):
        tree.insert(Vector(vertex.tolist()), index)
    tree.balance()
    return np.array([tree.find(Vector(vertex.tolist()))[2] for vertex in query])


def verify(author, corrected):
    A, C = load(author), load(corrected)
    rep = {"objects_same_names": sorted(A) == sorted(C),
           "n_objects": [len(A), len(C)], "parts": {}}
    for name, a in A.items():
        c = C.get(name)
        if c is None:
            rep["parts"][name] = "missing"
            continue
        r = {"chain_same": a["chain"] == c["chain"],
             "matrix_max_dev": float(np.abs(a["matrix"] - c["matrix"]).max())}
        if a["V"] is not None:
            if name.startswith("Controller Body"):
                d = nearest(c["V"], a["V"])
                r["upstream_vertices_kept_within_1e-6_world"] = [int((d < 1e-6).sum()), len(d)]
                r["vertex_counts"] = [len(a["V"]), len(c["V"])]
            else:
                r["vertices_identical"] = (a["V"].shape == c["V"].shape
                                             and float(np.abs(a["V"] - c["V"]).max()) == 0.0)
        rep["parts"][name] = r
    rep["mismatching_objects"] = [
        name for name, value in rep["parts"].items()
        if value == "missing" or not value["chain_same"] or value["matrix_max_dev"] > 0
        or value.get("vertices_identical") is False]
    return rep


if __name__ == "__main__":
    author, corrected, report = sys.argv[sys.argv.index("--") + 1:][:3]
    result = verify(author, corrected)
    Path(report).write_text(json.dumps(result, indent=1), encoding="utf-8")
    print("VERIFY", json.dumps({"same_names": result["objects_same_names"],
                                "n": result["n_objects"],
                                "mismatch": result["mismatching_objects"]}))
