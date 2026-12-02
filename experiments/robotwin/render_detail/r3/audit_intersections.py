"""Audit authored and trial geometry with Blender's triangle BVH."""

import json
from pathlib import Path
import sys

import numpy as np
from mathutils.bvhtree import BVHTree


def tree(vertices, faces):
    return BVHTree.FromPolygons(vertices.tolist(), faces.tolist(), all_triangles=True, epsilon=0.0)


def pairs(left, right):
    return sorted([int(i), int(j)] for i, j in left.overlap(right))


def audit(vertices, opaque, cap_v, cap_f, glyph, dark, canon):
    cap = tree(cap_v, cap_f)
    fg = opaque[glyph]
    fd = opaque[dark]
    g = tree(vertices, fg)
    d = tree(vertices, fd)
    shared = np.stack([np.isin(canon[fg], face).any(axis=1) for face in canon[fg]])
    self_hits = sorted([int(glyph[i]), int(glyph[j])] for i, j in g.overlap(g)
                       if i < j and not shared[i, j])
    report = {"glyph_self_nonadjacent": self_hits, "glyph_cap": [],
              "glyph_dark": [], "dark_cap": pairs(d, cap)}
    report["glyph_cap"] = [[int(glyph[i]), j] for i, j in pairs(g, cap)]
    report["glyph_dark"] = [[int(glyph[i]), int(dark[j])] for i, j in pairs(g, d)]
    triangles = vertices[fg]
    areas = np.linalg.norm(np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0]), axis=1)/2
    report["glyph_degenerate_faces"] = glyph[areas <= 1e-8].tolist()
    return report


arguments = sys.argv[sys.argv.index("--") + 1:]
run = Path(arguments[0])
method = arguments[1]
root = run / "r3"
source = np.load(root / f"work/glyph_trial_{method}.npz")
result = {}
for key in "ABXY":
    a = {name.removeprefix(key+"_"): source[name] for name in source.files if name.startswith(key+"_")}
    glyph = np.sort(np.concatenate((a["top"], a["walls"])))
    args = (a["opaque_faces"], a["cap_vertices_mm"], a["cap_faces"], glyph, a["dark"], a["canon"])
    original = audit(a["vertices_mm"], *args)
    current = audit(a["proposed_vertices_mm"], *args)
    added = {k: [p for p in hits if p not in original[k]] for k, hits in current.items()}
    result[key] = {"baseline": original, "trial": current, "added": added}
    print(key, "baseline", {k:len(v) for k,v in original.items()},
          "trial", {k:len(v) for k,v in current.items()},
          "new", {k:len(v) for k,v in added.items()}, flush=True)
(root / f"output/intersection_audit_{method}.json").write_text(json.dumps(result, indent=2) + "\n")
