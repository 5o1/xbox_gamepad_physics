"""Append a corrected body primitive without rewriting the other author data.

The array order, float conversions, JSON serialization and tangent sign operation
are retained from chain_dryrun_20261128/transplant_body.py.
"""
import copy
import hashlib
import json
import struct
from pathlib import Path

import numpy as np

from .glb import primitive_arrays, read
from .verification import transplant_invariants


def transplant(author, corr, roundtrip, out):
    """Write the corrected author GLB and return the dry-run measurements."""
    JA, BA = read(author)
    JC, BC = read(corr)
    JR, BR = read(roundtrip)
    bm = next(i for i, m in enumerate(JA["meshes"])
              if m["name"].startswith("Controller Body"))
    bp = JA["meshes"][bm]["primitives"][0]
    A_att, A_idx = primitive_arrays(JA, BA, bp)
    R_att, R_idx = primitive_arrays(JR, BR, JR["meshes"][0]["primitives"][0])
    C_att, C_idx = primitive_arrays(JC, BC, JC["meshes"][0]["primitives"][0])
    if set(bp["attributes"]) != set(C_att):
        raise ValueError("Corrected body attributes differ from the author's: "
                         f"{sorted(bp['attributes'])} != {sorted(C_att)}")
    from scipy.spatial import cKDTree

    rep = {}
    # Match split vertices on position and UV together, exactly as in the dry run.
    key = lambda att: np.c_[att["POSITION"], att["TEXCOORD_0"] * 10.0]
    t = cKDTree(key(A_att))
    d, j = t.query(key(R_att))
    rep["roundtrip_position_uv_max_dev"] = float(d.max())
    rep["roundtrip_normal_min_dot"] = float((R_att["NORMAL"] * A_att["NORMAL"][j]).sum(1).min())
    rep["roundtrip_tangent_xyz_min_dot"] = float((R_att["TANGENT"][:, :3] * A_att["TANGENT"][j, :3]).sum(1).min())
    rep["roundtrip_tangent_w_same"] = float((R_att["TANGENT"][:, 3] == A_att["TANGENT"][j, 3]).mean())
    rep["roundtrip_vertices"] = [int(len(R_att["POSITION"])), int(len(A_att["POSITION"]))]
    rep["roundtrip_triangles"] = [int(len(R_idx) // 3), int(len(A_idx) // 3)]
    rep["attributes"] = {"author": sorted(A_att), "corrected": sorted(C_att)}
    tc = cKDTree(C_att["POSITION"])
    dc, _ = tc.query(A_att["POSITION"])
    rep["author_body_vertices_reproduced_within_1e-6"] = [int((dc < 1e-6).sum()), int(len(dc))]
    rep["corrected_triangles"] = int(len(C_idx) // 3)
    # Preserve the author's +dP/dv convention (dry-run tangent_check.py).
    C_att["TANGENT"] = C_att["TANGENT"].copy()
    C_att["TANGENT"][:, 3] *= -1.0
    rep["tangent_w_flipped_to_author_convention"] = True
    J = copy.deepcopy(JA)
    B = bytearray(BA)

    def pad4():
        while len(B) % 4:
            B.append(0)

    newacc = {}
    for key, arr in list(C_att.items()) + [("indices", C_idx.astype(np.uint32).reshape(-1, 1))]:
        pad4()
        off = len(B)
        data = np.ascontiguousarray(arr.astype(np.float32 if key != "indices" else np.uint32)).tobytes()
        B.extend(data)
        J["bufferViews"].append({"buffer": 0, "byteOffset": off, "byteLength": len(data),
                                 "target": 34963 if key == "indices" else 34962,
                                 "name": "corrected_controller_body_" + key.lower()})
        a = {"bufferView": len(J["bufferViews"]) - 1,
             "componentType": 5125 if key == "indices" else 5126,
             "count": int(len(arr)),
             "type": "SCALAR" if key == "indices" else {2: "VEC2", 3: "VEC3", 4: "VEC4"}[arr.shape[1]]}
        if key == "POSITION":
            a["min"] = arr.min(0).astype(float).tolist()
            a["max"] = arr.max(0).astype(float).tolist()
        J["accessors"].append(a)
        newacc[key] = len(J["accessors"]) - 1
    p = J["meshes"][bm]["primitives"][0]
    for key in p["attributes"]:
        p["attributes"][key] = newacc[key]
    p["indices"] = newacc["indices"]
    pad4()
    J["buffers"][0]["byteLength"] = len(B)
    js = json.dumps(J, separators=(",", ":")).encode()
    js += b" " * ((4 - len(js) % 4) % 4)
    glb = (struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(B))
           + struct.pack("<II", len(js), 0x4E4F534A) + js
           + struct.pack("<II", len(B), 0x004E4942) + bytes(B))
    Path(out).write_bytes(glb)
    rep.update(transplant_invariants(author, out))
    rep["sha256"] = {"author": hashlib.sha256(Path(author).read_bytes()).hexdigest(),
                      "corrected": hashlib.sha256(glb).hexdigest()}
    rep["old_body_accessors_left_unreferenced"] = sorted(set(bp["attributes"].values()) | {bp["indices"]})
    return rep
