"""Measurements from the dry-run transplant and tangent convention checks.

These helpers report observations; acceptance assertions live in tests/.
"""
import copy

import numpy as np

from .glb import acc, primitive_arrays, read


def transplant_invariants(author, corrected):
    """Measure preservation of the author JSON, BIN prefix and other meshes."""
    JA, BA = read(author)
    JC, BC = read(corrected)
    bm = next(i for i, m in enumerate(JA["meshes"])
              if m["name"].startswith("Controller Body"))
    a0, a1 = copy.deepcopy(JA), copy.deepcopy(JC)
    for value in (a0, a1):
        value["meshes"][bm]["primitives"][0]["attributes"] = "*"
        value["meshes"][bm]["primitives"][0]["indices"] = "*"
        value["buffers"][0]["byteLength"] = "*"
    a1["accessors"] = a1["accessors"][:len(JA["accessors"])]
    a1["bufferViews"] = a1["bufferViews"][:len(JA["bufferViews"])]
    other_parts = {}
    for index, mesh in enumerate(JA["meshes"]):
        if index == bm:
            continue
        same = mesh == JC["meshes"][index]
        for pa, pc in zip(mesh["primitives"], JC["meshes"][index]["primitives"]):
            aa, ai = primitive_arrays(JA, BA, pa)
            ca, ci = primitive_arrays(JC, BC, pc)
            same = (same and aa.keys() == ca.keys() and ai.tobytes() == ci.tobytes()
                    and all(aa[key].tobytes() == ca[key].tobytes() for key in aa))
        other_parts[mesh["name"]] = bool(same)
    return {"json_identical_except_body_primitive_refs_and_appended": a0 == a1,
            "bin_prefix_identical": BC[:len(BA)] == BA,
            "other_parts_byte_identical": other_parts}


def tangent_check(path):
    """Measure stored bitangent agreement with +dP/dv, as in tangent_check.py."""
    J, B = read(path)
    result = []
    for mesh in J["meshes"]:
        if not mesh["name"].startswith("Controller Body"):
            continue
        p = mesh["primitives"][0]
        P = acc(J, B, p["attributes"]["POSITION"])
        N = acc(J, B, p["attributes"]["NORMAL"])
        T = acc(J, B, p["attributes"]["TANGENT"])
        UV = acc(J, B, p["attributes"]["TEXCOORD_0"])
        I = acc(J, B, p["indices"]).reshape(-1, 3)
        e1, e2 = P[I[:, 1]] - P[I[:, 0]], P[I[:, 2]] - P[I[:, 0]]
        d1, d2 = UV[I[:, 1]] - UV[I[:, 0]], UV[I[:, 2]] - UV[I[:, 0]]
        r = d1[:, 0] * d2[:, 1] - d2[:, 0] * d1[:, 1]
        ok = np.abs(r) > 1e-12
        Bv = (e2 * d1[:, :1] - e1 * d2[:, :1]) / np.where(ok, r, 1)[:, None]
        agree = []
        for k in range(3):
            v = I[:, k]
            bt = np.cross(N[v], T[v, :3]) * T[v, 3:4]
            agree.append(np.sign((bt * Bv).sum(1))[ok])
        agree = np.concatenate(agree)
        result.append({"mesh": mesh["name"], "vertices": len(P),
                       "w_values": sorted(set(np.round(T[:, 3], 3).tolist())),
                       "valid_triangle_corners": int(len(agree)),
                       "fraction_along_positive_dP_dv": float((agree > 0).mean())})
    return result
