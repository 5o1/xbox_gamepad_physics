#!/usr/bin/env python3
"""Measure G3 reproduction on the compute node; never used by runtime builders.

The tolerance is fixed at 1e-6 in source-native glTF coordinate and UV units.
Indexed arrays are compared first. If an exporter changes indexing, positions
and UVs establish a one-to-one vertex correspondence within that same tolerance;
oriented triangle multisets then compare topology independently of face order.
Duplicate corners with identical position and UV are treated as equivalent only
for the additional corner-topology diagnostic, which is reported separately.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path
import struct
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import maximum_bipartite_matching

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from xbox_gamepad_physics.asset_versions import resolve_asset

TOLERANCE = 1e-6
COMPONENTS = {5120: "i1", 5121: "u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
WIDTHS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def read_glb(path):
    raw = path.read_bytes()
    if struct.unpack_from("<III", raw) != (0x46546C67, 2, len(raw)):
        raise ValueError(f"{path}: invalid GLB header")
    chunks = {}
    offset = 12
    while offset < len(raw):
        length, kind = struct.unpack_from("<II", raw, offset)
        chunks[kind] = raw[offset + 8:offset + 8 + length]
        offset += 8 + length
    return json.loads(chunks[0x4E4F534A]), chunks[0x004E4942]


def accessor(document, binary, index):
    item = document["accessors"][index]
    if "sparse" in item:
        raise ValueError("G3 comparison requires ordinary, non-sparse accessors")
    view = document["bufferViews"][item["bufferView"]]
    dtype = np.dtype(COMPONENTS[item["componentType"]])
    width = WIDTHS[item["type"]]
    return np.ndarray((item["count"], width), dtype=dtype, buffer=binary,
                      offset=view.get("byteOffset", 0) + item.get("byteOffset", 0),
                      strides=(view.get("byteStride", width * dtype.itemsize), dtype.itemsize)).copy()


def embedded_images(document, binary):
    result = []
    for item in document.get("images", []):
        if "bufferView" not in item:
            raise ValueError("G3 comparison expects embedded GLB textures")
        view = document["bufferViews"][item["bufferView"]]
        start = view.get("byteOffset", 0)
        result.append(binary[start:start + view["byteLength"]])
    return result


def semantic_images(document, binary):
    """Identify texture payloads by their glTF material slot, never image order."""
    images = embedded_images(document, binary)
    result = {}

    def visit(value, path):
        if not isinstance(value, dict):
            return
        for key, item in value.items():
            child = f"{path}.{key}"
            if key.endswith("Texture") and isinstance(item, dict) and "index" in item:
                texture = document["textures"][item["index"]]
                result[child] = images[texture["source"]]
            else:
                visit(item, child)

    for index, material in enumerate(document.get("materials", [])):
        visit(material, f"materials[{index}]")
    return result


def vertex_incidence(part):
    faces = np.concatenate([indices for _, indices in part["groups"]])
    counts = np.bincount(faces.ravel(), minlength=len(part["position"]))
    return {"used_vertex_ids": int(np.count_nonzero(counts)),
            "shared_vertex_ids": int(np.count_nonzero(counts > 1)),
            "distinct_position_uv_vertices": len({tuple(p) + tuple(u) for p, u in zip(part["position"], part["uv"])}),
            "vertex_corner_incidence_histogram": dict(sorted(Counter(map(int, counts)).items()))}


def nearest_deviations(reviewed, generated):
    """Symmetric many-to-one diagnostics; these never establish topology."""
    position_max, uv_max = 0.0, 0.0
    for source, target in ((reviewed, generated), (generated, reviewed)):
        tree = cKDTree(target["position"])
        for pos, uv in zip(source["position"], source["uv"]):
            candidates = tree.query_ball_point(pos, TOLERANCE, p=np.inf)
            if not candidates:
                candidates = [int(tree.query(pos, p=np.inf)[1])]
            # First minimize UV error among spatial candidates, then position.
            other = min(candidates, key=lambda i: (float(np.max(np.abs(target["uv"][i] - uv))),
                                                   float(np.max(np.abs(target["position"][i] - pos)))))
            position_max = max(position_max, float(np.max(np.abs(target["position"][other] - pos))))
            uv_max = max(uv_max, float(np.max(np.abs(target["uv"][other] - uv))))
    return position_max, uv_max


def triangle_corner_comparison(reviewed, generated):
    """Match whole oriented triangles, allowing only cyclic corner rotations.

    This diagnostic preserves position/UV correlation and material alpha groups.
    It does not establish that duplicate corner vertex IDs have equal adjacency.
    """
    old_groups = {mode: indices for mode, indices in reviewed["groups"]}
    new_groups = {mode: indices for mode, indices in generated["groups"]}
    count, matched, position_max, uv_max = 0, 0, 0.0, 0.0
    if old_groups.keys() != new_groups.keys():
        return {"matched": False, "matched_triangles": 0, "triangles": sum(len(x) for x in old_groups.values()),
                "max_vertex_deviation_native": None, "max_uv_deviation": None}
    for mode, old_indices in old_groups.items():
        new_indices = new_groups[mode]
        old = np.concatenate((reviewed["position"][old_indices], reviewed["uv"][old_indices]), axis=2)
        new = np.concatenate((generated["position"][new_indices], generated["uv"][new_indices]), axis=2)
        count += len(old)
        tree = cKDTree(old.reshape(len(old), -1))
        edges = {}
        for rotation in range(3):
            rolled = np.roll(new, rotation, axis=1)
            for index, candidates in enumerate(tree.query_ball_point(rolled.reshape(len(new), -1), TOLERANCE, p=np.inf)):
                for other in candidates:
                    deviation = np.abs(old[other] - rolled[index])
                    values = (float(np.max(deviation[:, :3])), float(np.max(deviation[:, 3:])))
                    key = (index, other)
                    if key not in edges or max(values) < max(edges[key]):
                        edges[key] = values
        rows, cols = zip(*edges) if edges else ([], [])
        graph = csr_matrix((np.ones(len(edges), dtype=np.int8), (rows, cols)), shape=(len(new), len(old)))
        mapping = maximum_bipartite_matching(graph, perm_type="column")
        matched += int(np.count_nonzero(mapping >= 0))
        for index, other in enumerate(mapping):
            if other >= 0:
                dp, du = edges[index, int(other)]
                position_max, uv_max = max(position_max, dp), max(uv_max, du)
        if len(old) != len(new):
            return {"matched": False, "matched_triangles": matched, "triangles": count,
                    "max_vertex_deviation_native": position_max, "max_uv_deviation": uv_max}
    return {"matched": matched == count, "matched_triangles": matched, "triangles": count,
            "max_vertex_deviation_native": position_max, "max_uv_deviation": uv_max}


def parts(document, binary):
    result = {}
    for node in document["nodes"]:
        if "mesh" not in node:
            continue
        mesh = document["meshes"][node["mesh"]]
        positions, uvs, groups, attributes = [], [], [], {}
        vertex_offset = 0
        for primitive in mesh["primitives"]:
            if primitive.get("mode", 4) != 4:
                raise ValueError("G3 comparison expects triangles")
            key = (primitive["attributes"]["POSITION"], primitive["attributes"]["TEXCOORD_0"])
            if key not in attributes:
                pos = accessor(document, binary, key[0]).astype(np.float64)
                uv = accessor(document, binary, key[1]).astype(np.float64)
                if len(pos) != len(uv):
                    raise ValueError("position and UV accessor counts differ")
                attributes[key] = vertex_offset
                positions.append(pos)
                uvs.append(uv)
                vertex_offset += len(pos)
            indices = accessor(document, binary, primitive["indices"]).reshape(-1, 3).astype(np.int64)
            material = document.get("materials", [{}])[primitive.get("material", 0)]
            groups.append((material.get("alphaMode", "OPAQUE"), indices + attributes[key]))
        name = node.get("name", mesh.get("name", str(node["mesh"])))
        if name in result:
            raise ValueError(f"duplicate part name: {name}")
        result[name] = {"position": np.concatenate(positions), "uv": np.concatenate(uvs), "groups": groups,
                        "transform": {key: node[key] for key in ("matrix", "translation", "rotation", "scale") if key in node}}
    return result


def oriented_faces(groups, mapping=None):
    result = Counter()
    for mode, indices in groups:
        if mapping is not None:
            indices = mapping[indices]
        for row in indices:
            a, b, c = map(int, row)
            result[(mode, min((a, b, c), (b, c, a), (c, a, b)))] += 1
    return result


def topology_bijection(graph, reviewed_groups, generated_groups, limit=10000):
    """Try ambiguous duplicate-corner bijections without changing tolerances.

    A generic maximum bipartite matching chooses duplicate vertex IDs arbitrarily.
    Only a bijection reproducing the full oriented indexed-face multiset passes.
    The bounded search reports exhaustion rather than claiming non-isomorphism.
    """
    mapping = np.full(graph.shape[0], -1, dtype=np.int64)
    candidates = [list(map(int, graph.indices[graph.indptr[i]:graph.indptr[i + 1]])) for i in range(graph.shape[0])]
    used, ambiguous = set(), []
    for index, options in enumerate(candidates):
        if len(options) == 1 and options[0] not in used:
            mapping[index] = options[0]
            used.add(options[0])
        else:
            ambiguous.append(index)
    expected = oriented_faces(reviewed_groups)
    attempts = 0

    def search(pending):
        nonlocal attempts
        if attempts >= limit:
            return False
        if not pending:
            attempts += 1
            return oriented_faces(generated_groups, mapping) == expected
        index = min(pending, key=lambda row: len(set(candidates[row]) - used))
        remaining = [row for row in pending if row != index]
        for target in candidates[index]:
            if target in used:
                continue
            mapping[index] = target
            used.add(target)
            if search(remaining):
                return True
            used.remove(target)
            mapping[index] = -1
        return False

    found = search(ambiguous)
    return mapping if found else None, attempts, attempts >= limit


def compare_part(name, reviewed, generated):
    rp, gp = reviewed["position"], generated["position"]
    ru, gu = reviewed["uv"], generated["uv"]
    reviewed_counts = Counter()
    generated_counts = Counter()
    for mode, faces in reviewed["groups"]:
        reviewed_counts[mode] += len(faces)
    for mode, faces in generated["groups"]:
        generated_counts[mode] += len(faces)
    indices_equal = (len(reviewed["groups"]) == len(generated["groups"]) and all(
        rm == gm and np.array_equal(ri, gi)
        for (rm, ri), (gm, gi) in zip(reviewed["groups"], generated["groups"])))
    direct_position = float(np.max(np.abs(rp - gp))) if rp.shape == gp.shape else None
    direct_uv = float(np.max(np.abs(ru - gu))) if ru.shape == gu.shape else None
    result = {"part": name, "reviewed_triangles": sum(reviewed_counts.values()),
              "generated_triangles": sum(generated_counts.values()),
              "reviewed_vertices": len(rp), "generated_vertices": len(gp),
              "reviewed_groups": dict(reviewed_counts), "generated_groups": dict(generated_counts),
              "direct_indices_equal": indices_equal, "direct_max_vertex_deviation_native": direct_position,
              "direct_max_uv_deviation": direct_uv, "node_transforms_equal": reviewed["transform"] == generated["transform"],
              "topology_match": False, "max_vertex_deviation_native": None, "max_uv_deviation": None,
              "corner_topology_match": False, "correspondence_method": None}
    result["reviewed_vertex_incidence"] = vertex_incidence(reviewed)
    result["generated_vertex_incidence"] = vertex_incidence(generated)
    nearest_position, nearest_uv = nearest_deviations(reviewed, generated)
    result["symmetric_nearest_position_deviation_native"] = nearest_position
    result["symmetric_nearest_uv_deviation_with_spatial_candidates"] = nearest_uv
    result["triangle_corner_correspondence"] = triangle_corner_comparison(reviewed, generated)
    if (indices_equal and direct_position is not None and direct_uv is not None
            and direct_position <= TOLERANCE and direct_uv <= TOLERANCE):
        result.update(topology_match=True, corner_topology_match=True,
                      max_vertex_deviation_native=direct_position, max_uv_deviation=direct_uv,
                      correspondence_method="direct indexed vertex arrays")
    else:
        # A box query enforces a maximum coordinate deviation, not a larger
        # Euclidean threshold that could silently relax one of the tolerances.
        tree = cKDTree(rp)
        rows, columns = [], []
        for index, candidates in enumerate(tree.query_ball_point(gp, TOLERANCE, p=np.inf)):
            for other in candidates:
                if np.max(np.abs(ru[other] - gu[index])) <= TOLERANCE:
                    rows.append(index)
                    columns.append(other)
        graph = csr_matrix((np.ones(len(rows), dtype=np.int8), (rows, columns)), shape=(len(gp), len(rp)))
        matching = maximum_bipartite_matching(graph, perm_type="column")
        if len(rp) == len(gp) and np.all(matching >= 0):
            topology_matches = oriented_faces(reviewed["groups"]) == oriented_faces(generated["groups"], matching)
            if not topology_matches:
                alternative, attempts, exhausted = topology_bijection(graph, reviewed["groups"], generated["groups"])
                result["duplicate_bijections_examined"] = attempts
                result["duplicate_bijection_search_exhausted"] = exhausted
                if alternative is not None:
                    matching, topology_matches = alternative, True
            result.update(max_vertex_deviation_native=float(np.max(np.abs(rp[matching] - gp))),
                          max_uv_deviation=float(np.max(np.abs(ru[matching] - gu))),
                          topology_match=topology_matches,
                          correspondence_method="one-to-one position+UV correspondence at fixed 1e-6; oriented face multiset")
        # Duplicate seam vertices can admit several bijections. This additional
        # diagnostic canonicalizes exactly equal reviewed position+UV corners;
        # it never upgrades a failed indexed topology result to a G3 pass.
        classes, reviewed_classes = {}, []
        for pos, uv in zip(rp, ru):
            key = tuple(pos) + tuple(uv)
            reviewed_classes.append(classes.setdefault(key, len(classes)))
        reviewed_classes = np.asarray(reviewed_classes, dtype=np.int64)
        generated_classes = np.full(len(gp), -1, dtype=np.int64)
        for index in range(len(gp)):
            candidate_classes = set(reviewed_classes[graph.indices[graph.indptr[index]:graph.indptr[index + 1]]])
            if len(candidate_classes) == 1:
                generated_classes[index] = candidate_classes.pop()
        if np.all(generated_classes >= 0):
            result["corner_topology_match"] = (oriented_faces(reviewed["groups"], reviewed_classes)
                                                 == oriented_faces(generated["groups"], generated_classes))
    if result["max_vertex_deviation_native"] is None:
        result["max_vertex_deviation_native"] = nearest_position
        result["max_uv_deviation"] = nearest_uv
        result["correspondence_method"] = "symmetric many-to-one spatial/UV nearest diagnostic; no vertex bijection; topology remains failed"
    result["passed"] = (result["topology_match"] and result["node_transforms_equal"]
                        and reviewed_counts == generated_counts
                        and result["max_vertex_deviation_native"] is not None
                        and result["max_vertex_deviation_native"] <= TOLERANCE
                        and result["max_uv_deviation"] <= TOLERANCE)
    return result


def latest_generated(root, resource, reviewed_root):
    reviewed_ids = {path.name for path in (reviewed_root / resource).iterdir() if path.is_dir()}
    candidates = []
    for path in (root / resource).iterdir():
        metadata = path / "version.json"
        if path.is_dir() and path.name not in reviewed_ids and metadata.is_file():
            data = json.loads(metadata.read_text())
            candidates.append((data.get("created") or "", data["version"], path))
    if not candidates:
        raise ValueError(f"{root / resource}: no newly generated version distinct from reviewed versions")
    return max(candidates)[2]


def glb_path(directory, resource):
    if resource == "static_visual":
        inventory = json.loads((directory / "inventory.json").read_text())
        return directory / inventory["assembled_glb"]
    return directory / "visual_meshbase.glb"


def compare_resource(reviewed_root, generated_root, resource):
    reviewed = resolve_asset(reviewed_root, resource)
    generated = latest_generated(generated_root, resource, reviewed_root)
    old_glb, new_glb = glb_path(reviewed, resource), glb_path(generated, resource)
    old_doc, old_bin = read_glb(old_glb)
    new_doc, new_bin = read_glb(new_glb)
    old_parts, new_parts = parts(old_doc, old_bin), parts(new_doc, new_bin)
    rows = [compare_part(name, old_parts[name], new_parts[name]) for name in sorted(old_parts.keys() & new_parts.keys())]
    old_images, new_images = embedded_images(old_doc, old_bin), embedded_images(new_doc, new_bin)
    image_rows = [{"image_index": index, "reviewed_bytes": len(old), "generated_bytes": len(new),
                   "byte_identical": old == new} for index, (old, new) in enumerate(zip(old_images, new_images))]
    old_slots, new_slots = semantic_images(old_doc, old_bin), semantic_images(new_doc, new_bin)
    slot_rows = [{"material_slot": slot, "reviewed_bytes": len(old_slots[slot]) if slot in old_slots else None,
                  "generated_bytes": len(new_slots[slot]) if slot in new_slots else None,
                  "byte_identical": slot in old_slots and slot in new_slots and old_slots[slot] == new_slots[slot]}
                 for slot in sorted(old_slots.keys() | new_slots.keys())]
    textures_equal = old_slots.keys() == new_slots.keys() and all(row["byte_identical"] for row in slot_rows)
    old_objs = {path.name: path for path in reviewed.glob("*.obj")}
    new_objs = {path.name: path for path in generated.glob("*.obj")}
    obj_rows = [{"file": name, "byte_identical": old_objs[name].read_bytes() == new_objs[name].read_bytes()}
                for name in sorted(old_objs.keys() & new_objs.keys())]
    return {"resource": resource, "reviewed_version": reviewed.name, "generated_version": generated.name,
            "reviewed_glb": str(old_glb), "generated_glb": str(new_glb),
            "glb_byte_identical": old_glb.read_bytes() == new_glb.read_bytes(),
            "part_names_equal": old_parts.keys() == new_parts.keys(),
            "parts_only_in_reviewed": sorted(old_parts.keys() - new_parts.keys()),
            "parts_only_in_generated": sorted(new_parts.keys() - old_parts.keys()),
            "parts": rows, "embedded_textures": image_rows,
            "semantic_texture_slots": slot_rows, "texture_slot_names_equal": old_slots.keys() == new_slots.keys(),
            "texture_slots_only_in_reviewed": sorted(old_slots.keys() - new_slots.keys()),
            "texture_slots_only_in_generated": sorted(new_slots.keys() - old_slots.keys()),
            "texture_bytes_identical": textures_equal,
            "obj_names_equal": old_objs.keys() == new_objs.keys(), "obj_files": obj_rows,
            "passed": old_parts.keys() == new_parts.keys() and all(row["passed"] for row in rows)
                      and textures_equal}


def markdown(report):
    lines = ["# G3 baseline reproduction measurements", "", f"Fixed coordinate and UV tolerance: {TOLERANCE:g}.", "",
             "Topology compares oriented triangle multisets after an identity or one-to-one position/UV vertex correspondence. "
             "Exact-equal duplicate corner classes are a separate diagnostic and never turn a failed indexed topology into a pass.", ""]
    for item in report["resources"]:
        lines += [f"## {item['resource']}", "", f"Versions: `{item['reviewed_version']}` → `{item['generated_version']}`. "
                  f"GLB bitwise equal: {item['glb_byte_identical']}; texture bytes equal: {item['texture_bytes_identical']}.", "",
                  "| Part | Reviewed triangles | Generated triangles | Indexed topology | Triangle corner correspondence | Max vertex deviation (native) | Max UV deviation | Pass |",
                  "|---|---:|---:|---|---|---:|---:|---|"]
        for row in item["parts"]:
            pos = "unmatched" if row["max_vertex_deviation_native"] is None else f"{row['max_vertex_deviation_native']:.12g}"
            uv = "unmatched" if row["max_uv_deviation"] is None else f"{row['max_uv_deviation']:.12g}"
            lines.append(f"| {row['part']} | {row['reviewed_triangles']} | {row['generated_triangles']} | {row['topology_match']} | {row['triangle_corner_correspondence']['matched']} | {pos} | {uv} | {row['passed']} |")
        lines += ["", "OBJ bitwise equality: " + (", ".join(f"`{row['file']}`={row['byte_identical']}" for row in item["obj_files"]) or "not applicable"), ""]
        lines += ["Texture comparison uses glTF material slots, independent of image order:", "",
                  "| Material slot | Reviewed bytes | Generated bytes | Byte identical |", "|---|---:|---:|---|"]
        for row in item["semantic_texture_slots"]:
            lines.append(f"| {row['material_slot']} | {row['reviewed_bytes']} | {row['generated_bytes']} | {row['byte_identical']} |")
        lines += ["", "Vertex incidence (shared means a vertex ID used by more than one triangle corner):", "",
                  "| Part | Reviewed vertices / used / shared IDs / unique position+UV | Generated vertices / used / shared IDs / unique position+UV |", "|---|---|---|"]
        for row in item["parts"]:
            values = []
            for prefix in ("reviewed", "generated"):
                incidence = row[f"{prefix}_vertex_incidence"]
                values.append(f"{row[f'{prefix}_vertices']} / {incidence['used_vertex_ids']} / {incidence['shared_vertex_ids']} / {incidence['distinct_position_uv_vertices']}")
            lines.append(f"| {row['part']} | {values[0]} | {values[1]} |")
        lines += ["", "When no vertex bijection exists, the reported deviation is explicitly a symmetric many-to-one nearest diagnostic; "
                  "it does not upgrade the indexed topology or G3 result. Whole-triangle corner correspondence is also diagnostic and preserves winding and material groups.", ""]
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reviewed-root", type=Path, required=True)
    parser.add_argument("--generated-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="JSON evidence; adjacent .md is written too")
    args = parser.parse_args()
    report = {"schema_version": 1, "tolerance_native_and_uv": TOLERANCE,
              "resources": [compare_resource(args.reviewed_root, args.generated_root, resource)
                            for resource in ("static_visual", "visual_meshbase")]}
    report["passed"] = all(item["passed"] for item in report["resources"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    args.output.with_suffix(".md").write_text(markdown(report))
    print(json.dumps({"passed": report["passed"], "output": str(args.output)}))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
