"""Append a diagnostic NORMAL field without changing source geometry or defaults."""
import copy
import json
from pathlib import Path
import struct
import numpy as np

from .glb import read


def write_normal_candidate(source, output, normals=None, *, mode="current"):
    source, output = Path(source), Path(output)
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    if mode == "current":
        output.write_bytes(source.read_bytes())
        return output
    if mode not in ("correspondence", "geometric"):
        raise ValueError(f"Unknown normal candidate mode: {mode}")
    document, binary = read(source)
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    primitive = body["primitives"][0]
    count = document["accessors"][primitive["attributes"]["POSITION"]]["count"]
    values = np.asarray(normals, dtype="<f4")
    if values.shape != (count,3) or not np.isfinite(values).all():
        raise ValueError("Candidate NORMAL array must be finite and match the existing vertex-record domain")
    document = copy.deepcopy(document)
    data = bytearray(binary)
    while len(data)%4:
        data.append(0)
    offset = len(data)
    data.extend(np.ascontiguousarray(values).tobytes())
    document["bufferViews"].append({"buffer":0,"byteOffset":offset,"byteLength":values.nbytes,"target":34962})
    document["accessors"].append({"bufferView":len(document["bufferViews"])-1,"componentType":5126,
                                  "count":count,"type":"VEC3"})
    body = next(mesh for mesh in document["meshes"] if mesh["name"].startswith("Controller Body"))
    body["primitives"][0]["attributes"]["NORMAL"] = len(document["accessors"])-1
    document["buffers"][0]["byteLength"] = len(data)
    encoded = json.dumps(document,separators=(",",":")).encode()
    encoded += b" "*((-len(encoded))%4)
    output.write_bytes(struct.pack("<III",0x46546C67,2,28+len(encoded)+len(data))
        +struct.pack("<II",len(encoded),0x4E4F534A)+encoded
        +struct.pack("<II",len(data),0x004E4942)+data)
    return output


def write_corner_normal_candidate(source, output, corner_normals, *, mode):
    """Encode a split corner field losslessly by duplicating attribute records.

    This is opt-in and must only be used when a caller's geometry gate explicitly
    permits representation changes with exact oriented-corner equivalence.
    Existing distinct records are never merged, and the original BIN is retained.
    """
    if mode not in ("correspondence", "geometric"):
        raise ValueError("Corner normal encoding requires an explicit candidate mode")
    from .glb import primitive_arrays
    source, output = Path(source), Path(output)
    if output.exists():
        raise FileExistsError(output)
    document, binary = read(source)
    body_index = next(index for index, mesh in enumerate(document["meshes"])
                      if mesh["name"].startswith("Controller Body"))
    primitive = document["meshes"][body_index]["primitives"][0]
    arrays, original_indices = primitive_arrays(document, binary, primitive)
    indices = original_indices.reshape(-1)
    values = np.asarray(corner_normals, dtype="<f4").reshape(-1, 3)
    if len(values) != len(indices) or not np.isfinite(values).all():
        raise ValueError("A finite candidate normal is required for each original indexed corner")
    rows = list(range(len(arrays["POSITION"])))
    normal_rows = [normal.copy() for normal in arrays["NORMAL"]]
    assigned = set()
    lookup = {}
    new_indices = []
    for old_index, normal in zip(indices, values):
        old_index = int(old_index)
        key = (old_index, normal.tobytes())
        if key not in lookup:
            if old_index not in assigned:
                assigned.add(old_index)
                target = old_index
                normal_rows[target] = normal.copy()
            else:
                target = len(rows)
                rows.append(old_index)
                normal_rows.append(normal.copy())
            lookup[key] = target
        new_indices.append(lookup[key])
    changed = {key: np.ascontiguousarray(value[rows]) for key, value in arrays.items()}
    changed["NORMAL"] = np.asarray(normal_rows, dtype="<f4")
    changed["indices"] = np.asarray(new_indices, dtype="<u4").reshape(-1, 1)
    document = copy.deepcopy(document)
    data = bytearray(binary)
    references = {}
    for key, array in changed.items():
        while len(data)%4:
            data.append(0)
        offset = len(data)
        data.extend(array.tobytes())
        document["bufferViews"].append({"buffer":0,"byteOffset":offset,"byteLength":array.nbytes,
                                        "target":34963 if key=="indices" else 34962})
        old_reference = primitive["indices"] if key=="indices" else primitive["attributes"][key]
        accessor = copy.deepcopy(document["accessors"][old_reference])
        accessor["bufferView"] = len(document["bufferViews"])-1
        accessor.pop("byteOffset",None)
        accessor["count"] = len(array)
        if key=="indices":
            accessor["componentType"] = 5125
        document["accessors"].append(accessor)
        references[key] = len(document["accessors"])-1
    result = document["meshes"][body_index]["primitives"][0]
    result["attributes"] = {key:references[key] for key in arrays}
    result["indices"] = references["indices"]
    while len(data)%4:
        data.append(0)
    document["buffers"][0]["byteLength"] = len(data)
    encoded = json.dumps(document,separators=(",",":")).encode()
    encoded += b" "*((-len(encoded))%4)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_bytes(struct.pack("<III",0x46546C67,2,28+len(encoded)+len(data))
        +struct.pack("<II",len(encoded),0x4E4F534A)+encoded
        +struct.pack("<II",len(data),0x004E4942)+data)
    return {"original_vertex_records":len(arrays["POSITION"]),"candidate_vertex_records":len(rows),
            "duplicated_vertex_records":len(rows)-len(arrays["POSITION"]),
            "encoding":"lossless corner-normal record splits; no old-record merging"}
