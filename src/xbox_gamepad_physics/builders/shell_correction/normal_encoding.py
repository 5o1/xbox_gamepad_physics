"""Losslessly encode a generated N2w corner-normal field in a body GLB."""
import copy
import json
from pathlib import Path
import struct
import numpy as np
from .glb import read


def write_corner_normals(source, output, corner_normals):
    """Encode a split corner field losslessly by duplicating attribute records.

    This is opt-in and must only be used when a caller's geometry gate explicitly
    permits representation changes with exact oriented-corner equivalence.
    Existing distinct records are never merged, and the original BIN is retained.
    """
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
        raise ValueError("A finite generated normal is required for each original indexed corner")
    # A fully split corner domain is independent of the superseded normal
    # field's vertex deduplication and cannot merge any old geometry record.
    changed = {key: np.ascontiguousarray(value[indices]) for key, value in arrays.items()}
    changed["NORMAL"] = values
    changed["indices"] = np.arange(len(indices), dtype="<u4").reshape(-1, 1)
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
    return {"original_vertex_records":len(arrays["POSITION"]),"candidate_vertex_records":len(indices),
            "duplicated_vertex_records":len(indices)-len(arrays["POSITION"]),
            "encoding":"fully split indexed-corner domain; no old-record merging"}
