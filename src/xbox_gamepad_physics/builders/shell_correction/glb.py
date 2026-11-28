"""GLB array helpers ported from the 2026-11-28 dry-run transplant."""
import json
import struct
from pathlib import Path

import numpy as np

CT = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}
NC = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def read(path):
    """Read the embedded JSON and BIN chunks of a version 2 binary glTF."""
    b = Path(path).read_bytes()
    if len(b) < 20 or struct.unpack("<II", b[:8]) != (0x46546C67, 2):
        raise ValueError(f"Not a version 2 GLB: {path}")
    n = struct.unpack("<I", b[12:16])[0]
    J = json.loads(b[20:20 + n])
    o = 20 + n
    m = struct.unpack("<I", b[o:o + 4])[0]
    B = b[o + 8:o + 8 + m]
    if len(B) != m:
        raise ValueError(f"Truncated embedded GLB buffer: {path}")
    return J, B


def acc(J, B, i):
    """Read a dense scalar/vector accessor, including interleaved byte strides."""
    a = J["accessors"][i]
    bv = J["bufferViews"][a["bufferView"]]
    dt = np.dtype(CT[a["componentType"]])
    k = NC[a["type"]]
    st = bv.get("byteStride", dt.itemsize * k)
    off = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    raw = np.frombuffer(B, dtype=np.uint8,
                        count=st * (a["count"] - 1) + dt.itemsize * k, offset=off)
    idx = np.arange(a["count"])[:, None] * st + np.arange(dt.itemsize * k)[None, :]
    return raw[idx].reshape(-1).view(dt).reshape(a["count"], k)


def primitive_arrays(J, B, primitive):
    return ({key: acc(J, B, value) for key, value in primitive["attributes"].items()},
            acc(J, B, primitive["indices"]).reshape(-1))
