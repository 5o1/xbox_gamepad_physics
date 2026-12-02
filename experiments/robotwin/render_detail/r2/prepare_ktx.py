"""Match SAPIEN's sRGB sampling view to the native UNORM prefilter's linear output."""

import argparse
import hashlib
import json
from pathlib import Path
import struct

import numpy as np

KTX2 = b"\xabKTX 20\xbb\r\n\x1a\n"


def encode_srgb(values):
    linear = values.astype(np.float64) / 255
    rgb = np.where(linear <= .0031308, linear * 12.92, 1.055 * linear ** (1 / 2.4) - .055)
    return np.rint(rgb * 255).astype(np.uint8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    environment = args.run / "r2/work/env"
    raw = (environment / "unit_raw.ktx").read_bytes()
    assert raw[:12] == KTX2
    fmt, type_size, width, height, depth, layers, faces, levels, compression = struct.unpack_from("<9I", raw, 12)
    assert (fmt, type_size, depth, layers, faces, levels, compression) == (37, 1, 0, 0, 6, 5, 0)
    assert width == height == 512
    corrected = bytearray(raw)
    summary = []
    for level in range(levels):
        start, size, uncompressed = struct.unpack_from("<3Q", raw, 80 + 24 * level)
        resolution = width >> level
        assert size == uncompressed == 6 * resolution**2 * 4
        src = np.frombuffer(raw, dtype=np.uint8, count=size, offset=start).reshape(-1, 4)
        dst = np.frombuffer(corrected, dtype=np.uint8, count=size, offset=start).reshape(-1, 4)
        dst[:, :3] = encode_srgb(src[:, :3])
        assert np.array_equal(dst[:, 3], src[:, 3])
        summary.append({"level": level, "size": resolution, "linear_RGB_mean": (src[:, :3].mean(axis=0)/255).tolist()})
    (environment / "unit_gamma.ktx").write_bytes(corrected)
    evidence = {"raw_sha256": hashlib.sha256(raw).hexdigest(),
                "gamma_sha256": hashlib.sha256(corrected).hexdigest(), "mips": summary}
    (args.run / "r2/output/ktx_control.json").write_text(json.dumps(evidence, indent=2) + "\n")


if __name__ == "__main__":
    main()
