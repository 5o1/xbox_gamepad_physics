"""Build paired cube faces with matched linear content for the a5 prefilter test."""

from pathlib import Path
import struct
import sys
import zlib

import bpy
import numpy as np


def write_exr(path, rgb):
    """Write uncompressed, scanline OpenEXR with explicit half-float RGBA."""
    height, width = rgb.shape[:2]

    def attr(name, kind, value):
        return name + b"\0" + kind + b"\0" + struct.pack("<I", len(value)) + value

    channels = b"".join(ch + b"\0" + struct.pack("<iB3xii", 1, 0, 1, 1) for ch in (b"A", b"B", b"G", b"R"))
    win = struct.pack("<4i", 0, 0, width - 1, height - 1)
    header = struct.pack("<II", 20000630, 2) + b"".join([
        attr(b"channels", b"chlist", channels + b"\0"),
        attr(b"compression", b"compression", b"\0"),
        attr(b"dataWindow", b"box2i", win),
        attr(b"displayWindow", b"box2i", win),
        attr(b"lineOrder", b"lineOrder", b"\0"),
        attr(b"pixelAspectRatio", b"float", struct.pack("<f", 1)),
        attr(b"screenWindowCenter", b"v2f", struct.pack("<ff", 0, 0)),
        attr(b"screenWindowWidth", b"float", struct.pack("<f", 1)),
    ]) + b"\0"
    first_line = len(header) + 8 * height
    data = np.concatenate((np.ones((height, width, 1)), rgb[..., ::-1]), axis=-1).astype("<f2")
    with path.open("wb") as handle:
        handle.write(header)
        handle.write(struct.pack("<" + "Q" * height, *(first_line + y * (8 + width * 8) for y in range(height))))
        for y, row in enumerate(data):
            handle.write(struct.pack("<iI", y, width * 8))
            handle.write(row.T.tobytes())


def write_png(path, rgb):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    height, width = rgb.shape[:2]
    rgba = np.concatenate((rgb, np.full((height, width, 1), 255, dtype=np.uint8)), axis=-1)
    pixels = b"".join(b"\0" + row.tobytes() for row in rgba)
    path.write_bytes(b"\x89PNG\r\n\x1a\n"
                     + chunk(b"IHDR", struct.pack(">2I5B", width, height, 8, 6, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(pixels))
                     + chunk(b"IEND", b""))


def latlong_sample(source, direction):
    x, y, z = direction
    y = y / np.sqrt(x*x + y*y + z*z)
    height, width = source.shape[:2]
    u = (np.arctan2(x, z) / (2 * np.pi) + .5) * width - .5
    v = (-np.arcsin(y) / np.pi + .5) * height - .5
    ux, vy = np.floor(u).astype(int), np.floor(v).astype(int)
    fu, fv = (u - ux)[..., None], (v - vy)[..., None]
    return ((1 - fv) * ((1 - fu) * source[vy % height, ux % width]
                        + fu * source[vy % height, (ux + 1) % width])
            + fv * ((1 - fu) * source[(vy + 1) % height, ux % width]
                    + fu * source[(vy + 1) % height, (ux + 1) % width]))


run = Path(sys.argv[sys.argv.index("--") + 1])
out = run / "r2/work/env"
out.mkdir(exist_ok=True)
source = bpy.data.images.load(str(run / "work/boiler_room_4k.exr"), check_existing=False)
assert source.colorspace_settings.name == "Linear Rec.709"
width, height = source.size
pixels = np.empty(width * height * 4, np.float32)
source.pixels.foreach_get(pixels)
pixels = pixels.reshape(height, width, 4)[::-1, :, :3]
size = 512
v, u = np.meshgrid(np.arange(size) * 2 / size - 1, np.arange(size) * 2 / size - 1, indexing="ij")
one = np.ones_like(u)
directions = {"px": (one, -v, -u), "nx": (-one, -v, u), "py": (u, one, v),
              "ny": (u, -one, -v), "pz": (u, -v, one), "nz": (-u, -v, -one)}
for face, direction in directions.items():
    hdr = latlong_sample(pixels, direction)
    unit = np.rint(np.clip(hdr, 0, 1) * 255).astype(np.uint8)
    write_exr(out / f"hdr_{face}.exr", hdr)
    luma = hdr @ [.2126, .7152, .0722]
    write_exr(out / f"neutral_{face}.exr", np.repeat(luma[..., None], 3, axis=-1))
    write_exr(out / f"unit_{face}.exr", unit.astype(np.float32) / 255)
    write_png(out / f"unit_{face}.png", unit)

# Preserve radiance in each 4×4 equirectangular footprint. The latitude
# weights account for the different solid angle of each incoming row.
block = 4
yrad = np.pi * np.arange(height + 1) / height
weights = (np.cos(yrad[:-1]) - np.cos(yrad[1:])).reshape(-1, block)
footprints = pixels.reshape(height // block, block, width // block, block, 3)
reduced = np.einsum("ab,abcde->ace", weights / weights.sum(axis=1, keepdims=True), footprints) / block
write_exr(out / "boiler_room_footprint4.exr", reduced)
print(f"Saved matched half-float and UNORM8 cube faces at {size} px and the HDR footprint map")
