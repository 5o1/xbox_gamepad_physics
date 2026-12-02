"""Measure source specularity and bake the reviewed glTF AO inputs."""

import argparse
import hashlib
import io
import json
from pathlib import Path
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont

VISUAL = "common/xbox_one_s/visual"
SOURCE = "inputs/assets/xbox_one_s"


def read_glb(path):
    data = path.read_bytes()
    magic, version, size, json_size, json_kind = struct.unpack_from("<4sIII4s", data)
    assert (magic, version, size, json_kind) == (b"glTF", 2, len(data), b"JSON")
    binary_size, binary_kind = struct.unpack_from("<I4s", data, 20 + json_size)
    assert binary_kind == b"BIN\x00" and 28 + json_size + binary_size == len(data)
    return json.loads(data[20:20 + json_size]), data[28 + json_size:]


def srgb_to_linear(rgb):
    return np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(rgb):
    return np.where(rgb <= 0.0031308, 12.92 * rgb, 1.055 * rgb ** (1 / 2.4) - 0.055)


def image_info(document, binary, texture):
    entry = document["textures"][texture["index"]]
    image = document["images"][entry["source"]]
    view = document["bufferViews"][image["bufferView"]]
    assert view["buffer"] == 0
    start = view.get("byteOffset", 0)
    raw = binary[start:start + view["byteLength"]]
    with Image.open(io.BytesIO(raw)) as png:
        pixels = np.array(png.convert("RGBA"))
    assert not texture.get("extensions"), texture
    sampler = document["samplers"][entry["sampler"]] if "sampler" in entry else {}
    return pixels, {
        "texture_index": texture["index"],
        "image": image.get("name"),
        "sha256": hashlib.sha256(raw).hexdigest(),
        "size": [pixels.shape[1], pixels.shape[0]],
        "uv_set": texture.get("texCoord", 0),
        "sampler": {**{"wrapS": 10497, "wrapT": 10497}, **sampler},
    }


def accessor(document, binary, index):
    acc = document["accessors"][index]
    view = document["bufferViews"][acc["bufferView"]]
    assert view["buffer"] == 0 and "sparse" not in acc and not acc.get("normalized"), acc
    dtype = np.dtype({5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}[acc["componentType"]])
    components = {"SCALAR": 1, "VEC2": 2}[acc["type"]]
    offset = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
    step = view.get("byteStride", dtype.itemsize * components)
    return np.ndarray((acc["count"], components), dtype, buffer=binary, offset=offset,
                      strides=(step, dtype.itemsize))


def covered_centers(document, binary, material_index, info):
    """Return the union of atlas texel centers inside used UV triangles."""
    width, height = info["size"]
    mask = np.zeros((height, width), dtype=bool)
    for mesh in document["meshes"]:
        for primitive in mesh["primitives"]:
            if primitive.get("material") != material_index:
                continue
            assert primitive.get("mode", 4) == 4
            uvs = accessor(document, binary, primitive["attributes"][f"TEXCOORD_{info['uv_set']}"])
            assert np.all(uvs >= 0) and np.all(uvs <= 1), "Coverage requires unit-atlas UV coordinates"
            indices = accessor(document, binary, primitive["indices"]).reshape(-1, 3)
            for triangle in uvs[indices] * [width, height]:
                lower = np.maximum(np.ceil(triangle.min(axis=0) - 0.5).astype(int), 0)
                upper = np.minimum(np.floor(triangle.max(axis=0) - 0.5).astype(int), [width - 1, height - 1])
                x = np.arange(lower[0], upper[0] + 1)[None, :] + 0.5
                y = np.arange(lower[1], upper[1] + 1)[:, None] + 0.5
                edges = np.stack([(b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
                                  for a, b in zip(triangle, np.roll(triangle, -1, axis=0))])
                if abs(np.linalg.det(triangle[1:] - triangle[0])) > 1e-12:
                    mask[lower[1]:upper[1] + 1, lower[0]:upper[0] + 1] |= (
                        np.all(edges >= 0, axis=0) | np.all(edges <= 0, axis=0))
    return mask


def distribution(values):
    if not values.size:
        return None
    lo, p05, mid, p95, hi = np.quantile(values, [0, .05, .5, .95, 1])
    return dict(zip(("min", "p05", "median", "p95", "max", "mean", "std"),
                    map(float, (lo, p05, mid, p95, hi, values.mean(), values.std()))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resources", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    versions = json.loads((args.resources / SOURCE / "resource_versions.json").read_text())
    version = versions["resources"]["visual_meshbase"]["version"]
    assert version == "2026-11-29-ea4822b0", version
    glb = args.resources / SOURCE / "visual_meshbase" / version / "visual_meshbase.glb"
    document, binary = read_glb(glb)
    visual = args.resources / VISUAL
    manifest = json.loads((visual / "manifest.json").read_text())
    digest = hashlib.sha256(glb.read_bytes()).hexdigest()
    version_record = json.loads((glb.parent / "version.json").read_text())
    assert digest == version_record["files"][glb.name], version_record
    groups = {g["material"]: g["material_set"] for p in manifest["parts"] for g in p["groups"]}
    active = set(groups)
    tiles = {}
    records = {}
    baked_dir = args.output / "baked"
    baked_dir.mkdir(parents=True, exist_ok=True)
    for i, material in enumerate(document["materials"]):
        name = material["name"]
        set_name = groups.get(name, name.rsplit("_", 1)[0])
        native = manifest["material_sets"][set_name]["sapien_material"]
        pbr = material["pbrMetallicRoughness"]
        ao_meta = material["occlusionTexture"]
        base, base_info = image_info(document, binary, pbr["baseColorTexture"])
        ao, ao_info = image_info(document, binary, ao_meta)
        assert base_info["uv_set"] == ao_info["uv_set"] and base_info["size"] == ao_info["size"]
        assert base_info["sampler"] == ao_info["sampler"]
        assert pbr.get("baseColorFactor", [1, 1, 1, 1]) == [1, 1, 1, 1]
        native_base = visual / native["textures"]["base_color_texture"]
        with Image.open(native_base) as png:
            assert np.array_equal(base, np.asarray(png.convert("RGBA"))), native_base
        for path in (visual / p["file"] for p in manifest["parts"]):
            meshes = json.loads(path.read_text())["meshes"]
            assert all(f"TEXCOORD_{ao_info['uv_set']}" in p["attributes"] for m in meshes for p in m["primitives"])
        strength = ao_meta.get("strength", 1.0)
        multiplier = 1 + strength * (ao[..., 0].astype(np.float32) / 255 - 1)
        rgb = srgb_to_linear(base[..., :3].astype(np.float32) / 255)
        encoded = np.rint(np.clip(linear_to_srgb(rgb * multiplier[..., None]), 0, 1) * 255).astype(np.uint8)
        baked = np.concatenate((encoded, base[..., 3:4]), axis=-1)
        assert np.array_equal(baked[..., 3], base[..., 3])
        assert (baked[..., :3] <= base[..., :3]).all()
        baked_name = f"baked/{set_name}.png"
        if not (args.output / baked_name).is_file() or set_name not in tiles:
            Image.fromarray(baked).save(args.output / baked_name)
        extension = material["extensions"]["KHR_materials_specular"]
        assert set(extension) <= {"specularTexture", "specularFactor", "specularColorFactor"}
        spec, spec_info = image_info(document, binary, extension["specularTexture"])
        alpha = spec[..., 3]
        coverage = covered_centers(document, binary, i, spec_info)
        tiles[set_name] = (spec_info["image"], alpha)
        records[name] = {
            "active": name in active, "set": set_name, "baked": baked_name,
            "base": base_info, "occlusion": ao_info, "occlusion_strength": strength,
            "ao_multipliers": distribution(multiplier),
            "rgb_texels_changed": int(np.any(baked[..., :3] != base[..., :3], axis=-1).sum()),
            "specular_input": {"texture": spec_info, "channel": "A, linear",
                               "specularFactor": extension.get("specularFactor", 1),
                               "specularColorFactor": extension.get("specularColorFactor", [1, 1, 1]),
                               "specularColorTexture": None, "explicit_keys": sorted(extension)},
            "specular_atlas": distribution(alpha.astype(np.float64) / 255),
            "specular_covered": distribution(alpha[coverage].astype(np.float64) / 255),
            "covered_texel_centers": int(coverage.sum()),
            "sapien_specular_manifest": native["specular"] if name in active else None,
        }
    metadata = {"glb": str(glb), "sha256": digest,
                "manifest_limitations": manifest["sapien_material"]["limitations"],
                "materials": records}
    (args.output / "materials.json").write_text(json.dumps(metadata, indent=2) + "\n")
    draw_specular(tiles, args.output / "specular_maps.png")


def draw_specular(tiles, path):
    size = 650
    canvas = Image.new("RGB", (size * len(tiles), size + 94), "#24272a")
    draw = ImageDraw.Draw(canvas)
    bold = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 21)
    regular = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    for column, (set_name, (name, alpha)) in enumerate(tiles.items()):
        x = column * size
        canvas.paste(Image.fromarray(alpha).resize((size, size), Image.Resampling.BOX).convert("RGB"), (x, 55))
        label = {"material_0": "Controls atlas", "material_1": "R7 shell atlas"}[set_name]
        draw.text((x + 16, 8), label, fill="white", font=bold)
        draw.text((x + 16, 34), f"{name} | alpha channel, linear [0, 1]", fill="white", font=regular)
        for value in range(256):
            dx = x + 76 + 2 * value
            gray = (value,) * 3
            draw.rectangle((dx, size + 66, dx + 1, size + 83), fill=gray)
        draw.text((x + 54, size + 64), "0", fill="white", font=regular)
        draw.text((x + 596, size + 64), "1", fill="white", font=regular)
    canvas.save(path)


if __name__ == "__main__":
    main()
