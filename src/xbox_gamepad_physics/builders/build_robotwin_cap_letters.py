"""Bake the R-7 recessed ABXY layer from the reviewed visual meshbase."""

from __future__ import annotations

import hashlib
import io
import json
from pathlib import Path
import shutil

import numpy as np
from PIL import Image

from ..robotwin.cap_letters import KEYS, SUPPORTED_VERSIONS, TEMPLATE_ROOT
from .export_sim_visual_assets import read_glb

IMAGE_SIZE = 512


def _accessor(doc, binary, index):
    accessor = doc["accessors"][index]
    view = doc["bufferViews"][accessor["bufferView"]]
    dtype = np.dtype({5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}[accessor["componentType"]])
    width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[accessor["type"]]
    return np.ndarray(
        (accessor["count"], width), dtype, buffer=binary,
        offset=view.get("byteOffset", 0) + accessor.get("byteOffset", 0),
        strides=(view.get("byteStride", dtype.itemsize * width), dtype.itemsize),
    )


def _triangles(doc, binary, primitive):
    idx = _accessor(doc, binary, primitive["indices"]).reshape(-1, 3)
    attrs = primitive["attributes"]
    return (_accessor(doc, binary, attrs["POSITION"])[idx].astype(float),
            _accessor(doc, binary, attrs["TEXCOORD_0"])[idx].astype(float))


def _atlas(doc, binary, material):
    texture = material["pbrMetallicRoughness"]["baseColorTexture"]["index"]
    source = doc["textures"][texture]["source"]
    view = doc["bufferViews"][doc["images"][source]["bufferView"]]
    offset = view.get("byteOffset", 0)
    payload = binary[offset:offset + view["byteLength"]]
    with Image.open(io.BytesIO(payload)) as image:
        return np.array(image.convert("RGBA"))


def _separate_uv(key, uvs, atlas):
    # Use R-7's interior atlas probes to classify each authored triangle.
    samples = np.array([(i/10, j/10, (10-i-j)/10) for i in range(1, 9) for j in range(1, 10-i)])
    points = np.einsum("ij,fjk->fik", samples, uvs)
    height, width = atlas.shape[:2]
    x, y = np.floor(points * [width, height]).astype(int).transpose(2, 0, 1)
    colors = atlas[y % height, x % width, :3].astype(np.int16)
    glyph = (np.ptp(colors, axis=-1) >= 30).mean(axis=1) > 0.5
    base = (colors.max(axis=-1) <= 45).mean(axis=1) > 0.5
    classified = glyph ^ base
    if not (glyph.any() and base.any() and classified.all()):
        raise ValueError(
            f"{key} UV separation failed: {glyph.sum()} glyph, {base.sum()} base, "
            f"{(~classified).sum()} ambiguous of {len(uvs)} triangles"
        )

    lo, hi = uvs.min(axis=1), uvs.max(axis=1)
    base_lo = lo[base].min(axis=0)
    base_hi = hi[base].max(axis=0)
    gap = np.maximum(base_lo - hi[glyph], lo[glyph] - base_hi).max(axis=1)
    # Keep the bounding box away from both sets, and verify at shader precision.
    margin = max(0.0, float(gap.min()) / 2)
    lower = (base_lo - margin).astype(np.float32)
    upper = (base_hi + margin).astype(np.float32)
    inside = ((lo >= lower) & (hi <= upper)).all(axis=1)
    outside = ((hi < lower) | (lo > upper)).any(axis=1)
    straddling = ~(inside | outside)
    if not (np.array_equal(inside, base) and np.array_equal(outside, glyph)):
        raise ValueError(
            f"{key} UV separation failed: expected {glyph.sum()} glyph and {base.sum()} base "
            f"triangles, got {outside.sum()} outside, {inside.sum()} inside, "
            f"{straddling.sum()} straddling of {len(uvs)} triangles"
        )
    return glyph, np.concatenate((lower, upper)).tolist()


class _Projection:
    def __init__(self, triangles, frame):
        self.xy = triangles @ frame[:, :2]
        self.z = triangles @ frame[:, 2]
        self.origin = self.xy[:, 0]
        edges = self.xy[:, 1:] - self.origin[:, None]
        self.inverse = np.linalg.inv(edges.swapaxes(1, 2))

    def frontmost(self, points):
        edges = np.einsum("tij,ptj->pti", self.inverse, points[:, None] - self.origin)
        weights = np.concatenate((1 - edges.sum(axis=2, keepdims=True), edges), axis=2)
        height = np.einsum("ptv,tv->pt", weights, self.z)
        height = np.where(weights.min(axis=2) >= -1e-9, height, -np.inf)
        rows = np.arange(len(points))
        faces = height.argmax(axis=1)
        return faces, weights[rows, faces], height[rows, faces]


def _srgb_decode(rgb):
    return np.where(rgb <= .04045, rgb / 12.92, ((rgb + .055) / 1.055)**2.4)


def _sample_atlas(atlas, uv):
    h, w = atlas.shape[:2]
    xy = uv * [w, h] - .5
    low = np.floor(xy).astype(int)
    x, y = low.T
    a, b = (xy - low).T[:, :, None]

    def at(ix, iy):
        return _srgb_decode(atlas[iy % h, ix % w, :3].astype(float) / 255)

    return ((1-b)*((1-a)*at(x,y)+a*at(x+1,y)) + b*((1-a)*at(x,y+1)+a*at(x+1,y+1)))


def _bake_image(glyph, uv, atlas, low, span):
    rgba = np.zeros((IMAGE_SIZE, IMAGE_SIZE, 4), dtype=np.uint8)
    for start in range(0, IMAGE_SIZE, 16):
        xx, yy = np.meshgrid(np.arange(IMAGE_SIZE), np.arange(start, start + 16))
        texels = np.column_stack((xx.ravel(), yy.ravel()))
        totals = np.zeros((len(texels), 3))
        count = np.zeros(len(texels), dtype=int)
        for x in (.25, .75):
            for y in (.25, .75):
                points = low + (texels + [x, y]) / IMAGE_SIZE * span
                face, weights, z = glyph.frontmost(points)
                visible = np.isfinite(z)
                coords = np.einsum("nv,nvc->nc", weights[visible], uv[face[visible]])
                totals[visible] += _sample_atlas(atlas, coords)
                count += visible
        rgb = totals / np.maximum(count, 1)[:, None]
        encoded = np.where(rgb <= .0031308, rgb * 12.92, 1.055 * rgb**(1/2.4) - .055)
        rgba[start:start + 16, :, :3] = np.rint(np.clip(encoded, 0, 1) * 255).reshape(16, IMAGE_SIZE, 3)
        rgba[start:start + 16, :, 3] = np.rint(count * 255 / 4).reshape(16, IMAGE_SIZE)

    # Preserve R-7's RGB guard texels so linear filtering softens coverage.
    used = rgba[..., 3] > 0
    ys, xs = np.where(used)
    for dy, dx in ((1,0), (-1,0), (0,1), (0,-1), (1,1), (1,-1), (-1,1), (-1,-1)):
        yy, xx = np.clip(ys + dy, 0, IMAGE_SIZE - 1), np.clip(xs + dx, 0, IMAGE_SIZE - 1)
        new = ~used[yy, xx]
        rgba[yy[new], xx[new], :3] = rgba[ys[new], xs[new], :3]
        used[yy[new], xx[new]] = True
    return rgba


def _unit(vector):
    return vector / np.linalg.norm(vector)


def _plane(triangles, uv, glyph, cap, press_axis, key):
    cap_cross = np.cross(cap[:, 1] - cap[:, 0], cap[:, 2] - cap[:, 0])
    cap_normals = cap_cross / np.linalg.norm(cap_cross, axis=1)[:, None]
    cap_up = _unit(cap_normals[cap_normals[:, 1] > .8].mean(axis=0))
    face_cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    dot = (face_cross @ cap_up) / np.maximum(np.linalg.norm(face_cross, axis=1), 1e-18)
    top = glyph & (dot >= .45)
    if not top.any():
        raise ValueError(f"{key} has no outward-facing glyph triangles of {glyph.sum()} glyph triangles")

    x, y, z = press_axis
    axis = _unit(-np.array([x, z, -y]))
    u = _unit(np.cross(axis, [0., 0., 1.]))
    v = np.cross(axis, u)
    frame = np.column_stack((u, v, axis))
    projection = _Projection(triangles[top], frame)
    projected_areas = np.abs(np.linalg.det(projection.xy[:, 1:] - projection.xy[:, :1]))
    heights = projection.z.mean(axis=1)
    order = np.argsort(heights)
    plane = float(heights[order[np.searchsorted(np.cumsum(projected_areas[order]), projected_areas.sum()/2)]])
    _, _, ceiling = _Projection(cap, frame).frontmost(projection.xy.mean(axis=1))
    if not np.isfinite(ceiling).all() or np.any(ceiling <= plane):
        raise ValueError(f"{key} glyph plane is outside the cap over {int((~np.isfinite(ceiling) | (ceiling <= plane)).sum())} glyph faces")

    low = projection.xy.min(axis=(0, 1))
    high = projection.xy.max(axis=(0, 1))
    margin = (high - low) * .04
    record = {"axis": axis.tolist(), "u": u.tolist(), "v": v.tolist(), "plane": plane,
              "low": (low - margin).tolist(), "span": ((high + margin) - (low - margin)).tolist(),
              "glyph_triangles": int(glyph.sum()), "base_triangles": int((~glyph).sum()),
              "glyph_top_triangles": int(top.sum())}
    return record, projection, uv[top]


def _layer_glsl(records):
    fields = {"r7Axis": "axis", "r7U": "u", "r7V": "v", "r7Lo": "low",
              "r7Span": "span", "r7Height": "plane", "xgpDarkUV": "dark_uv"}
    lines = []
    for field, name in fields.items():
        values = [records[key][name] for key in KEYS]
        if name == "plane":
            kind = "float"
            rows = [f"{value:.9f}" for value in values]
        else:
            kind = f"vec{len(values[0])}"
            rows = [f"{kind}(" + ", ".join(f"{v:.9f}" for v in row) + ")" for row in values]
        lines.append(f"const {kind} {field}[4] = {kind}[4](" + ", ".join(rows) + ");")
    return "\n".join(lines) + "\n"


def _image_glsl(images):
    """Encode each R-7 pixel exactly using shared quadtree nodes and an RGBA palette."""
    pixels = np.stack(images).view("<u4")[..., 0]
    palette, ids = np.unique(pixels, return_inverse=True)
    blocks = ids.reshape(pixels.shape)
    tables = []
    while blocks.shape[-1] > 1:
        quadrants = np.stack((blocks[:, ::2, ::2], blocks[:, ::2, 1::2],
                              blocks[:, 1::2, ::2], blocks[:, 1::2, 1::2]), axis=-1)
        children, ids = np.unique(quadrants.reshape(-1, 4), axis=0, return_inverse=True)
        if children.max() >= 65536:
            raise ValueError("ABXY image tables exceed the 16-bit child index capacity")
        tables.append(children)
        blocks = ids.reshape(quadrants.shape[:-1])
    rgba = palette.view("u1").reshape(-1, 4).astype(float) / 255
    rgba[:, :3] = _srgb_decode(rgba[:, :3])
    roots = ", ".join(f"{index}u" for index in blocks.ravel())
    colors = ",\n".join("vec4(" + ", ".join(f"{value:.10f}" for value in row) + ")" for row in rgba)
    lines = [f"const uint xgpRoots[4] = uint[4]({roots});",
             f"const vec4 xgpPalette[{len(rgba)}] = vec4[{len(rgba)}](\n{colors});"]
    for level, children in enumerate(tables):
        pairs = ",\n".join(f"uvec2({int(a) | int(b) << 16}u, {int(c) | int(d) << 16}u)"
                           for a, b, c, d in children)
        lines.append(f"const uvec2 xgpNodes{level}[{len(children)}] = uvec2[{len(children)}](\n{pairs});")
    lookups = "\n".join(f"  node = xgpChild(xgpNodes{level}[node], t, {level});"
                        for level in reversed(range(len(tables))))
    lines.append(
        f"""
uint xgpChild(uvec2 node, ivec2 t, int bit) {{
  uvec2 quadrant = uvec2((t >> bit) & 1);
  return (node[quadrant.y] >> (16u * quadrant.x)) & 65535u;
}}

vec4 xgpTexel(int key, ivec2 target) {{
  ivec2 t = clamp(target, ivec2(0), ivec2({IMAGE_SIZE - 1}));
  uint node = xgpRoots[key];
{lookups}
  return xgpPalette[node];
}}

vec4 xgpSample(int key, vec2 uv) {{
  vec2 p = uv * {IMAGE_SIZE}.0 - 0.5;
  ivec2 base = ivec2(floor(p));
  vec2 f = fract(p);
  return mix(mix(xgpTexel(key, base), xgpTexel(key, base + ivec2(1, 0)), f.x),
             mix(xgpTexel(key, base + ivec2(0, 1)), xgpTexel(key, base + ivec2(1, 1)), f.x), f.y);
}}"""
    )
    return "\n".join(lines) + "\n"


def build(output: Path, *, visual_base: Path, visual: Path, motion: Path):
    source = visual_base / "visual_meshbase.glb"
    doc, binary = read_glb(source)
    native = json.loads((visual / "manifest.json").read_text())
    axes = {joint["name"]: joint["axis"] for joint in json.loads(motion.read_text())["joints"]}
    exported_bin = (visual / "meshes.bin").read_bytes()
    output.mkdir(parents=True)
    records, images = {}, []
    for key in KEYS:
        parts = [part for part in native["parts"] if part["source_name"] == f"{key} Button"]
        if len(parts) != 1:
            raise ValueError(f"{key} must identify one authored ABXY part, got {len(parts)}")
        part = parts[0]
        meshes = [doc["meshes"][node["mesh"]] for node in doc["nodes"] if node["name"] == part["name"]]
        if len(meshes) != 1:
            raise ValueError(f"{key} must identify one visual_meshbase mesh, got {len(meshes)}")
        groups = {doc["materials"][item["material"]]["alphaMode"]: item for item in meshes[0]["primitives"]}
        names, coordinates = {}, {}
        for mode, label in (("OPAQUE", "opaque"), ("BLEND", "cap")):
            matches = [group["file"] for group in part["groups"] if group["alpha_mode"] == mode]
            if len(matches) != 1 or mode not in groups:
                raise ValueError(f"{key} requires exactly one {mode} mesh in both visual resources")
            names[label] = matches[0]
            gltf = json.loads((visual / matches[0]).read_text())
            native_triangles = _triangles(gltf, exported_bin, gltf["meshes"][0]["primitives"][0])
            triangles = _triangles(doc, binary, groups[mode])
            if not all(np.array_equal(a, b) for a, b in zip(native_triangles, triangles)):
                raise ValueError(f"{key} {mode} export differs from {source.name}, "
                                 f"{len(native_triangles[0])} exported and {len(triangles[0])} authored triangles")
            coordinates[label] = triangles

        vertices, uv = coordinates["opaque"]
        cap, _ = coordinates["cap"]
        atlas = _atlas(doc, binary, doc["materials"][groups["OPAQUE"]["material"]])
        glyph, bounds = _separate_uv(key, uv, atlas)
        record, projected, top_uv = _plane(vertices, uv, glyph, cap, axes[f"{key.lower()}_press"], key)
        image = _bake_image(projected, top_uv, atlas, np.array(record["low"]), np.array(record["span"]))
        image_name = f"{key}_interior_plane.png"
        Image.fromarray(image).save(output / image_name)
        records[key] = {**names, **record, "image": image_name, "dark_uv": bounds}
        images.append(image)

    data = {
        "source": visual_base.name + "/" + source.name,
        "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "frame": "glTF mesh-local; distances in native units",
        "plane_rule": "R-7 area-weighted median of outward glyph-face centroids along the outward press axis; weights are projected triangle areas",
        "image_rule": "512px RGBA; four quarter-offset samples per texel; four-percent bounds margin; R-7 transparent RGB guards",
        "keys": records,
    }
    (output / "layers.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    layer = _layer_glsl(records)
    texels = _image_glsl(images)
    for version in SUPPORTED_VERSIONS:
        pack = output / "shader_packs" / version
        shutil.copytree(TEMPLATE_ROOT / version, pack)
        (pack / "common" / "xgp_asset.glsl").write_text(layer, encoding="utf-8")
        (pack / "rt" / "xgp_image.glsl").write_text(texels, encoding="utf-8")
