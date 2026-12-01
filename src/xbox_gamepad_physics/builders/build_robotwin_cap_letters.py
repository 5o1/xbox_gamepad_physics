"""Bake the camera-local ABXY letter relief from the reviewed visual meshbase."""

from __future__ import annotations

from dataclasses import dataclass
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
RELIEF_SIZE = 256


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


def _frame(triangles, glyph, cap, press_axis, key):
    cap_cross = np.cross(cap[:, 1] - cap[:, 0], cap[:, 2] - cap[:, 0])
    cap_normals = cap_cross / np.linalg.norm(cap_cross, axis=1)[:, None]
    cap_up = _unit(cap_normals[cap_normals[:, 1] > .8].mean(axis=0))
    cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    normal = (cross @ cap_up) / np.maximum(np.linalg.norm(cross, axis=1), 1e-18)
    top = glyph & (normal >= .45)
    if not top.any():
        raise ValueError(f"{key} has no outward-facing glyph top triangles")

    x, y, z = press_axis
    axis = _unit(-np.array([x, z, -y]))
    u = _unit(np.cross(axis, [0., 0., 1.]))
    v = np.cross(axis, u)
    frame = np.column_stack((u, v, axis))
    projected = triangles[top] @ frame
    low = projected[:, :, :2].min(axis=(0, 1))
    high = projected[:, :, :2].max(axis=(0, 1))
    margin = (high - low) * .04
    record = {"axis": axis.tolist(), "u": u.tolist(), "v": v.tolist(),
              "low": (low - margin).tolist(), "span": ((high + margin) - (low - margin)).tolist(),
              "glyph_triangles": int(glyph.sum()), "base_triangles": int((~glyph).sum()),
              "glyph_top_triangles": int(top.sum())}
    return record, frame, top, projected


def _vector_array(name, values):
    kind = f"vec{len(values[0])}"
    rows = ",\n".join(f"{kind}(" + ", ".join(f"{v:.12f}" for v in row) + ")" for row in values)
    return f"const {kind} {name}[{len(values)}] = {kind}[{len(values)}](\n{rows});"


def _layer_glsl(records):
    fields = {"r7Axis": "axis", "r7U": "u", "r7V": "v", "r7Lo": "low",
              "r7Span": "span", "xgpDarkUV": "dark_uv"}
    lines = []
    for name, field in fields.items():
        values = [records[key][field] for key in KEYS]
        kind = f"vec{len(values[0])}"
        rows = [f"{kind}(" + ", ".join(f"{v:.9f}" for v in row) + ")" for row in values]
        lines.append(f"const {kind} {name}[4] = {kind}[4](" + ", ".join(rows) + ");")
    return "\n".join(lines) + "\n"


def _highest_surface(triangles, xy):
    height = np.full(len(xy), -np.inf)
    index = np.full(len(xy), -1)
    for i, tri in enumerate(triangles):
        edges = (tri[1:, :2] - tri[:1, :2]).T
        if abs(np.linalg.det(edges)) < 1e-12:
            continue
        bary = (xy - tri[0, :2]) @ np.linalg.inv(edges).T
        inside = (bary >= -1e-8).all(axis=1) & (bary.sum(axis=1) <= 1 + 1e-8)
        z = tri[0, 2] + bary @ (tri[1:, 2] - tri[0, 2])
        select = inside & (z > height)
        height[select] = z[select]
        index[select] = i
    return index, height


@dataclass(frozen=True)
class _Relief:
    top: np.ndarray
    base: np.ndarray
    planes: np.ndarray
    color: np.ndarray


def _wall_draft(letter, scale_mm):
    cross = np.cross(letter[:, 1] - letter[:, 0], letter[:, 2] - letter[:, 0])
    normals = cross / np.linalg.norm(cross, axis=1)[:, None]
    walls = np.abs(normals[:, 2]) < .9
    slopes = np.abs(normals[walls, 2]) / np.linalg.norm(normals[walls, :2], axis=1)
    return float(np.max(np.ptp(letter[walls, :, 2], axis=1) * slopes * scale_mm))


def _grid():
    u, v = np.meshgrid((np.arange(RELIEF_SIZE) + .5) / RELIEF_SIZE,
                       (np.arange(RELIEF_SIZE) + .5) / RELIEF_SIZE)
    return np.column_stack((u.ravel(), v.ravel()))


def _encode_reliefs(reliefs, records, scale_mm):
    # A stackless 2D BVH of affine triangles represents the same 256²
    # column assignments in both renderers without an RT texture descriptor.
    nodes, leaf_u, leaf_v, ranges = [], [], [], []
    uv = _grid()
    uv1 = np.column_stack((uv, np.ones(len(uv))))
    for key, relief in zip(KEYS, reliefs):
        record = records[key]
        origin, span = np.asarray(record["low"]), np.asarray(record["span"])
        triangles = (relief.top[:, :, :2] - origin) / span
        offset = len(leaf_u)
        for tri in triangles:
            inverse = np.linalg.inv((tri[1:] - tri[:1]).T)
            leaf_u.append([*inverse[0], -float(inverse[0] @ tri[0])])
            leaf_v.append([*inverse[1], -float(inverse[1] @ tri[0])])

        def emit(indices):
            place = len(nodes)
            nodes.append(None)
            subset = triangles[indices]
            bounds = [*subset.min(axis=(0, 1)), *subset.max(axis=(0, 1))]
            if len(indices) == 1:
                face = int(indices[0]) + 1
            else:
                centers = subset.mean(axis=1)
                axis = int(np.argmax(np.ptp(centers, axis=0)))
                order = indices[np.argsort(centers[:, axis], kind="stable")]
                middle = len(order) // 2
                emit(order[:middle])
                emit(order[middle:])
                face = 0
            nodes[place] = (bounds, len(nodes), face)

        start = len(nodes)
        emit(np.arange(len(triangles)))
        ranges.append((start, len(nodes), offset))

        # Verify the encoded aperture and heights at every original texel
        # center. Adjacent triangles may share an edge at the same height.
        xy = uv * span + origin
        expected, heights = _highest_surface(relief.top, xy)
        xy1 = np.column_stack((xy, np.ones(len(xy))))
        decoded = np.full(len(xy), -np.inf)
        for bounds, _, face in nodes[start:]:
            if not face:
                continue
            at = offset + face - 1
            a, b = uv1 @ leaf_u[at], uv1 @ leaf_v[at]
            lo, hi = bounds[:2], bounds[2:]
            boxed = (uv >= np.asarray(lo) - 1e-8).all(axis=1) & (uv <= np.asarray(hi) + 1e-8).all(axis=1)
            inside = boxed & (a >= -1e-8) & (b >= -1e-8) & (a+b <= 1+1e-8)
            decoded[inside] = np.maximum(decoded[inside], (xy1 @ relief.planes[face - 1])[inside])
        if not (np.array_equal(np.isfinite(decoded), expected >= 0)
                and np.allclose(decoded[expected >= 0], heights[expected >= 0], rtol=0, atol=1e-10)):
            raise ValueError(f"{key} encoded relief does not reproduce the authored top grid")

    range_rows = ", ".join(f"ivec3({start},{end},{first})" for start, end, first in ranges)
    node_rows = ", ".join(f"ivec2({skip},{face})" for _, skip, face in nodes)
    return "\n".join((
        f"const int reliefN={RELIEF_SIZE};",
        f"const ivec3 reliefRanges[4]=ivec3[4]({range_rows});",
        _vector_array("reliefNodeBounds", [node[0] for node in nodes]),
        _vector_array("reliefLeafU", leaf_u),
        _vector_array("reliefLeafV", leaf_v),
        f"const ivec2 reliefNodes[{len(nodes)}]=ivec2[{len(nodes)}]({node_rows});",
        "const int reliefTopOffset[4] = int[4](" + ", ".join(str(first) for _, _, first in ranges) + ");",
        _vector_array("reliefTopPlanes", [row for item in reliefs for row in item.planes]),
        _vector_array("reliefFloorVertices", [v for item in reliefs for v in item.base.reshape(-1, 3)]),
        _vector_array("reliefZBounds", [[item.top[:, :, 2].min(), item.top[:, :, 2].max()] for item in reliefs]),
        _vector_array("reliefLetterColor", [item.color for item in reliefs]),
        "const float reliefMMPerUnit[4] = float[4](" + ", ".join([f"{scale_mm:.12f}"] * 4) + ");",
    )) + "\n"


def _thickness(path):
    raw = path.read_bytes()
    record = json.loads(raw)
    value = float(record["value"])
    if record["unit"] != "mm" or not np.isfinite(value) or value <= 0:
        raise ValueError(f"expected a positive cap-letter thickness in mm in {path}")
    return value, {"record": path.name, "sha256": hashlib.sha256(raw).hexdigest(), **record}


def _write_grid(path, top, cap, record, thickness_mm, scale_mm):
    xy = _grid() * record["span"] + record["low"]
    _, height = _highest_surface(top, xy)
    _, outer_cap = _highest_surface(cap, xy)
    mask = np.isfinite(height)
    if not np.isfinite(outer_cap[mask]).all():
        raise ValueError(f"glyph has no outer cap over part of the relief grid: {path.name}")
    depth = np.full(len(height), np.nan)
    depth[mask] = (outer_cap[mask] - height[mask]) * scale_mm
    shape = (RELIEF_SIZE, RELIEF_SIZE)
    np.savez_compressed(path, mask=mask.reshape(shape), top_depth_mm=depth.reshape(shape),
                        bottom_depth_mm=(depth + thickness_mm).reshape(shape))


def build(output: Path, *, visual_base: Path, visual: Path, motion: Path, thickness: Path):
    source = visual_base / "visual_meshbase.glb"
    doc, binary = read_glb(source)
    native = json.loads((visual / "manifest.json").read_text())
    axes = {joint["name"]: joint["axis"] for joint in json.loads(motion.read_text())["joints"]}
    exported_bin = (visual / "meshes.bin").read_bytes()
    output.mkdir(parents=True)
    thickness_mm, thickness_record = _thickness(thickness)
    # Match the single-precision scale used by the native shape loader.
    scale_mm = float(np.float32(native["meters_per_native_unit"])) * 1000
    records, reliefs = {}, []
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
        record, frame, top, projected = _frame(vertices, glyph, cap, axes[f"{key.lower()}_press"], key)
        backing = vertices[~glyph] @ frame
        if len(backing) != 14:
            raise ValueError(f"{key} relief expects 14 dark backing triangles, got {len(backing)}")
        draft = _wall_draft(vertices[glyph] @ frame, scale_mm)
        if draft > .2:
            raise ValueError(f"{key} authored wall draft {draft:.3f} mm exceeds the straight-wall relief model")
        image = _bake_image(_Projection(vertices[top], frame), uv[top], atlas,
                            np.array(record["low"]), np.array(record["span"]))
        palette = np.unique(image[image[..., 3] == 255, :3], axis=0)
        if len(palette) != 1:
            raise ValueError(f"{key} relief expects one solid authored letter color, got {len(palette)}")
        color = _srgb_decode(palette[0].astype(float) / 255)
        planes = np.stack([np.linalg.solve(np.column_stack((tri[:, :2], np.ones(3))), tri[:, 2])
                           for tri in projected])
        grid_name = f"{key}_relief.npz"
        _write_grid(output / grid_name, projected, cap @ frame, record, thickness_mm, scale_mm)
        records[key] = {**names, **record, "grid": grid_name, "dark_uv": bounds,
                        "max_wall_draft_mm": draft}
        reliefs.append(_Relief(projected, backing, planes, color))

    data = {
        "source": visual_base.name + "/" + source.name,
        "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "frame": "glTF mesh-local; grid depths measured in mm below the outer cap along the press axis",
        "model": "authored glyph tops extruded along the press axis to the render-only thickness",
        "encoding": "shared raster/RT affine surface data in a 2D BVH at relief texel centers; one sRGB-decoded solid color per key",
        "thickness_mm": thickness_mm,
        "thickness_evidence": thickness_record,
        "keys": records,
    }
    (output / "layers.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    layer = _layer_glsl(records)
    encoded = _encode_reliefs(reliefs, records, scale_mm)
    for version in SUPPORTED_VERSIONS:
        pack = output / "shader_packs" / version
        shutil.copytree(TEMPLATE_ROOT / version, pack)
        (pack / "common" / "xgp_asset.glsl").write_text(layer, encoding="utf-8")
        (pack / "common" / "relief_data.glsl").write_text(encoded, encoding="utf-8")
