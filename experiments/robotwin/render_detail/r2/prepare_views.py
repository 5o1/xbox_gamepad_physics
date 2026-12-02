"""Derive shared camera poses and measure the R7 button face groups."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from prepare_materials import covered_centers, image_info, read_glb
from transforms3d.axangles import axangle2mat


def accessor(doc, binary, index):
    item = doc["accessors"][index]
    view = doc["bufferViews"][item["bufferView"]]
    dtype = np.dtype({5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}[item["componentType"]])
    count = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[item["type"]]
    return np.ndarray((item["count"], count), dtype, buffer=binary,
                      offset=view.get("byteOffset", 0) + item.get("byteOffset", 0),
                      strides=(view.get("byteStride", dtype.itemsize * count), dtype.itemsize))


def bounds(points):
    return [points.min(axis=0).tolist(), points.max(axis=0).tolist()]


def camera_orbit(matrix, pivot, axis, degrees):
    rotation = axangle2mat(axis, np.radians(degrees))
    result = matrix.copy()
    result[:3, :3] = rotation @ matrix[:3, :3]
    result[:3, 3] = pivot + rotation @ (matrix[:3, 3] - pivot)
    return result


def pixel_box(vertices, camera):
    p = (vertices - camera[:3, 3]) @ camera[:3, :3]
    focal = 450 / np.tan(np.radians(35 / 2))
    pixels = p[:, :2] * [1, -1] * focal / -p[:, 2:] + [800, 450]
    return bounds(pixels)


def boundary_edge_count(triangles):
    vertices = triangles.reshape(-1, 3).round(6)
    _, indices = np.unique(vertices, return_inverse=True, axis=0)
    faces = indices.reshape(-1, 3)
    edges = np.sort(np.stack((faces, np.roll(faces, -1, axis=1)), axis=-1).reshape(-1, 2), axis=1)
    return int(np.sum(np.unique(edges, axis=0, return_counts=True)[1] == 1))


def facing_hits(samples, triangles, direction):
    hits = np.full(len(samples), np.nan)
    for i, point in enumerate(samples):
        edge_1 = triangles[:, 1] - triangles[:, 0]
        edge_2 = triangles[:, 2] - triangles[:, 0]
        perpendicular = np.cross(direction, edge_2)
        det = np.einsum("ij,ij->i", edge_1, perpendicular)
        nonparallel = np.abs(det) > 1e-10
        reciprocal = np.divide(1, det, out=np.zeros_like(det), where=nonparallel)
        offset = point - triangles[:, 0]
        first = np.einsum("ij,ij->i", offset, perpendicular) * reciprocal
        cross = np.cross(offset, edge_1)
        second = (cross @ direction) * reciprocal
        distance = np.einsum("ij,ij->i", edge_2, cross) * reciprocal
        valid = nonparallel & (first >= 0) & (second >= 0) & (first + second <= 1) & (distance > 1e-5)
        if valid.any():
            hits[i] = distance[valid].min()
    return hits


def visible_gaps(origin, opaque, cap, chromatic):
    """Camera-to-first-cap and first colored opaque hit, using front faces."""
    directions = opaque[chromatic].mean(axis=1) - origin
    directions /= np.linalg.norm(directions, axis=1)[:, None]

    def first_hits(triangles):
        a = triangles[:, 0]
        e1, e2 = triangles[:, 1] - a, triangles[:, 2] - a
        p = np.cross(directions[:, None, :], e2)
        det = (e1 * p).sum(axis=-1)
        front = det > 1e-10
        reciprocal = np.divide(1, det, where=front, out=np.zeros_like(det))
        t = origin - a
        u = (t * p).sum(axis=-1) * reciprocal
        q = np.cross(t, e1)
        v = (directions @ q.T) * reciprocal
        tt = (e2 * q).sum(axis=-1) * reciprocal
        valid = front & (u >= 0) & (v >= 0) & (u + v <= 1) & (tt > 0)
        d = np.where(valid, tt, np.inf)
        return d.min(axis=1), d.argmin(axis=1)

    cover, _ = first_hits(cap)
    letter, first_triangle = first_hits(opaque)
    valid = np.isfinite(cover) & np.isfinite(letter) & (letter > cover) & chromatic[first_triangle]
    return (letter[valid] - cover[valid]) * .05604722290576262 * 1000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    run = args.run
    source = json.loads((run / "output/materials.json").read_text())
    reference = json.loads((run / "work/reference.json").read_text())
    scale = .05604722290576262
    document, binary = read_glb(Path(source["glb"]))
    base, base_info = image_info(document, binary, document["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"])
    orm, _ = image_info(document, binary, document["materials"][0]["pbrMetallicRoughness"]["metallicRoughnessTexture"])
    mask = covered_centers(document, binary, 1, base_info)
    colors = base[mask]
    values = {label: [int(channel.min()), int(channel.max()), float(np.median(channel))]
              for label, channel in (("alpha", colors[:, 3]), ("roughness_G", orm[mask, 1]),
                                     ("metallic_B", orm[mask, 2]), ("r", colors[:, 0]),
                                     ("g", colors[:, 1]), ("b", colors[:, 2]))}

    pad_vertices, button_vertices, parts, cropped_names = [], [], {}, {}
    for mesh in document["meshes"]:
        key = mesh["name"][0] if mesh["name"].split("_")[0] in [f"{x} Button" for x in "ABXY"] else None
        for primitive in mesh["primitives"]:
            attr = primitive["attributes"]
            gltf = accessor(document, binary, attr["POSITION"])
            vertices = gltf[:, [0, 2, 1]] * [1, -1, 1]
            pad_vertices.append(vertices)
            if not key:
                continue
            indices = accessor(document, binary, primitive["indices"]).reshape(-1, 3)
            uv = accessor(document, binary, attr["TEXCOORD_0"])[indices]
            u, v = np.floor(uv.mean(axis=1).T * 2048).astype(int) % 2048
            samples = base[v, u, :3].astype(int)
            groups = parts.setdefault(key, {})
            tag = document["materials"][primitive["material"]]["alphaMode"]
            triangles = vertices[indices].astype(np.float64)
            chromatic = (samples.max(axis=1) - samples.min(axis=1)) >= 30
            groups[tag] = (triangles, samples, chromatic)
            button_vertices.append(vertices)
            cropped_names[key] = mesh["name"]
    assert set(parts) == set("ABXY"), cropped_names
    front = np.asarray(reference["camera_matrix_world"])
    center = np.asarray(bounds(np.concatenate(pad_vertices))).mean(axis=0)
    close_center = np.asarray(bounds(np.concatenate(button_vertices))).mean(axis=0)
    close = front.copy()
    close[:3, 3] = close_center + front[:3, 2] * 1.0
    specs = {
        "front": front,
        "yaw_p30": camera_orbit(front, center, [0, 1, 0], 30),
        "yaw_m30": camera_orbit(front, center, [0, 1, 0], -30),
        "pitch_p25": camera_orbit(front, center, front[:3, 0], -25),
        "pitch_m15": camera_orbit(front, center, front[:3, 0], 15),
        "abxy_front": close,
        "abxy_yaw_p30": camera_orbit(close, close_center, [0, 1, 0], 30),
    }
    (run / "r2/work/views.json").write_text(json.dumps({
        "pad_center_blender_native": center.tolist(), "abxy_center_blender_native": close_center.tolist(),
        "blender_camera_world": {name: m.tolist() for name, m in specs.items()},
        "button_boxes_xy": {name: {key: pixel_box(grps["BLEND"][0].reshape(-1, 3), m)
                                   for key, grps in sorted(parts.items())}
                            for name, m in specs.items()},
    }, indent=2) + "\n")
    evidence = {}
    for key, groups in sorted(parts.items()):
        letter, _, chromatic = groups["OPAQUE"]
        cap, _, _ = groups["BLEND"]
        triangles = letter[chromatic]
        samples = triangles.mean(axis=1)
        direct = front[:3, 3] - samples.mean(axis=0)
        direct /= np.linalg.norm(direct)
        hits = facing_hits(samples, cap, direct) * scale * 1000
        evidence[key] = {
            tag: {"triangles": len(tris), "boundary_edges": boundary_edge_count(tris),
                  "mean_sampled_rgb": rgb.mean(axis=0).tolist(),
                  "chromatic_centroids": int(ch.sum()), "bounds_mm": bounds(tris.reshape(-1, 3) * scale * 1000),
                  "mean_chromatic_rgb": rgb[ch].mean(axis=0).tolist() if ch.any() else None}
            for tag, (tris, rgb, ch) in groups.items()
        }
        evidence[key]["front_cap_over_letter"] = {
            "tested_chromatic_centroids": len(samples), "cap_hits": int(np.isfinite(hits).sum()),
            "cap_separation_mm": [float(np.nanmin(hits)), float(np.nanmedian(hits)), float(np.nanmax(hits))],
            "direction_toward_camera": direct.tolist(),
        }
        evidence[key]["visible_frontface_ray_gaps_mm"] = {}
        for name in ("front", "abxy_front", "abxy_yaw_p30"):
            gaps = visible_gaps(specs[name][:3, 3], letter, cap, chromatic)
            evidence[key]["visible_frontface_ray_gaps_mm"][name] = {
                "sample_count": len(gaps),
                "below_1_mm": int(np.sum(gaps < 1)),
                "min_median_max": np.quantile(gaps, [0, .5, 1]).tolist() if len(gaps) else None,
            }
    (run / "r2/output/button_geometry.json").write_text(json.dumps(
        {"shader_channels_covered_texels_min_max_median_u8": values, "buttons": evidence}, indent=2) + "\n")


if __name__ == "__main__":
    main()
