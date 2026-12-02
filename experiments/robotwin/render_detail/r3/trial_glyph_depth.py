"""Trial a topology-preserving 1.01 mm cap-normal vertex offset."""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh

from inspect_glyphs import KEYS, get_primitives, read_glb, welded_indices

DEPTH_MM = 1.01
EPSILON_MM = 0.00002


def cap_query(points, triangles):
    p = np.repeat(points, len(triangles), axis=0)
    t = np.tile(triangles, (len(points), 1, 1))
    closest = trimesh.triangles.closest_point(t, p).reshape(len(points), len(triangles), 3)
    square = ((closest - points[:, None]) ** 2).sum(axis=2)
    return closest, square


def cap_directions(triangles):
    cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    return cross / np.linalg.norm(cross, axis=1)[:, None]


def choose_offset(point, cap, normals, axis):
    p, squares = cap_query(point[None], cap)
    contacts = p[0]
    length = np.sqrt(squares[0])
    # Face normal offsets are tried first. The second set resolves a unique
    # closest edge/vertex using its outward normal-cone direction.
    directions = (contacts - point) / np.maximum(length, 1e-14)[:, None]
    proposals = np.concatenate((contacts - DEPTH_MM * normals, contacts - DEPTH_MM * directions))
    selected_contacts = np.tile(contacts, (2, 1))
    selected_directions = np.concatenate((normals, directions))
    admissible = ((selected_directions @ axis > 0.20)
                  & (np.sum(selected_directions * (selected_contacts - point), axis=1) > 0))
    global_contacts, distances = cap_query(proposals, cap)
    nearest = distances.argmin(axis=1)
    actual = global_contacts[np.arange(len(proposals)), nearest]
    true_distance = np.sqrt(distances[np.arange(len(proposals)), nearest])
    admissible &= np.abs(true_distance - DEPTH_MM) <= EPSILON_MM
    admissible &= np.sum((actual - proposals) * normals[nearest], axis=1) > 0
    # Use the smallest move among exact normal offsets on the same outer cap;
    # ties favor the facet-normal proposal because it precedes the cone solution.
    score = np.linalg.norm(proposals - point, axis=1)
    if not admissible.any():
        return None
    score[~admissible] = np.inf
    best = score.argmin()
    return proposals[best]


def axis_offset(point, cap, normals, axis):
    # Find the upper cap crossing over the original in-plane glyph position.
    first_edge, second_edge = cap[:, 1] - cap[:, 0], cap[:, 2] - cap[:, 0]
    perpendicular = np.cross(axis, second_edge)
    det = (first_edge * perpendicular).sum(axis=1)
    valid_plane = det < -1e-8
    inv = np.divide(1, det, where=valid_plane, out=np.zeros_like(det))
    origin = point - cap[:, 0]
    u = (origin * perpendicular).sum(axis=1) * inv
    q = np.cross(origin, first_edge)
    v = (q @ axis) * inv
    t = (second_edge * q).sum(axis=1) * inv
    hits = valid_plane & (u >= -1e-8) & (v >= -1e-8) & (u + v <= 1 + 1e-8)
    if not hits.any():
        return None
    # Closest distance to the whole faceted cap along the extrusion line.
    outer = point + t[hits].max() * axis
    depth = np.linspace(0, 4, 161)
    p, distances = cap_query(outer - depth[:, None] * axis, cap)
    dist = np.sqrt(distances.min(axis=1))
    hits = np.flatnonzero(dist >= DEPTH_MM)
    if not len(hits):
        return None
    low, high = depth[hits[0] - 1], depth[hits[0]]
    for _ in range(24):
        middle = (low + high) / 2
        _, d = cap_query((outer - middle * axis)[None], cap)
        if np.sqrt(d.min()) >= DEPTH_MM:
            high = middle
        else:
            low = middle
    proposal = outer - ((low + high) / 2) * axis
    p, d = cap_query(proposal[None], cap)
    i = d[0].argmin()
    if (p[0, i] - proposal) @ normals[i] <= 0:
        return None
    return proposal


def strict_offset(point, cap):
    nearest, squared = cap_query(point[None], cap)
    best = squared[0].argmin()
    contact = nearest[0, best]
    direction = (contact - point) / np.sqrt(squared[0, best])
    return contact - DEPTH_MM * direction, best


def weld_render_seams(vertices_mm, radius_mm=0.001):
    # Rendering assets duplicate positions at hard normals and UV seams.
    # Match only positions within the package's 1-micrometer collision weld distance.
    remaining = set(range(len(vertices_mm)))
    result = np.full(len(vertices_mm), -1, dtype=int)
    while remaining:
        i = min(remaining)
        same = np.where(np.linalg.norm(vertices_mm - vertices_mm[i], axis=1) <= radius_mm)[0]
        result[same] = i
        remaining.difference_update(same)
    assert (result >= 0).all()
    return result


def stretch_walls(original, trial, eligible, top_slots, axis):
    """Interpolate displacement along authored wall columns with fixed foot vertices."""
    source_top = original[top_slots]
    for slot in eligible:
        origin = original[slot]
        delta = source_top - origin
        heights = delta @ axis
        planar = np.linalg.norm(delta - heights[:, None] * axis, axis=1)
        paired = np.flatnonzero((planar <= .001) & (heights > .001))
        if not paired.size:
            continue
        row = paired[np.argmin(planar[paired])]
        related = original[eligible] - origin
        relative = related @ axis
        column = np.linalg.norm(related - relative[:, None] * axis, axis=1) <= .001
        floor = relative[column].min()
        if floor < -.001:
            fraction = -floor / (heights[row] - floor)
            trial[slot] = origin + fraction * (trial[top_slots[row]] - source_top[row])


def sample_triangles(vertices, faces, grid=22):
    bary = np.array([(i, j, grid - i - j) for i in range(grid+1)
                     for j in range(grid+1-i)], dtype=float) / grid
    return np.einsum("bi,fij->fbj", bary, vertices[faces]).reshape(-1, 3)


def clearance(points, cap, normals):
    values = []
    for block in np.array_split(points, max(1, int(np.ceil(len(points) / 128)))):
        p, d = cap_query(block, cap)
        choice = d.argmin(axis=1)
        rows = np.arange(len(block))
        signed = np.einsum("ni,ni->n", p[rows, choice]-block, normals[choice])
        values.extend(np.sign(signed) * np.sqrt(d[rows, choice]))
    result = np.asarray(values)
    return {"min_median_max_mm": np.quantile(result, [0, .5, 1]).tolist(),
            "count": len(result), "below_1_mm": int(np.sum(result < 1)),
            "above_cap": int(np.sum(result < -EPSILON_MM))}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    cli.add_argument("--method", choices=("closest", "axis", "strict", "strict_wall"), default="closest")
    args = cli.parse_args()
    r3 = args.run / "r3"
    source = json.loads((r3 / "output/geometry_analysis.json").read_text())
    d, b = read_glb(Path(source["source_glb"]))
    scale = source["mm_per_native_unit"]
    arrays, result = {}, {}
    for key in KEYS:
        info = source["buttons"][key]
        glyph = next(x for x in info["opaque_components"] if x["colored_face_ids"])
        dark = next(x for x in info["opaque_components"] if x["dark_face_ids"])
        mesh = next(m for m in d["meshes"] if m["name"].startswith(f"{key} Button_"))
        groups = get_primitives(d, b, mesh)
        opaque, blend = groups["OPAQUE"], groups["BLEND"]
        source_native = opaque["vertices"]
        original = source_native.astype(float) * scale
        cap_vertices = blend["vertices"].astype(float) * scale
        cap = cap_vertices[blend["faces"]]
        cf = blend["faces"]
        of = opaque["faces"]
        normals = cap_directions(cap)
        top = np.array(glyph["colored_up_facing_ids"])
        walls = np.array(sorted(set(glyph["colored_face_ids"]) - set(top)))
        wall_normals = cap_directions(original[of[walls]])
        _, _, vectors = np.linalg.svd(wall_normals, full_matrices=False)
        axis = vectors[-1]
        cap_axis = np.array(info["cap_axis_gltf"])
        if axis @ cap_axis < 0:
            axis = -axis
        _, canon = welded_indices(source_native)
        if args.method.startswith("strict"):
            canon = weld_render_seams(original)
        targets = np.unique(canon[of[top]])
        editable = np.isin(canon, targets)
        assert not np.isin(canon[of[dark["face_ids"]]], targets).any()
        assert set(np.where(editable[of].any(axis=1))[0]) <= set(top) | set(walls)
        trial = original.copy()
        rejected, normal_contacts = [], []
        for i in targets:
            replicas = np.where(canon == i)[0]
            if args.method.startswith("strict"):
                point, face = strict_offset(original[replicas].mean(axis=0), cap)
                near, distance = cap_query(point[None], cap)
                nearest = int(distance[0].argmin())
                normal_contacts.append({
                    "welded_representative": int(i), "original_closest_cap_face": int(face),
                    "trial_closest_cap_face": nearest,
                    "trial_clearance_mm": float(np.sqrt(distance.min())),
                    "authorized_position_shift_mm": (point - original[replicas].mean(axis=0)).tolist(),
                })
            else:
                point = (choose_offset(original[replicas[0]], cap, normals, cap_axis)
                         if args.method == "closest" else axis_offset(original[replicas[0]], cap, normals, axis))
            if point is None:
                rejected.append(int(i))
                continue
            trial[replicas] = point
        if args.method == "strict_wall":
            wall_only = np.setdiff1d(np.unique(of[walls]), np.flatnonzero(editable))
            top_slots = np.array([np.flatnonzero(canon == i)[0] for i in targets])
            stretch_walls(original, trial, wall_only, top_slots, axis)
        # Check the actual single-precision coordinates as stored in a glTF POSITION accessor.
        stored = (trial / scale).astype("<f4")
        trial = stored.astype(float) * scale
        sources = {"vertices_mm": original, "proposed_vertices_mm": trial, "opaque_faces": of,
                   "cap_vertices_mm": cap_vertices, "cap_faces": cf, "top": top, "walls": walls,
                   "dark": np.array(dark["face_ids"]), "canon": canon}
        arrays.update({f"{key}_{name}": value for name, value in sources.items()})
        moved = np.linalg.norm(trial - original, axis=1)
        summary = {"target_vertices": len(targets), "position_accessor_slots": int(editable.sum()),
                   "extrusion_axis_gltf": axis.tolist(),
                   "unresolved_vertices": rejected, "moved_max_mm": float(moved.max()),
                   "updated_face_ids": np.where((moved[of] > 1e-7).any(axis=1))[0].tolist(),
                   "top_target_vertex_clearance": clearance(trial[editable], cap, normals),
                   "top_dense_triangle_clearance": clearance(sample_triangles(trial, of[top]), cap, normals),
                   "top_baseline_triangle_clearance": clearance(sample_triangles(original, of[top]), cap, normals)}
        if normal_contacts:
            summary["normal_contacts"] = normal_contacts
        result[key] = summary
        print(key, {k:v for k,v in summary.items() if k not in {"updated_face_ids", "normal_contacts"}}, flush=True)
    np.savez(r3 / f"work/glyph_trial_{args.method}.npz", **arrays)
    (r3 / f"output/trial_clearance_{args.method}.json").write_text(json.dumps({
        "method": args.method, "target_mm": DEPTH_MM, "vertex_check_abs_mm": EPSILON_MM, "per_key": result,
    }, indent=2) + "\n")


if __name__ == "__main__":
    main()
