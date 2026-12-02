"""Solve the joint-axis offset of each full OPAQUE button partition."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

here = Path(__file__).resolve()
sys.path[:0] = [str(here.parents[1] / "r3"), str(here.parents[2] / "r3/scripts")]
from rigid_glyph import DEPTH, MOTION, first_crossing, substrate_interval, triangle_distances
from inspect_glyphs import KEYS, get_primitives, read_glb
from trial_glyph_depth import cap_directions, cap_query, sample_triangles


def swept_pairs(moving, fixed, axis, step):
    """Continuous SAT under translation, including the coplanar in-plane axes."""
    left_lo = np.minimum(moving, moving + step*axis).min(axis=1)
    left_hi = np.maximum(moving, moving + step*axis).max(axis=1)
    lo = fixed.min(axis=1)
    hi = fixed.max(axis=1)
    idx, jdx = np.where(((left_lo[:, None] <= hi + 1e-8) &
                         (left_hi[:, None] >= lo - 1e-8)).all(axis=2))
    if not len(idx):
        return []
    p, q = moving[idx], fixed[jdx]
    pe, qe = np.roll(p, -1, axis=1) - p, np.roll(q, -1, axis=1) - q
    pn, qn = np.cross(pe[:, 0], pe[:, 1]), np.cross(qe[:, 0], qe[:, 1])
    axes = np.concatenate((pn[:, None], qn[:, None],
                           np.cross(pe[:, :, None], qe[:, None]).reshape(-1, 9, 3),
                           np.cross(pn[:, None], pe), np.cross(qn[:, None], qe)), axis=1)
    leng = np.linalg.norm(axes, axis=2)
    good = leng > 1e-11
    axes /= np.where(good, leng, 1)[..., None]
    # Local origin improves robustness when the vertices are far from zero.
    relative = p[:, :1].copy()
    pl = np.einsum("nai,nvi->nav", axes, p-relative)
    ql = np.einsum("nai,nvi->nav", axes, q-relative)
    lower, upper = ql.min(axis=-1)-pl.max(axis=-1), ql.max(axis=-1)-pl.min(axis=-1)
    v = axes @ axis
    moving_axis = good & (abs(v) > 1e-12)
    graze = 1e-7
    fixed_ok = (~good | moving_axis | ((lower <= graze) & (upper >= -graze))).all(axis=1)
    start = np.divide(lower-graze, v, where=moving_axis, out=np.zeros_like(v))
    end = np.divide(upper+graze, v, where=moving_axis, out=np.zeros_like(v))
    t0 = np.where(moving_axis, np.minimum(start,end), -np.inf).max(axis=1)
    t1 = np.where(moving_axis, np.maximum(start,end), np.inf).min(axis=1)
    active = fixed_ok & (t0 <= t1) & (t1 >= min(0, step)) & (t0 <= max(0,step))
    return [(int(i), int(j), float(max(a, min(0,step))), float(min(b,max(0,step))))
            for i,j,a,b in zip(idx[active],jdx[active],t0[active],t1[active])]


def examples(entries, amount=15):
    return [{"opaque_face": i, "other_face": j, "first_mm": a, "last_mm": b} for i,j,a,b in entries[:amount]]


def surface_sample(points, faces, cap):
    samples = sample_triangles(points, faces)
    minimum = []
    for i in range(0, len(samples), 128):
        _, square = cap_query(samples[i:i+128], cap)
        minimum.extend(np.sqrt(square.min(axis=1)))
    return {"sample_min_median_max_mm": np.quantile(minimum, [0,.5,1]).tolist(),
            "samples": len(minimum)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    source = json.loads((args.run / "r3/output/geometry_analysis.json").read_text())
    document, binary = read_glb(Path(source["source_glb"]))
    motion = json.loads(MOTION.read_text())
    scale = source["mm_per_native_unit"]
    scene = {m["name"].split("_XBox Gamepad")[0]: get_primitives(document,binary,m) for m in document["meshes"]}
    originals = {name: {kind: part["vertices"][part["faces"]].astype(float) * scale
                        for kind,part in groups.items()} for name,groups in scene.items()}
    output = args.run / "r4/output"
    results = {}
    arrays = {}
    for key in KEYS:
        name = key + " Button"
        group = scene[name]
        axis_sim = next(j["axis"] for j in motion["joints"] if j["name"] == f"{key.lower()}_press")
        axis = np.asarray([axis_sim[0], axis_sim[2], -axis_sim[1]])
        axis /= np.linalg.norm(axis)
        orig = originals[name]["OPAQUE"]
        cap = originals[name]["BLEND"]
        pre_distance = triangle_distances(orig, cap)
        before = float(pre_distance.min())
        shift = first_crossing(orig, cap, axis, before, np.inf)
        if shift is None:
            raise RuntimeError(f"No clearance root in diagnostic domain: {key} at {before:.5f} mm")
        points = ((group["OPAQUE"]["vertices"].astype(float) + shift*axis/scale).astype("<f4").astype(float)*scale)
        faces = group["OPAQUE"]["faces"]
        final = points[faces]
        dis = triangle_distances(final, cap)
        parts = {}
        for item in source["buttons"][key]["opaque_components"]:
            label = "letter" if item["colored_face_ids"] else "substrate"
            idx = item["face_ids"]
            sample = surface_sample(points, faces[idx], cap)
            parts[label] = {"exact_min_mm": float(dis[idx].min()), **sample}
        crown = cap[cap_directions(cap) @ -axis > .15]
        roof_clearance, _ = substrate_interval(final, crown, -axis)
        findings = {}
        proof = None
        list_geometries = [(name,"BLEND",cap)] + [(p,k,mesh) for p,g in originals.items() if p!=name for k,mesh in g.items()]
        for other, mode, mesh in list_geometries:
            hit = swept_pairs(orig, mesh, axis, shift)
            if not hit:
                continue
            initial = [row for row in hit if row[2] <= 1e-8 <= row[3]]
            passed = sorted([row for row in hit if row[2] > 1e-8], key=lambda row: row[2])
            endpoint = [row for row in hit if row[2] <= shift <= row[3]]
            findings[other + "/" + mode] = {
                "initial_pairs": len(initial), "new_sweep_pairs": len(passed),
                "final_pairs": len(endpoint), "new_sweep_witnesses": examples(passed),
                "final_examples": examples(endpoint),
            }
            if passed and proof is None:
                i,j,t0,t1 = passed[0]
                middle = (t0+t1)/2
                exact = float(triangle_distances(orig[i:i+1]+middle*axis, mesh[j:j+1]).min())
                endpoint_gap = float(triangle_distances(final[i:i+1],mesh[j:j+1]).min())
                at_hit = triangle_distances(orig+t0*axis, cap)
                upper = np.maximum(pre_distance, at_hit)
                x,y = np.unravel_index(upper.argmin(), upper.shape)
                proof = {"other": other, "opaque_face": i, "other_face":j,
                         "first_contact_mm":t0, "checked_intersection_offset_mm":middle,
                         "exact_witness_gap_in_sweep_mm":exact, "exact_witness_gap_at_final_mm":endpoint_gap,
                         "cap_pair_before_contact": [int(x),int(y)],
                         "cap_pair_before_contact_mm": [float(pre_distance[x,y]),float(at_hit[x,y])]}
        result = {"key": key, "press_axis_gltf": axis.tolist(), "baseline_mm": before,
                  "translation_mm": float(shift), "outer_cap_exact_min_mm": float(dis.min()),
                  "per_component": parts, "source_partition_counts": [len(orig),len(cap)],
                  "minimum_axial_separation_under_projected_cap_crown_mm": roof_clearance,
                  "conflict_verification": proof,
                  "sweep_conflicts": findings}
        results[key] = result
        arrays[f"{key}_inner_mm"] = points
        print(json.dumps(result), flush=True)
    # Other buttons also translate in the proposed final candidate. The
    # original static comparisons above enforce the fixed-environment gate.
    pairwise = {}
    for i,key in enumerate(KEYS):
        a = scene[key+" Button"]["OPAQUE"]["faces"]
        for other in KEYS[i+1:]:
            b = scene[other+" Button"]["OPAQUE"]["faces"]
            pairwise[f"{key}-{other}"] = float(triangle_distances(
                arrays[f"{key}_inner_mm"][a], arrays[f"{other}_inner_mm"][b]).min())
    (output / "inner_translation.json").write_text(json.dumps({
        "target_mm": DEPTH, "per_key": results, "final_inter_inner_clearance_mm": pairwise,
        "projection_tolerance_mm": 1e-7,
    }, indent=2) + "\n")
    np.savez(args.run / "r4/work/inner_diagnostic.npz", **arrays)


if __name__ == "__main__":
    main()
