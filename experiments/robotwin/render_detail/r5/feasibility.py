"""Measure R-5 exact clearance and continuous contact along each signed press axis."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

here = Path(__file__).resolve()
sys.path[:0] = [str(here.parents[1] / "r3"), str(here.parents[1] / "r4"),
                str(here.parents[2] / "r3/scripts"), str(here.parents[2] / "r4/scripts")]
from inner_translation import swept_pairs
from inspect_glyphs import KEYS, get_primitives, read_glb
from rigid_glyph import DEPTH, MOTION, triangle_distances
from trial_glyph_depth import cap_directions, cap_query

ANGLES = (20, 30, 40)
PRECISION_MM = 5e-10
CONTACT_EPS_MM = 1e-8


def exact_minimum_travel(target, cap, axis, original_faces):
    # Positive travel beyond this projection gap places the whole target
    # farther than DEPTH from the cap, even along its axial projection.
    upper = max(0., float((cap @ axis).max() - (target @ axis).min())) + DEPTH + .001
    cursor = 0.
    previous_lower = 0.
    certificate = []
    for _ in range(len(target)*len(cap) + 1):
        distances = triangle_distances(target + cursor*axis, cap)
        i,j = np.unravel_index(distances.argmin(), distances.shape)
        if distances[i,j] >= DEPTH:
            return cursor, float(distances[i,j]), certificate, [int(original_faces[i]), int(j)]
        shape, wall = target[i:i+1], cap[j:j+1]
        def pair_gap(t):
            return float(triangle_distances(shape + t*axis, wall)[0,0])
        # A pair's distance under translation is convex, so it stays below
        # target from the cursor through its right-hand exit. Successive
        # witness intervals must overlap, apart from the root tolerance.
        start = previous_lower if certificate and pair_gap(previous_lower) < DEPTH else cursor
        lo,hi = cursor,upper
        assert pair_gap(hi) > DEPTH
        while hi-lo > PRECISION_MM:
            midpoint = (lo+hi)/2
            if pair_gap(midpoint) < DEPTH:
                lo = midpoint
            else:
                hi = midpoint
        certificate.append({
            "opaque_face": int(original_faces[i]), "cap_face": int(j),
            "known_below_target_interval_mm": [start, lo],
            "pair_exit_bracket_mm": [lo, hi],
            "pair_distance_at_interval_start_mm": pair_gap(start),
            "pair_distance_at_lower_exit_mm": pair_gap(lo),
        })
        assert hi > cursor
        assert start - previous_lower <= PRECISION_MM*1.001
        cursor, previous_lower = hi,lo
    raise RuntimeError("A finite chain of clearance witnesses did not converge")


def summarize(triangles, cap):
    if not len(triangles):
        return None
    subdivisions = 22
    weights = np.array([(i,j,subdivisions-i-j) for i in range(subdivisions+1)
                        for j in range(subdivisions+1-i)], dtype=float)/subdivisions
    samples = np.einsum("si,fij->fsj", weights, triangles).reshape(-1,3)
    values = []
    for i in range(0,len(samples),128):
        _,dist2 = cap_query(samples[i:i+128],cap)
        values.extend(np.sqrt(dist2.min(axis=1)))
    values = np.array(values)
    area = np.linalg.norm(np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]),axis=1)/2
    order = np.argsort(values)
    surface_weights = np.broadcast_to(area[:,None]/len(weights), (len(area),len(weights))).reshape(-1)
    cumulative = np.cumsum(surface_weights[order])
    median = int(np.searchsorted(cumulative, cumulative[-1]/2))
    return {"faces": len(triangles), "exact_min_mm": float(triangle_distances(triangles,cap).min()),
            "sampled_surface_median_mm": float(values[order[median]]),
            "sample_count":len(values)}


def collision_limits(moving, fixed, axis):
    first_limit = np.inf
    new_limit = np.inf
    first_events, new_events, baseline = [], [], []
    horizon = 0.
    initial_projection = float((moving @ axis).min())
    for name, branch in fixed.items():
        for mode, triangles in branch.items():
            reach = float((triangles @ axis).max()) - initial_projection
            if reach < 0:
                continue
            reach += .001
            horizon = max(horizon, reach)
            pairs = swept_pairs(moving,triangles,axis,reach)
            at_rest = [p for p in pairs if p[2] <= CONTACT_EPS_MM and p[3] >= 0]
            if at_rest:
                initial = triangle_distances(moving,triangles)
                exact = int((initial <= CONTACT_EPS_MM).sum())
                baseline.append({"part":name,"partition":mode,"sat_pairs":len(at_rest),"zero_distance_pairs":exact})
            for i,j,lo,hi in pairs:
                record = {"part":name,"partition":mode,"inner_face":i,"other_face":j,
                          "first_mm":lo,"last_mm":hi}
                if lo < first_limit-CONTACT_EPS_MM:
                    first_limit,first_events = lo,[record]
                elif abs(lo-first_limit) <= CONTACT_EPS_MM:
                    first_events.append(record)
                if lo > CONTACT_EPS_MM:
                    if lo < new_limit-CONTACT_EPS_MM:
                        new_limit,new_events = lo,[record]
                    elif abs(lo-new_limit) <= CONTACT_EPS_MM:
                        new_events.append(record)
    for record in first_events[:1]+new_events[:1]:
        a,b = record["inner_face"], record["other_face"]
        t=(record["first_mm"]+record["last_mm"])/2
        other = fixed[record["part"]][record["partition"]]
        record["exact_midinterval_gap_mm"] = float(triangle_distances(moving[a:a+1]+t*axis,other[b:b+1]).min())
    return {
        "first_contact_mm": first_limit if np.isfinite(first_limit) else None,
        "first_new_contact_mm": new_limit if np.isfinite(new_limit) else None,
        "first_contact_events": first_events, "first_new_contact_events": new_events,
        "authored_contacts": baseline, "max_search_horizon_mm": horizon,
        "horizon_rule": "Fixed part maximum axial projection minus moving-part minimum projection plus 0.001 mm",
    }


def per_key(key, original, source, motion):
    name = key + " Button"
    inner,cap = (original[name][m] for m in ("OPAQUE","BLEND"))
    joint = next(j for j in motion["joints"] if j["name"]==key.lower()+"_press")
    x,y,z = joint["axis"]
    axis = np.array([x,z,-y]); axis /= np.linalg.norm(axis)
    components = source["buttons"][key]["opaque_components"]
    letter=np.array(next(c["face_ids"] for c in components if c["colored_face_ids"]))
    dark=np.array(next(c["face_ids"] for c in components if c["dark_face_ids"]))
    scores = np.clip(cap_directions(inner[dark]) @ -axis, -1,1)
    normal_angles = np.degrees(np.arccos(scores))
    fixed={name:{"BLEND":cap},**{part:g for part,g in original.items() if part!=name}}
    collision=collision_limits(inner,fixed,axis)
    results, cached = {},{}
    for angle in ANGLES:
        faces = dark[normal_angles <= angle]
        rim = dark[normal_angles > angle]
        target = np.sort(np.r_[letter,faces])
        lookup=tuple(target)
        if lookup not in cached:
            solved, achieved, cert, pair = exact_minimum_travel(inner[target],cap,axis,target)
            cached[lookup]=(solved,achieved,cert,pair)
        t,clearance,cert,pair=cached[lookup]
        limit=collision["first_contact_mm"]
        results[angle] = {
            "required_travel_mm":t,"target_exact_min_mm":clearance,"limiting_opaque_cap_pair":pair,
            "clearance_certificate":cert,
            "letter":summarize(inner[letter]+t*axis,cap),
            "substrate_top":summarize(inner[faces]+t*axis,cap),
            "substrate_rim":summarize(inner[rim]+t*axis,cap),
            "substrate_top_face_ids":faces.tolist(),"substrate_rim_face_ids":rim.tolist(),
            "feasible":bool(limit is None or t < limit),
        }
    return {"press_axis_gltf":axis.tolist(),
            "substrate_face_angles_degrees":dict(zip(map(str,dark),normal_angles.tolist())),
            "partition_face_counts": {"OPAQUE":len(inner),"BLEND":len(cap)},
            "collision":collision,"angle_tests":results}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    args=parser.parse_args()
    source=json.loads((args.run/"r3/output/geometry_analysis.json").read_text())
    model=Path(source["source_glb"])
    assert hashlib.sha256(model.read_bytes()).hexdigest()==source["source_sha256"]
    doc,binary=read_glb(model)
    # The release meshbase stores parts in one common authored frame.
    assert all(not ({"matrix","rotation","translation","scale"} & node.keys()) for node in doc["nodes"] if "mesh" in node)
    scale=source["mm_per_native_unit"]
    original={}
    for mesh in doc["meshes"]:
        name=mesh["name"].split("_XBox Gamepad")[0]
        original[name]={k:g["vertices"][g["faces"]].astype(float)*scale for k,g in get_primitives(doc,binary,mesh).items()}
    motion=json.loads(MOTION.read_text())
    rows={}
    for key in KEYS:
        rows[key]=per_key(key,original,source,motion)
        c=rows[key]["collision"]
        print(key, "contact",c["first_contact_mm"],"first new",c["first_new_contact_mm"],
              "targets",[(i,r["required_travel_mm"],r["feasible"]) for i,r in rows[key]["angle_tests"].items()],flush=True)
    result={"target_mm":DEPTH,"exit_bracket_precision_mm":PRECISION_MM,"source_glb_sha256":source["source_sha256"],
            "motion_contract_sha256":hashlib.sha256(MOTION.read_bytes()).hexdigest(),"per_key":rows}
    (args.run/"r5/output/feasibility.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    main()
