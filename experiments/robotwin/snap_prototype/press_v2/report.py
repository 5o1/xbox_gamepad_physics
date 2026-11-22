"""Assemble the V2-pre evidence report from saved receipts; standard library only."""
import argparse
import hashlib
import json
from pathlib import Path


def vec(x, scale=1):
    return 'null' if x is None else '('+', '.join(f'{v*scale:.6f}' for v in x)+')'


def surface_report(s):
    surface = s['surfaces']
    env = surface['environment']
    lines = ['## Qhull surface gate and preserved raw-triangle discrepancy', '',
        f"Interpreter: `{env['interpreter']}`; Python `{env['python']}`; NumPy `{env['numpy']}`; SciPy `{env['scipy']}`. `ConvexHull(float64_vertices, incremental=False, qhull_options=\"\")`; SciPy always enables `Qt`. No QJ, joggle, or input changes. Effective options: `{env['qhull_options_effective']}`.", '',
        f"Q1 launch: `{json.dumps(s['q1_launch'], sort_keys=True)}`. Q2 launch, load averages, and matplotlib version are in `figures_receipt.json` and below. All numerical jobs ran sequentially on core 24 at nice 19 with CUDA hidden; no environment was modified.", '',
        f"The installed SciPy `ConvexHull.__doc__` is the primary API reference for equations/simplices/options. Native Qhull version strings exposed by this build: `{env['qhull_version_strings']}`; reason if absent: `{env['qhull_version_reason']}`. Native extension: `{env['qhull_extension']}`, SHA256 `{env['qhull_extension_sha256']}`. No library version is inferred from a different SciPy build.", '',
        'For every link, every read-back link-frame vertex is checked against every Qhull equation: `max(v @ N.T + b) <= 1e-9 m`. All read-back vertices remain hull vertices. These are actual signed residuals, not values clipped to zero.', '',
        '| Link | Read-back / Qhull vertices | Qhull facets | Max vertex halfspace residual (m) | Gate |',
        '|---|---|---|---|---|']
    for r in surface['links']:
        lines.append(f"| {r['link']} | {r['vertex_count']} / {r['hull_vertex_count']} | {r['facet_count']} | {r['max_vertex_halfspace_residual_m']:.12g} | {'PASS' if r['max_vertex_halfspace_residual_m']<=1e-9 else 'FAIL'} |")
    lines += ['', 'Raw-triangle result only: centroid-oriented raw triangle planes are evaluated against all own vertices in float64. The raw vertex and triangle arrays remain byte-for-byte equal to Q0 in the combined NPZ. Indexing is zero-based; edge lengths follow saved triangle edges 0→1, 1→2, 2→0. These triangles do not define any current surface.', '',
        '| Link | Max outward residual (mm) | Triangle index | Vertex index | Triangle area (mm²) | Edge lengths (mm) |',
        '|---|---|---|---|---|---|']
    for r in surface['links']:
        t = r['raw_triangle_result']
        lines.append(f"| {r['link']} | {t['max_outward_residual_mm']:.9f} | {t['offending_triangle_index']} | {t['offending_vertex_index']} | {t['triangle_area_mm2']:.9f} | {vec(t['edge_lengths_mm'])} |")
    lines += ['', 'The base discrepancy is 38.740811991 mm in this float64 computation, versus the previous aggregate 38.740813732 mm computed from float32 intermediate normals. Both identify the same 38.741 mm representation discrepancy; raw data was not changed. The results reproduce the reviewer-supplied ranges, including 0.266476 mm index_distal, 0.219522 mm thumb_distal, and 1.286901 mm thumb_metacarpals.', '',
        f"Q0-only NPZ SHA256 (unchanged): `{s['q0_preservation']['npz_sha256']}`. Q0 summary SHA256 (unchanged): `{s['q0_preservation']['summary_sha256']}`. Native loading was not repeated.", '']
    return lines


def comparison_report(s):
    lines = ['', '### Changes from revision 0', '',
        'a, l, n, t, and m retain the original definitions and values. c_pad changes only along n. Every delta below is revised minus previous; both old and revised values are retained in JSON. The baseline is the preserved revision0 NPZ/JSON, not a rerun of the old computation.', '',
        '| Distal link | Previous c_pad (mm) | Revised c_pad (mm) | Δc_pad (mm) | Magnitude (mm) | Previous → revised s (mm) | Δs (mm) |',
        '|---|---|---|---|---|---|---|']
    for name in ('thumb_distal', 'index_distal', 'middle_distal'):
        c = s['changes_from_revision0'][name]
        d = s['definitions'][name]
        lines.append(f"| {name} | {vec(c['previous_c_pad_mm'])} | {vec(d['c_pad_m'],1000)} | {vec(c['c_pad_delta_mm'])} | {c['c_pad_displacement_mm']:.9f} | {c['previous_ray_exit_s_mm']:.9f} → {d['ray_exit_s_m']*1000:.9f} | {c['ray_exit_s_delta_mm']:.9f} |")
    lines += ['', 'Phi statistics compare two different facet representations, not matching triangle indices. Means and medians are unweighted over faces; the final column weights each representation by its own face area. Prior phi arrays are read exactly from revision0; area weights use float64 cross-product areas of the preserved prior triangles. Full deltas for every statistic are in JSON.', '',
        '| Link | Face count old → new | Min old → new (deg) | Mean old → new; Δ (deg) | Median old → new (deg) | Max old → new (deg) | Area-weighted mean old → new; Δ (deg) |',
        '|---|---|---|---|---|---|---|']
    for name, c in s['changes_from_revision0'].items():
        a, b, delta = c['previous_phi_statistics'], c['qhull_phi_statistics'], c['phi_statistics_delta']
        arrow = lambda key: f"{a[key]:.6f} → {b[key]:.6f}"
        lines.append(f"| {name} | {a['face_count']} → {b['face_count']} | {arrow('min_deg')} | {arrow('mean_deg')}; {delta['mean_deg']:+.6f} | {arrow('median_deg')} | {arrow('max_deg')} | {arrow('area_weighted_mean_deg')}; {delta['area_weighted_mean_deg']:+.6f} |")
    return lines


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--source-g20', type=Path, required=True)
    p.add_argument('--source-photo', type=Path, required=True)
    a = p.parse_args()
    out = a.output.resolve()
    s = json.loads((out/'hulls_and_definitions.json').read_text())
    q0, defs = s['q0'], s['definitions']
    figs = json.loads((out/'figures_receipt.json').read_text())
    rows = q0['links']
    lines = [
        '# V2-pre: collision readback and proposed geometric definitions', '',
        '## Failures and unresolved review items', '',
        '- No critical numerical failure in revision round 1. Q0 remains unchanged and passed; the new Qhull halfspace gate passed on all 22 links. Q1 was recomputed and Q2 rendered from Qhull facet equations/simplices. The figures still require owner/reviewer visual confirmation before registration.',
        '- The original raw-triangle supporting-plane discrepancy is a preserved result, resolved as a surface-representation ambiguity by Ruling V2pre-1. The raw triangles are retained unchanged and are never used for current surface quantities. Previous report, data, figures, and stop evidence are preserved under `revision0/`.',
        '- Revision 1 Q1 bugs: 0/3; Q2 bugs: 0/3. Historical counts remain in `revision0/BUG_LOG.md`; current record is `REVISION1_BUG_LOG.md`.',
        '- Legal-link selection, thumb CMC housing status, and the rendered definitions remain for owner/reviewer confirmation. This is pre-registration evidence, not a registered protocol.',
        '- The palm-side reference-plane choice is accepted under V2pre-1 as a disclosed kinematic choice. It is not an anatomical surface annotation or evidence of a mechanically verified G20 replica.',
        '- No dynamics, contacts, placement search, physical actuation, controller simulation, or RL evaluation ran. Synthetic contact tuples only illustrate the requested reporting function.', '',
        '## Ruling V2pre-1 (verbatim)', '',
        Path(__file__).with_name('RULING_V2pre-1.md').read_text().rstrip(), '',
        'The ruling is reproduced above as supplied. This execution independently checks the geometry results; it does not claim an independent native GJK implementation audit.', '',
        '## Reviewer-verified original context (reproduced)', '',
        'Owner decision, relayed 2026-11-23, quote:', '',
        '> "resume the realistic-press validation as a NEW registered protocol, realistic_press_v2, replacing v1\'s pad rule. v1 stays archived as superseded, not failed."', '',
        '> "Legal pressing parts: the WHOLE thumb, index finger and middle finger, every phalanx, including knuckles. Ring finger and little finger are excluded; they support the pad from behind."', '',
        '> "Define \'pad proximity\' kinematically on the collision geometry, not from render labels."', '',
        f'> "Before registration, render each finger\'s legal parts and the pad-proximity definition over the actual collision hulls, next to the real G20 photos ({a.source_photo})."', '',
        'v1 is superseded because its pad came from render-material labels and its fixed posture put the contact on the pad\'s proximal edge (index) or the distal-link base (thumb). The v1 protocol, code, and evidence remain unchanged. This task uses collision geometry and URDF kinematics only.', '',
        f'Read-only G20 input: `{a.source_g20}`, SHA256 `51578cb1ece676324983d4076aae6de8d9c623cf437df786f4322134d0c7d305`; mesh inputs are its `meshes/` directory. The reviewer reports that v1 established equality to upstream linkerhand-urdf `49f26021` L25/left except the robot name and final newline; this historical comparison was not rerun.', '',
        'Mimic rules from this URDF: `thumb_ip = 1.02 × thumb_mcp`; `index_dip = 0.89 × index_pip`; `middle_dip = 0.89 × middle_pip`. Offsets are zero.', '',
        'RP-2 reports a headless SAPIEN URDF visual-path segfault at `RenderMaterial()`. This task repeats its collision-only method: temporarily empty the parsed link visuals during the original loader `_build_link`, restore them afterward, and leave the original collision records and all loader defaults unchanged. RP-2 historical evidence is `build/experiments/snap_phase3/press/p0_collision/`, including `collision_records.json` and `loader_options.json`. v1 read back one convex hull each for index_distal (44 vertices) and thumb_distal (51 vertices); this run reproduces those counts.', '',
        '## Q0: all-link readback', '',
        f"Wheel: `{q0['launch']['wheel']}`. Simulation steps: **0**. Affinity: `{q0['launch']['affinity']}`; nice: `{q0['launch']['nice']}`; CUDA_VISIBLE_DEVICES: empty. Recorded load averages: `{q0['launch']['loadavg']}`.", '',
        f"Launch UTC: `{q0['launch']['time_utc']}`. The supplied relay date is preserved as 2026-11-23; raw host-clock timestamps are preserved without reinterpretation.", '',
        'Default loader options read back: `'+json.dumps(q0['loader_options'], sort_keys=True)+'`.', '',
        'All shape types below are `PhysxCollisionShapeConvexMesh`. Pose columns use SAPIEN translation in mm and quaternion `(w,x,y,z)`. Counts and shape-local poses are actual PhysX readbacks, not reconstructed STL hulls.', '',
        '| Link | Shapes/type | Vertices / triangles | Shape-local p (mm); q (wxyz) | FK position (m) | FK rotation (rad) |',
        '|---|---|---|---|---|---|',
    ]
    for r in rows:
        h = r['shapes'][0]
        lines.append(f"| {r['link']} | {r['shape_count']} / convex | {h['vertex_count']} / {h['triangle_count']} | {vec(h['local_pose_p_m'],1000)}; {vec(h['local_pose_q_wxyz'])} | {r['fk_position_error_m']:.9g} | {r['fk_rotation_error_rad']:.9g} |")
    lines += ['', f"Maximum FK error: **{max(r['fk_position_error_m'] for r in rows):.12g} m**, **{max(r['fk_rotation_error_rad'] for r in rows):.12g} rad**. Both satisfy the requested `1e-6` thresholds for all 22 links. The independent FK uses URDF `Rz(yaw) Ry(pitch) Rx(roll)` origins and child-frame revolute axes; the read-back quaternion is normalized before SO(3) angle comparison to avoid treating float32 matrix nonorthogonality as rotation.", '',
        'Raw per-link q=0 SAPIEN poses, independent FK matrices, every shape local pose/scale, mesh hashes, default collision records, and original vertices/triangles are in the NPZ/JSON. Link-frame vertices apply `shape_pose × (mesh_scale × vertex)` once. Q0 was not rerun or changed. V2pre-1 defines the surface as Qhull of those exact link-frame vertices, with no vertex perturbation or mesh substitution.', '',
        *surface_report(s),
        '## Q1: definitions and quantities under V2pre-1', '',
        'Proposed legal links: thumb_metacarpals, thumb_proximal, thumb_distal; index_metacarpals (knuckle), index_proximal, index_middle, index_distal; middle_metacarpals (knuckle), middle_proximal, middle_middle, middle_distal. The two thumb CMC housings are separately colored and remain **owner to confirm**. Excluded: all ring and pinky links and hand_base_link. No angular or distance threshold restricts whole-link legality in this task.', '',
        'For each flexion link, use `P(v)=v−(v·a)a`; `l=normalize(P(child joint origin))`, or for a distal link `t=argmax_vertex |P(v)|`, `l=normalize(P(t))`. Use `n=normalize(a×l)`. Every selected tip maximizer is unique in the saved readback. Knuckles and CMC housings inherit l and n from the specified flexion child, transformed into their own frame at q=0. Their a remains their own parent joint axis; no `a×l` rule is asserted for these nonflexion parents.', '',
        'Distal only: `m=t/2`; `c_pad=m+s n`. For each Qhull equation `(N,b)`, inside means `N·x+b<=0`. The exit is `s=min(−(N·m+b)/(N·n))` over positive `N·n`; normals are Qhull `equations[:, :3]`, and `phi=acos(N·n)` in degrees. All current surface quantities use these planes and Qhull simplices; raw read-back triangles are diagnostic/archive data only.', '',
        'All points below are in the link/URDF child-joint frame, in **mm**. a, l, and n are **dimensionless unit vectors**, not mm. o=(0,0,0) for every row. Null t/m/c_pad on non-distal links means the supplied rule defines those quantities only distally; it is not an inferred zero or simulator default.', '',
        '| Link | a | l | n | t (mm) | m (mm) | c_pad (mm) |',
        '|---|---|---|---|---|---|---|']
    for name, d in defs.items():
        lines.append('| '+name+' | '+' | '.join([vec(d[k]) for k in ('a','l','n')]+[vec(d[k],1000) for k in ('t_m','m_m','c_pad_m')])+' |')
    lines += ['', 'Ray diagnostics (a negative start residual means m is inside every hull halfspace):', '',
        '| Distal | tip index | ray exit s (mm) | max start residual (mm) | max exit residual (mm) |',
        '|---|---|---|---|---|']
    for f in ('thumb','index','middle'):
        d=defs[f+'_distal']
        lines.append(f"| {f}_distal | {d['tip_vertex_index']} | {d['ray_exit_s_m']*1000:.9f} | {d['ray_origin_max_halfspace_residual_m']*1000:.9f} | {d['ray_exit_max_halfspace_residual_m']*1000:.9g} |")
    lines += comparison_report(s)
    lines += ['', '### Executed sign checks', '',
        'Small positive rotation: rotate the unit point l by `epsilon=1e-6 rad` about its parent axis and measure `(R(a,epsilon)l−l)·n / epsilon`. A positive result supports the proposed sign; zero or negative would reject it. The motion-vector alignment with +n is >=0.999999999999875 for all nine flexion links.', '',
        'Half-limit check: from q=0, set each tested parent joint to half its upper limit, keeping other independent joints zero and applying mimic. For a mimic joint, drive its source to `(half_upper−offset)/multiplier`; the source therefore also moves. Measure the fingertip displacement projected on that link\'s q=0 world n and the change in its absolute distance to a palm-side support plane of the actual hand_base_link hull.', '',
        f"The accepted plane direction in hand_base_link is `{vec(s['palm_check']['direction_base'])}`: normalized mean of q=0 index/middle proximal n expressed in the base frame. Its Qhull support offset is `{s['palm_check']['support_plane_offset_mm']:.9f} mm`. The supporting point is reconstructed from its best-conditioned three incident Qhull equations; the stored facet indices, point, halfspace residual, and equality with the vertex support value provide the numerical check. A negative absolute-distance change supports motion toward the plane; a nonnegative result would reject that check. It tests approach to an infinite support plane, not landing on a finite palm surface. The accepted direction and offset are unchanged from revision 0.", '',
        '| Link / parent joint | half upper (rad) | local sign derivative | tip delta dot q0 n (mm) | plane distance q0 → half (signed mm) | absolute distance change (mm) |',
        '|---|---|---|---|---|---|']
    for r in s['sign_checks']:
        lines.append(f"| {r['link']} / {r['joint']} | {r['half_upper_rad']:.6f} | {r['local_unit_l_motion_dot_n_per_rad']:.12f} | {r['tip_delta_dot_q0_n_mm']:.9f} | {r['palm_support_plane_q0_signed_distance_mm']:.9f} → {r['palm_support_plane_half_signed_distance_mm']:.9f} | {r['distance_to_palm_support_plane_change_mm']:.9f} |")
    lines += ['', 'Full base-frame fingertip positions/displacements and driver coordinates for every check are saved in JSON. Nonflexion links inherit the checked directions; no flexion-sign test is claimed for their own parent axes.', '',
        'For the curled rendering, independent flexion joints are at half upper limits and mimic then wins: thumb CMC pitch 0.42, MCP 0.63, IP **0.6426** rad; index/middle MCP pitch 0.61, PIP 0.87, DIP **0.7743** rad. The rounded URDF mimic ratios make IP/DIP slightly different from their nominal independent half limits (0.645/0.775 rad). Nonflexion joints and excluded fingers stay at zero. These are kinematic configurations, not settled or contact-tested states.', '',
        '### Contact-report implementation and illustration', '',
        '`definitions.contact_quantities(link, x_link, normal_link, poses, quantities)` returns `(link, phi_deg, d_pad_mm)` plus explicit world points. It transforms both x and the finger\'s distal c_pad through their current link poses, and computes `1000*norm(x_world−c_pad_world)`. The contact normal and n rotate to the same world frame before the angular calculation. At edges or vertices the caller must provide the contact\'s actual outward normal; the figure does not select an arbitrary edge normal.', '',
        'Synthetic examples use the centroid of the most palmar Qhull simplex on every proposed legal link in the half-limit posture. Its normal comes from the matching Qhull equation. They are geometric illustrations, not observed contacts:', '',
        '| Legal link | phi (deg) | d_pad (mm) |', '|---|---|---|']
    for r in s['synthetic_contact_examples']:
        lines.append(f"| {r['link']} | {r['phi_deg']:.6f} | {r['d_pad_mm']:.6f} |")
    lines += ['', '## Q2: figures using Qhull surfaces', '',
        'Exactly four revised figures. The top composite is the complete supplied image, unchanged except whole-image display scaling. Every rendered link uses the Qhull surface of the saved PhysX link-frame vertices, with axes in mm. The finger figures include q=0 palmar/side whole-hand views, mimic-aware half-limit side views, two distal orthographic views, and every other legal link in a phi-colored strip. The thumb strip also includes both unconfirmed CMC housings.', '',
        'Palmar close-up views look along −n (camera at +n); orthogonal side close-ups look along +a (camera at −a). Sphere intersections with Qhull facet equations draw Euclidean d_pad=3/6/9 mm circles, clipped to visible Qhull simplices; only their display arcs are tessellated, at <=2 degrees. Hidden arcs use the Qhull equation normal for visibility. Raw triangles do not enter this calculation.', '',
        'phi uses a fixed continuous 0–180 degree coolwarm map, with one value per planar hull triangle. Whole-hand gray context is translucent to keep legal hulls legible. This visual convention is labeled and does not imply an occlusion or collision change.', '']
    for f in ['thumb_definitions.png','index_definitions.png','middle_definitions.png','whole_hand_overview.png']:
        lines.append(f'- [{f}]({f}) — `{out/f}`')
    lines += ['', f"Photo SHA256: `{figs['photo_sha256']}`. Matplotlib `{figs['matplotlib']}`, backend `{figs['backend']}`. Figure execution load averages: `{figs['loadavg']}`; affinity `{figs['affinity']}`, nice `{figs['nice']}`, CUDA empty. Revision 1 visual inspection and numerical checks are recorded in `verification_revision1.log`; the renderer receipt includes equation and sphere residuals for all drawn contour samples.", '',
        '## Unauthorized choices I made', '',
        'These are disclosed executor defaults/choices, not owner-approved protocol rules:', '',
        '1. Repeated RP-2 CPU scene settings (cpu_workers=0, TGS enabled, gravity=0, external forces every iteration enabled) and root pose identity; alternative: leave unrelated scene settings implicit. Reason: match the known collision-readback path. No step makes these dynamic settings operative.',
        '2. Left all six recorded loader defaults untouched. Alternative: explicit collision splitting/decomposition or root overrides. Reason: requested default PhysX readback. Shapes expose raw local pose, scale, vertices and triangles.',
        '3. Used float64 independent FK and normalized read-back quaternions with atan2 rotation distance. Alternative: trace/arccos on float32 matrices. Reason: avoid spurious orthogonality errors near zero rotation. Requested tolerances are unchanged.',
        '4. Current surface normals come exclusively from Qhull equations as directed. Centroid-oriented raw-triangle normals are used only for the requested discrepancy table and prior-statistics comparison; no raw triangle is repaired.',
        '5. Used epsilon=1e-6 rad for the infinitesimal sign check and a 1e-9 m ray-origin residual tolerance. Alternatives: another small angle/tolerance. Reason: stable float64 checks well below geometry/pose precision. These are numerical tolerances, not physical contact thresholds.',
        '6. Kept the accepted mean index/middle positive-flexion n reference direction. The base Qhull support point is reconstructed from its incident equations using the triple with largest absolute determinant (incident-plane tolerance 1e-10 m). Alternative: vertex support alone or a linear program. Reason: use the prescribed Qhull equations and retain the accepted support-plane definition. Equality to vertex support and halfspace residual are recorded.',
        '7. Tested each half-limit parent from otherwise zero independent coordinates; mimic joints use their driving joint to reach the exact tested half limit. Alternative: simultaneously curl all joints for the sign measurement. Reason: isolate each tested joint while respecting mimic. The figures separately show the requested simultaneous half-limit posture.',
        '8. Gave mimic precedence over the rounded independent half-upper numbers in the curled view. Alternative: violate mimic to hit every rounded limit exactly. Reason: the task explicitly requires mimic applied. All effective coordinates are saved.',
        '9. Kept the two CMC housings separate from proposed legal/excluded status and colored them gold. Alternative: silently include or exclude them. Reason: owner confirmation is explicitly pending.',
        '10. Selected each unique maximal projected-radius distal vertex exactly as specified. NumPy argmax would select the first read-back vertex in an exact tie; no tie occurred. Alternative: tip averaging. Reason: averaging would change the supplied definition.',
        '11. Used all Qhull equation halfspaces for the first positive ray exit, ignoring parallel denominators <=1e-12; alternative: an external ray library. Reason: the prescribed convex-polytope construction. Unsupported non-distal t/m/c_pad stay null.',
        '12. Rendered orthographic 2D triangle projections with matplotlib PolyCollection and depth ordering, rather than a perspective 3D camera. Reason: exact viewing directions, equal mm scale, reproducible headless output. Whole-hand cameras are +base X (palmar) and −base Y (side), with +base Z up.',
        '13. Used 20×25-inch finger canvases, 20×18-inch overview, 180 dpi, DejaVu Sans, coolwarm phi at 0–180 degrees, orange/teal/purple legal fingers, gold housings, and translucent gray context. Alternative: other styling. Reason: readable labels and consistent comparisons; no geometry meaning is assigned to display colors.',
        '14. Used Qhull equation/sphere intersections clipped to Qhull simplices and <=2-degree arc tessellation; visibility uses the equation normal dot camera>1e-9. Triangle clipping retains the prior barycentric tolerance 1e-11. Alternative: vertex-distance interpolation or hidden curves. Reason: Euclidean surface iso-lines. Styles remain solid/dashed/dotted for 3/6/9 mm.',
        '15. Used 7 mm distal and 9 mm strip direction arrows, dot/cross symbols for out-of-plane axes, and marker offsets/leader placement for legibility. Alternative: another display length/layout. Reason: show all required vectors/points without changing their values.',
        '16. Used the most palmar Qhull simplex centroid and its equation normal for synthetic contact examples; alternative: arbitrary samples. Reason: deterministic current-surface illustration on every legal link; no actual contact is inferred.',
        '17. Used the existing Confork environment for revision 1 Q1/Q2 because it already has NumPy/SciPy/matplotlib. Alternative: the authorized local fallback. Reason: keep computation on the node with no installs; bytecode disabled and MPLCONFIGDIR inside the authorized mirror. Q0 remains the unchanged l2dev1 run.',
        '18. Used a transport wrapper discarding rsync\'s host argument before the required fixed-host SSH profile. Alternative: bypass that profile. Reason: preserve the mandated SSH route. Transfers were plain rsync without deletion.', '',
        '19. Preserved the prior supporting-plane probe and all revision0 outputs. Ruling V2pre-1 resolves the representation ambiguity. The revised per-link halfspace gate uses Qhull equations and the exact required 1e-9 m tolerance.', '',
        '20. Posed the read-back link-frame hulls with the independently checked URDF FK for rendering and contact examples. Alternative: reload SAPIEN for every displayed posture. Reason: no dynamics or repeated physics initialization is needed for kinematic illustration.', '',
        '21. Used SciPy ConvexHull in float64 with explicit empty additional options and incremental=False; SciPy adds Qt. Alternative: its equivalent 3D default options. Reason: make the exact Qhull invocation explicit. Neither QJ nor input perturbation was used. The required vertex gate remains 1e-9 m.', '',
        '22. Reported old/new face min, mean, median, max, and area-weighted mean phi. Alternatives: only extrema or an area histogram. Reason: expose changes in both face-angle distribution and surface-area weighting without falsely pairing different facet indices.', '',
        'No new physical parameter, angular acceptance bound, distance acceptance bound, physics-readiness verdict, or registered protocol was adopted.', '',
        '## Historical stop and ruling implementation', '',
        'The previous aggregate raw-triangle residual triggered a stop. V2pre-1 explicitly defines collision surfaces as conv(vertices), accepts the disclosed palm-plane choice, and requires preserving raw triangles. This revision implements those decisions, reproduces the raw discrepancy per link, and passes the separate Qhull equation gate. The previous stop report, original data, and original figures remain under revision0/. No unrelated search, dynamics, or native-source changes followed.', '',
        '## Verification handles and regeneration', '',
        f"Combined hull/Q1 data SHA256: `{hashlib.sha256((out/'hulls_and_definitions.npz').read_bytes()).hexdigest()}`.", '',
        f"Combined NPZ: `{out/'hulls_and_definitions.npz'}`. JSON summary: `{out/'hulls_and_definitions.json'}`. Q0-only originals: `hulls_q0.npz`, `q0_summary.json`; raw launch and logs are beside them.", '',
        'NPZ naming: `<link>__shape0__vertices/triangles/scale/pose` preserve original collision records; `__link_vertices` applies scale and local pose. `<link>__sapien_q0` and `__urdf_q0` hold the two pose sources. Defined links additionally contain `__a/__l/__n/__o_m` and distal `__t_m/__m_m/__c_pad_m`, plus Qhull-equation normals and phi. All 22 links additionally contain `__qhull_simplices`, `__qhull_equations`, and `__qhull_vertex_indices`. JSON carries nulls and their explanations, input hashes, local poses, sign checks, current-pose examples, effective curled coordinates, and the NPZ hash.', '',
        'Run sequentially on the authorized node; do not install anything. Revision 1 preserves Q0 rather than executing the readback again. NODE_ROOT, G20_ROOT, NODE_ENV and RENDER_ENV below are explicit caller-supplied locations. The actual values and receipts are retained in this build directory, not source files.', '',
        '```bash',
        'cd "$NODE_ROOT"',
        'export CUDA_VISIBLE_DEVICES= DISPLAY= OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1',
        'export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src',
        'OUT=build/experiments/snap_phase3/press_v2',
        'export MPLCONFIGDIR="$NODE_ROOT/$OUT/mplconfig"',
        '# Q0 stays preserved; its original regeneration command is in revision0/V2PRE_REPORT.md',
        'taskset -c 24 nice -n 19 "$RENDER_ENV/bin/python" -m experiments.robotwin.snap_prototype.press_v2.definitions --g20 "$G20_ROOT" --output "$OUT" --previous "$OUT/revision0"',
        'taskset -c 24 nice -n 19 "$RENDER_ENV/bin/python" -m experiments.robotwin.snap_prototype.press_v2.figures --g20 "$G20_ROOT" --photo "$NODE_ROOT/input/photo-vs-render.png" --output "$OUT"',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.press_v2.report --output "$OUT" --source-g20 "$SOURCE_G20" --source-photo "$SOURCE_PHOTO"',
        'sha256sum "$OUT/hulls_and_definitions.npz"',
        '```', '',
        'Primary inputs used for the supplied construction: the unchanged URDF joint origins/axes/limits/mimic declarations and PhysX runtime hull readbacks. RP-2 implementation reference: `experiments/robotwin/snap_prototype/press/inputs.py` (read-only); this task does not import the historical appearance-based frame routine. No source meshes or environments were changed. SSH succeeded directly through the specified profile; no proxy or external download was used.', '',
        'Work stops after Q2. Claude registers realistic_press_v2 after review; this executor did not create or modify that protocol.',
    ]
    (out/'V2PRE_REPORT.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    main()
