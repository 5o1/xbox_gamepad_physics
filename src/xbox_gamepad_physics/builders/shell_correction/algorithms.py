"""Exact correction algorithms from the reviewed v10 script.

Numeric values are loaded from the correction data, including tolerances and
sampling counts. The factory binds defaults after loading those values. Apart
from this binding and function nesting, only unordered BMesh traversals are
canonicalized by element index (ruling C3-final-2).
"""

def _ordered_bmesh(bm, elements):
    """Canonicalize set traversal by current source/creation sequence indices.

    No coordinates, fields, thresholds, or normal values enter this ordering.
    Prior deterministic edits make newly created element indices reproducible.
    """
    bm.verts.index_update()
    bm.edges.index_update()
    bm.faces.index_update()
    return sorted(elements, key=lambda element: element.index)


def algorithms(values, logger):
    import bpy
    import os
    import numpy as np
    from mathutils import Matrix, Vector, kdtree
    L = logger
    TOP_YZ = values['TOP_YZ']          # pad mm: top edge of the battery cover's narrow face (unchanged by the rounds)
    def _face_island(me, mw, s_mm):
        from collections import defaultdict
        uv = me.uv_layers.active.data
        sel = []
        for p in me.polygons:
            c = s_mm * (mw @ p.center); n = (mw.to_3x3() @ p.normal).normalized()
            if n.y > values['literal_L38_C17'] and values['literal_L38_C25'] <= c.y <= values['literal_L38_C40'] and -values['literal_L38_C50'] <= c.z <= values['literal_L38_C65'] and abs(c.x) <= values['literal_L38_C85']: sel.append(p.index)   # logo island only (side islands start at |x| = 31)
        return set(sel)
    def _s(q):                        # distance from the top edge in the y-z section (chord)
        return ((q.y - TOP_YZ[values['literal_L41_C26']]) ** values['literal_L41_C33'] + (q.z - TOP_YZ[values['literal_L41_C51']]) ** values['literal_L41_C58']) ** values['literal_L41_C64']
    def fix_narrow_face_uv(me_old, mw_old, me_new, mw_new, s_mm):
        isl = _face_island(me_old, mw_old, s_mm)
        uv_old = me_old.uv_layers.active.data; uv_new = me_new.uv_layers.active.data
        tris = []                                             # original triangles in (x, s) with their UVs
        for lt in me_old.loop_triangles:
            if lt.polygon_index not in isl: continue
            P = [s_mm * (mw_old @ me_old.vertices[me_old.loops[li].vertex_index].co) for li in lt.loops]
            tris.append(([(q.x, _s(q)) for q in P], [tuple(uv_old[li].uv) for li in lt.loops]))
        smax = max(v[values['literal_L50_C17']] for t in tris for v in t[values['literal_L50_C45']])
        def lookup(x, s):
            best = None
            for (a, b, c), (ua, ub, uc) in tris:
                den = (b[values['literal_L54_C21']] - c[values['literal_L54_C28']]) * (a[values['literal_L54_C37']] - c[values['literal_L54_C44']]) + (c[values['literal_L54_C53']] - b[values['literal_L54_C60']]) * (a[values['literal_L54_C69']] - c[values['literal_L54_C76']])
                if abs(den) < values['literal_L55_C26']: continue
                l1 = ((b[values['literal_L56_C21']] - c[values['literal_L56_C28']]) * (x - c[values['literal_L56_C41']]) + (c[values['literal_L56_C50']] - b[values['literal_L56_C57']]) * (s - c[values['literal_L56_C70']])) / den
                l2 = ((c[values['literal_L57_C21']] - a[values['literal_L57_C28']]) * (x - c[values['literal_L57_C41']]) + (a[values['literal_L57_C50']] - c[values['literal_L57_C57']]) * (s - c[values['literal_L57_C70']])) / den; l3 = values['literal_L57_C87'] - l1 - l2
                worst = min(l1, l2, l3)
                if best is None or worst > best[values['literal_L59_C44']]: best = (worst, l1, l2, l3, ua, ub, uc)
            w, l1, l2, l3, ua, ub, uc = best
            if w < values['literal_L61_C15']:                                         # outside every triangle: clamp to the nearest one
                l1, l2, l3 = max(l1, values['literal_L62_C33']), max(l2, values['literal_L62_C45']), max(l3, values['literal_L62_C57']); t = l1 + l2 + l3; l1, l2, l3 = l1 / t, l2 / t, l3 / t
            return (l1 * ua[values['literal_L63_C24']] + l2 * ub[values['literal_L63_C37']] + l3 * uc[values['literal_L63_C50']], l1 * ua[values['literal_L63_C62']] + l2 * ub[values['literal_L63_C75']] + l3 * uc[values['literal_L63_C88']])
        # Owner (2026-11-28): the marking keeps its original size and is centred vertically on the NEW narrow face.
        # Original face (measured from the normal map along the face): top-edge bevel s 0-1.0 mm, plain 1.0-1.2,
        # embossed plate with the logo 1.2-8.5 mm, plain below.  The new face is low-poly, so a UV kink between vertex
        # rows smears texture across a whole triangle (this made a crease above the logo).  So the island is cut with
        # three planes (top bevel, plate top, plate bottom); each face then gets its own piece of the mapping, with UV
        # seams exactly on those rows.  Geometry is unchanged (the cuts lie in the surface).
        import bmesh
        BEVEL, P0, P1, FILL_TOP, FILL_BOT = values['literal_L71_C40'], values['literal_L71_C45'], values['literal_L71_C50'], values['literal_L71_C55'], values['literal_L71_C60']
        inv = mw_new.inverted(); inv3t = mw_new.to_3x3().inverted().transposed()
        depth = values['literal_L73_C12']
        for p in me_new.polygons:
            c = s_mm * (mw_new @ p.center); nn = (mw_new.to_3x3() @ p.normal).normalized()
            if nn.y > values['literal_L76_C18'] and abs(c.x) < values['literal_L76_C37'] and c.y > values['literal_L76_C50']:
                depth = max(depth, max(_s(s_mm * (mw_new @ me_new.vertices[v].co)) for v in p.vertices))
        half = (P1 - P0) / values['literal_L78_C23']; q0, q1 = depth / values['literal_L78_C43'] - half, depth / values['literal_L78_C61'] + half
        bm = bmesh.new(); bm.from_mesh(me_new); bm.faces.ensure_lookup_table()
        tag = bm.faces.layers.int.new("narrow_face_island")
        for f in bm.faces: f[tag] = values['literal_L81_C32'] if f.index in isl else values['literal_L81_C57']
        pad = lambda co: s_mm * (mw_new @ co)
        # slant line of the new face (y-z), fitted to island vertices well below the top fillet
        import numpy as _np
        pts = _np.array([(pad(v.co).y, pad(v.co).z) for f in bm.faces if f[tag] for v in f.verts if values['literal_L85_C96'] < _s(pad(v.co)) < values['literal_L85_C118'] and abs(pad(v.co).x) < values['literal_L85_C146']])
        c0 = pts.mean(values['literal_L86_C18']); dvec = _np.linalg.svd(pts - c0)[values['literal_L86_C54']][values['literal_L86_C57']]; dvec = dvec if dvec[values['literal_L86_C81']] < values['literal_L86_C86'] else -dvec       # pointing down
        def point_at(sv):                                     # point on the slant line at chord distance sv from the top edge
            t0 = TOP_YZ; w = c0 - _np.array(t0); b_ = values['literal_L88_C50'] * (w @ dvec); c_ = w @ w - sv * sv
            t = (-b_ + (b_ * b_ - values['literal_L89_C30'] * c_) ** values['literal_L89_C41']) / values['literal_L89_C48']; return c0 + t * dvec
        from mathutils import Vector as _V
        cuts = [(_V((values['literal_L91_C17'], TOP_YZ[values['literal_L91_C29']], TOP_YZ[values['literal_L91_C40']] - BEVEL)), _V((values['literal_L91_C58'], values['literal_L91_C63'], values['literal_L91_C68'])))]          # vertical part: horizontal plane
        for sv in (q0, q1):
            P = point_at(sv); cuts.append((_V((values['literal_L93_C43'], P[values['literal_L93_C50']], P[values['literal_L93_C56']])), _V((values['literal_L93_C66'], dvec[values['literal_L93_C76']], dvec[values['literal_L93_C85']]))))
        for co, no in cuts:
            geom = [f for f in bm.faces if f[tag]]
            geom = geom + _ordered_bmesh(bm, {e for f in geom for e in f.edges}) + _ordered_bmesh(bm, {v for f in geom for v in f.verts})
            bmesh.ops.bisect_plane(bm, geom=geom, plane_co=inv @ (co / s_mm), plane_no=(inv3t @ no).normalized(), dist=values['literal_L97_C115'])
        bm.to_mesh(me_new); bm.free(); me_new.update()
        tagl = me_new.attributes["narrow_face_island"].data
        uv_new = me_new.uv_layers.active.data
        n = nf = values['literal_L101_C13']
        for p in me_new.polygons:
            if not tagl[p.index].value: continue
            nf += values['literal_L104_C14']; sc = _s(s_mm * (mw_new @ p.center))
            for li in p.loop_indices:
                q = s_mm * (mw_new @ me_new.vertices[me_new.loops[li].vertex_index].co); sv = _s(q)
                if sc < BEVEL: so = min(sv, BEVEL)                       # top bevel: as original
                elif sc < q0: so = FILL_TOP                               # plain filler above the plate
                elif sc < q1: so = P0 + min(max(sv - q0, values['literal_L109_C53']), P1 - P0)   # the plate, original size, centred
                else: so = FILL_BOT                                       # plain filler below the plate
                uv_new[li].uv = lookup(q.x, so); n += values['literal_L111_C50']
        me_new.attributes.remove(me_new.attributes["narrow_face_island"])
        # The source marks these faces flat ("sharp_face"); its imported custom normals hid that. After the shape change
        # the custom normals are reset, so the flat flags showed as facet creases (one above the logo). Smooth them.
        for p in me_new.polygons:
            c = s_mm * (mw_new @ p.center); nn = (mw_new.to_3x3() @ p.normal).normalized()
            if abs(c.x) < values['literal_L117_C22'] and c.y > values['literal_L117_C35'] and _s(c) < values['literal_L117_C50'] and nn.y > values['literal_L117_C64']: p.use_smooth = True
        isl = range(nf); s_bot = depth
        return len(isl), n, (round(smax, values['literal_L119_C37']), round(depth, values['literal_L119_C54']), round(s_bot, values['literal_L119_C71']), round(q0, values['literal_L119_C85']), round(q1, values['literal_L119_C99']))

    # ---- bottom-end bend (owner 2026-11-28: the surface around the openings is curved; the source rows were too
    # sparse, so the bend showed as a hard wedge fold under the port and jack) ----
    import math as _m
    BEND_S0, BEND_L, BEND_ALPHA = values['BEND_S0'], values['BEND_L'], values['BEND_ALPHA']   # v10 design: 8 mm line, 18 mm bend, plane angle
    def _bend_curve(n=values['literal_L125_C18']):
        th1 = _m.pi / values['literal_L126_C18'] - BEND_ALPHA; km = th1 * _m.pi / (values['literal_L126_C54'] * BEND_L); pts = [BEND_S0]; ths = [values['literal_L126_C91']]; y, z = BEND_S0
        for i in range(values['literal_L127_C19'], n):
            s0, s1 = BEND_L * (i - values['literal_L128_C31']) / (n - values['literal_L128_C41']), BEND_L * i / (n - values['literal_L128_C63'])
            t0 = km * BEND_L / _m.pi * (values['literal_L129_C36'] - _m.cos(_m.pi * s0 / BEND_L)); t1 = km * BEND_L / _m.pi * (values['literal_L129_C98'] - _m.cos(_m.pi * s1 / BEND_L))
            ds = s1 - s0; y += ds * (_m.sin(t0) + _m.sin(t1)) / values['literal_L130_C60']; z -= ds * (_m.cos(t0) + _m.cos(t1)) / values['literal_L130_C101']; pts.append((y, z)); ths.append(t1)
        y, z = pts[-values['literal_L131_C16']]                                        # continue along the cover plane, so the bend-to-plane joint is
        for i in range(values['literal_L132_C19'], values['literal_L132_C22']):                               # also re-placed (it showed a ridge)
            yy = y + values['literal_L133_C17'] * i / values['literal_L133_C28']; pts.append((yy, z - (yy - y) * _m.tan(BEND_ALPHA))); ths.append(ths[-values['literal_L133_C102']])
        return pts, ths
    # Bend v2 (2026-11-28). v10b has the bottom-end bend as a 3-segment polyline, identical for |x| <= 23 (measured on the
    # v10b shell): R rim under the openings, A, B, Q the first row of the cover plane; S is the top of the design bend
    # on the vertical end face. The coarse segments showed as a wedge under the openings and stepped corners at the grips.
    #   1. Weld coincident vertices below R only (end face / cover plane seam at B; corner edges). Above R the end face,
    #      port pocket and jack bore stay separate pieces on purpose (welding them tilted the end-face normals 45 deg).
    #   2. Cut the band with planes perpendicular to the polyline, one per ~10 deg of the design bend (grip-wall faces are
    #      not cut; they get the corner vertices through the welded edges).
    #   3. Move every vertex by its POSITION only (unwelded duplicates move together): parameter u along the polyline ->
    #      the design curve, pinned at S, R and Q (piecewise-linear correction). Surface vertices (on a face lying on the
    #      profile) and everything at the grips (|x| >= 28) snap onto the curve; other vertices near the openings (pocket
    #      and bore walls) are only translated with it, so the mouths keep their shape. Vertices > 1.4 mm inside or
    #      > 2.2 mm outside the profile and the grip walls (|x| > 32.2) do not move.
    #   4. Corner columns below R: vertices are put on the nearest row and merged (one vertex per row, no slivers);
    #      zero-area faces are removed.
    # Topology is only refined; UVs are interpolated by the cuts, so the texture (latch mark, port frame) stays continuous.
    # Tried and dropped on the way: nearest-point projection with an x fade (crumples); a rebuilt strip with transferred
    # UVs (steps at the grips, a flap under the port, a broken latch mark); a rotating bend deformer (folds at the kinks);
    # keeping v10b's offsets by size (irregular jack-fan rows, spikes at the grip step).
    BEND_POLY = values['BEND_POLY']   # (S height on the
    # vertical end face, so the openings region follows the start of the bend too), R, A, B, Q
    _BEND = {}
    def band_normals(me, mw, s_mm, tol=values['literal_L156_C35'], ang=values['literal_L156_C44'], x_max=values['literal_L156_C56']):
        """Compatibility-only N0 field; final NumPy N2w overwrites these values.

        Historical description follows. Shading of the bent band: the band is an x-extrusion of the design curve, so the loops of its faces get the
        analytic surface normal (0, -cos t, -sin t) at each vertex's curve parameter t (low-poly rows then shade like the
        smooth surface; averaged vertex normals waved by a few degrees with the irregular triangulation). The band's
        boundary edges are marked sharp BEFORE the automatic normals are read, so neighbouring faces keep normals from
        their own geometry: nothing is averaged across the boundary, and the remaining jump is the real angle there
        (0.3 deg at the cover plane, <= 2.4 deg at S, real creases at the grips and openings).
        Tried and dropped: sharing the analytic normal with neighbour corners within 30 deg (interpolated glows above the
        port), 8 deg thresholds (rows waved again), extending the analytic region above S."""
        pts, ths, sQ = _BEND["pts"], _BEND["ths"], _BEND["sQ"]; cum = _BEND["cum"]
        import numpy as _np
        P = _np.array(pts); M = mw.to_3x3(); MT = M.transposed()
        def near(y, z):
            d2 = (P[:, values['literal_L169_C19']] - y) ** values['literal_L169_C30'] + (P[:, values['literal_L169_C40']] - z) ** values['literal_L169_C51']; k = int(d2.argmin()); return k, d2[k] ** values['literal_L169_C95']
        vn = {}
        def vnorm(vi):
            if vi not in vn:
                q = s_mm * (mw @ me.vertices[vi].co); k, _ = near(q.y, q.z); t = ths[k]
                vn[vi] = (MT @ Vector((values['literal_L174_C35'], -_m.cos(t), -_m.sin(t)))).normalized()
            return vn[vi]
        band = set()
        for poly in me.polygons:
            c = s_mm * (mw @ poly.center)
            if abs(c.x) > x_max or c.y > -values['literal_L179_C38']: continue
            k, dd = near(c.y, c.z)
            if dd > tol or cum[k] > sQ + values['literal_L181_C37']: continue
            t = ths[k]; fn = (M @ poly.normal).normalized()
            if fn.dot(Vector((values['literal_L183_C26'], -_m.cos(t), -_m.sin(t)))) < _m.cos(_m.radians(ang)): continue
            band.add(poly.index)
        edge_faces = {}
        for poly in me.polygons:
            for li in poly.loop_indices: edge_faces.setdefault(me.loops[li].edge_index, []).append(poly.index)
        sharp = me.attributes.get("sharp_edge") or me.attributes.new("sharp_edge", "BOOLEAN", "EDGE")
        nsharp = values['literal_L189_C13']
        for ei, fs in edge_faces.items():
            if sum(values['literal_L191_C15'] for f in fs if f in band) == values['literal_L191_C46'] and len(fs) >= values['literal_L191_C63'] and not sharp.data[ei].value:
                sharp.data[ei].value = True; nsharp += values['literal_L192_C51']
        dbg = None
        if os.environ.get("BEND_DEBUG"):
            dbg = min((p for p in me.polygons if p.index not in band), key=lambda p: (s_mm * (mw @ p.center) - Vector((values['literal_L195_C115'], -values['literal_L195_C121'], values['literal_L195_C127']))).length)
            L("    nrm dbg face", dbg.index, "centre", [round(c, values['literal_L196_C61']) for c in s_mm * (mw @ dbg.center)], "before mark/update:",
              [[round(c, values['literal_L197_C21']) for c in (M @ Vector(me.corner_normals[li].vector)).normalized()] for li in dbg.loop_indices])
        me.update()                                                            # refresh normals after the new sharp edges
        normals = [Vector(c.vector) for c in me.corner_normals]               # automatic, with the band split off
        if dbg is not None:
            L("    nrm dbg after update:", [[round(c, values['literal_L201_C50']) for c in (M @ normals[li]).normalized()] for li in dbg.loop_indices])
        for pi in band:
            for li in me.polygons[pi].loop_indices: normals[li] = vnorm(me.loops[li].vertex_index)
        # The bottom end face is flat (0, -1, 0) above R, but the round's cuts and v10b's 0.2 mm lean above S left irregular
        # triangles whose averaged normals differ by 1-3 deg: faint facets (owner view: a light wedge left of the jack, a
        # diagonal right of the port, patches under the parting line). Its corners get the plane normal; towards the grips
        # (|x| 26 -> 29.5) they blend back to the automatic normals, which carry the upstream roll into the corner fillets.
        n_end = (MT @ Vector((values['literal_L208_C26'], -values['literal_L208_C32'], values['literal_L208_C37']))).normalized(); nend = values['literal_L208_C65']
        for poly in me.polygons:
            if poly.index in band: continue
            fn = (M @ poly.normal).normalized()
            if fn.y > -values['literal_L212_C19']: continue                       # bore and pocket walls are ~90 deg off; slivers from cuts are not
            qs = [s_mm * (mw @ me.vertices[vi].co) for vi in poly.vertices]
            if any(q.y > -values['literal_L214_C22'] or abs(q.x) > x_max or q.z < BEND_POLY[values['literal_L214_C66']][values['literal_L214_C69']] - values['literal_L214_C74'] or q.z > GROOVE_TOP + values['literal_L214_C101'] for q in qs): continue
            for li in poly.loop_indices:
                q = s_mm * (mw @ me.vertices[me.loops[li].vertex_index].co)
                t = max(values['literal_L217_C20'], min(values['literal_L217_C29'], (abs(q.x) - values['literal_L217_C46']) / values['literal_L217_C54'])); w = t * t * (values['literal_L217_C74'] - values['literal_L217_C78'] * t)
                normals[li] = (n_end * (values['literal_L218_C36'] - w) + normals[li].normalized() * w).normalized()
            nend += values['literal_L219_C16']
        me.normals_split_custom_set([tuple(n) for n in normals])
        if dbg is not None:
            L("    nrm dbg after set:", [[round(c, values['literal_L222_C47']) for c in (M @ Vector(me.corner_normals[li].vector)).normalized()] for li in dbg.loop_indices],
              "face normal", [round(c, values['literal_L223_C35']) for c in (M @ dbg.normal).normalized()])
        return len(band), nsharp, nend

    # ---- latch slot vs battery-door outline (owner issue: the latch mark sat apart from the door outline) ----
    # v10b tilts the cover plane ~10.4 deg but keeps every vertex's y, so the texture is stretched ~1.7 % along the plane.
    # Measured exactly (fixed UV points mapped to 3D): door top edge -> slot centre 15.459 mm on the approved original,
    # 15.696 mm on v10b. Fix: unfold the cover's UVs from the door edge so texture distance = surface distance, as on the
    # original: each loop moves along its face's d(uv)/dy by c = -(s - dy) (s surface distance from the door edge, dy the
    # y distance). c is linear in y on the cover, so the big low-poly cover faces carry it exactly; it is applied in full
    # from the door edge to the cover-plane row Q and faded to 0 over the short band rows B..Q (a fade on the big cover
    # faces stretched the slot itself). Only faces of the cover texture island (d(uv)/dy ~ (0, -0.00328)/mm) are touched.
    LATCH_Y_DOOR, LATCH_Y_Q, LATCH_Y_B = values['LATCH_Y_DOOR'], values['LATCH_Y_Q'], values['LATCH_Y_B']
    def latch_uv_fix(me, mw, s_mm, x_max=values['literal_L235_C37'], g=-values['literal_L235_C46']):
        import bmesh
        from mathutils import Vector as _V
        from mathutils.bvhtree import BVHTree
        bm = bmesh.new(); bm.from_mesh(me); bm.verts.ensure_lookup_table(); bm.faces.ensure_lookup_table()
        uvl = bm.loops.layers.uv.active; rot = mw.to_3x3(); inv = mw.inverted()
        pad = lambda co: s_mm * (mw @ co)
        P = {v: pad(v.co) for v in bm.verts}
        tree = BVHTree.FromBMesh(bm); up = (rot.inverted() @ _V((values['literal_L243_C61'], values['literal_L243_C64'], values['literal_L243_C67']))).normalized()
        zc = {}
        def z_at(x, y):
            k = (round(x, values['literal_L246_C22']), y)
            if k not in zc:
                loc, nrm, idx, d = tree.ray_cast(inv @ (_V((x, y, -values['literal_L248_C63'])) / s_mm), up); zc[k] = None if loc is None else pad(loc).z
            return zc[k]
        def c_plane(x, y, z):
            zd = z_at(x, LATCH_Y_DOOR)
            if zd is None: return values['literal_L252_C30']
            dy = LATCH_Y_DOOR - y; return -(((dy * dy + (zd - z) ** values['literal_L253_C64']) ** values['literal_L253_C70']) - dy)
        def corr(q):
            if q.y >= LATCH_Y_DOOR or q.y <= LATCH_Y_B: return values['literal_L255_C59']
            if q.y >= LATCH_Y_Q: return c_plane(q.x, q.y, q.z)
            zq = z_at(q.x, LATCH_Y_Q)
            if zq is None: return values['literal_L258_C30']
            t = (q.y - LATCH_Y_B) / (LATCH_Y_Q - LATCH_Y_B); return c_plane(q.x, LATCH_Y_Q, zq) * (values['literal_L259_C95'] * t * t - values['literal_L259_C107'] * t * t * t)
        # the cover's texture island: faces reachable from the slot's face across edges whose UVs agree on both sides.
        # Every loop of the island (in the cover/bend range) moves by the SAME per-vertex shift g * c along v: per-face
        # gradients differ (v10b squeezed 2.6-3x more texture into the B..Q band rows), and a per-face shift tore the
        # island at the Q row near the grips (a texture line).
        def uv_key(lp): return (round(lp[uvl].uv.x, values['literal_L264_C48']), round(lp[uvl].uv.y, values['literal_L264_C72']))
        seed = min((f for f in bm.faces if (rot @ f.normal).normalized().z < -values['literal_L265_C74']),
                   key=lambda f: (sum((P[v] for v in f.verts), _V()) / len(f.verts) - _V((values['literal_L266_C86'], -values['literal_L266_C92'], -values['literal_L266_C98']))).length)
        island = {seed}; todo = [seed]
        while todo:
            f = todo.pop()
            for lp in f.loops:
                e = lp.edge
                for g2 in e.link_faces:
                    if g2 in island: continue
                    # same UVs at both ends of the shared edge -> same island
                    l1 = {l.vert: uv_key(l) for l in f.loops}; l2 = {l.vert: uv_key(l) for l in g2.loops}
                    if all(l1.get(v) == l2.get(v) for v in e.verts): island.add(g2); todo.append(g2)
        faces = _ordered_bmesh(bm, island)                                  # corr() is 0 outside B..door edge, so no range filter
                                                              # (a filter left island faces unshifted: 0.4 mm UV seams at Q)
        cvert = {}; nl = values['literal_L279_C21']; cmax = values['literal_L279_C31']; per_vert = {}
        for f in faces:
            for lp in f.loops:
                v = lp.vert
                if v not in cvert: cvert[v] = corr(P[v])
                cc = cvert[v]
                if cc == values['literal_L285_C21']: continue
                lp[uvl].uv = lp[uvl].uv + _V((values['literal_L286_C42'], g)) * cc; nl += values['literal_L286_C63']; cmax = max(cmax, abs(cc))
                per_vert.setdefault(v.index, []).append(tuple(lp[uvl].uv))
        if os.environ.get("BEND_DEBUG"): L("    latch island faces", len(island), "in range", len(faces))
        spread = max((max(abs(p[values['literal_L289_C28']] - q[values['literal_L289_C35']]) + abs(p[values['literal_L289_C47']] - q[values['literal_L289_C54']]) for p in L_ for q in L_) for L_ in per_vert.values()), default=values['literal_L289_C121'])
        bm.to_mesh(me); bm.free(); me.update()
        return len(faces), nl, round(cmax, values['literal_L291_C39']), spread

    # ---- jack bezel ring (owner issue: the ring around the 3.55 mm jack was a crescent) ----
    # v5 shrank the jack hole from the upstream 5.73 mm to 3.55 mm and moved it 5.5 mm up; the UVs stayed on the old
    # vertices, so the bezel ring was 2.4-3.0 mm wide above the hole and 3.9-5.5 mm below it. Measured on the original
    # (exact ray-cast UVs): the end-face texture there is a planar projection (0.00327 uv/mm in x and z); hole bevel
    # radius 2.904 mm, centred on the hole (offset 0.013, -0.054); bezel ring band 4.1-5.2 mm, centre offset (0.114,
    # -0.300) from the hole; other texture lines from 5.8 mm (original edge). Fix: one circle of vertices at 3.4 mm around
    # the new hole (cut through the fan triangles), and inside it UVs from the original texture scaled by the hole ratio
    # 2.864 / 1.779, centred on the hole at the rim and on the ring at the circle (both end up concentric). Faces outside
    # the circle keep their UVs at their far vertices.
    JACK_C_NEW, JACK_R_NEW, JACK_C_ORIG, JACK_R_ORIG = values['JACK_C_NEW'], values['JACK_R_NEW'], values['JACK_C_ORIG'], values['JACK_R_ORIG']
    JACK_OFF_BEVEL, JACK_OFF_RING, JACK_R_CUT = values['JACK_OFF_BEVEL'], values['JACK_OFF_RING'], values['JACK_R_CUT']
    def jack_ring_fix(me, mw, s_mm, me_old):
        import bmesh
        from mathutils import Vector as _V
        from mathutils.bvhtree import BVHTree
        rot = mw.to_3x3(); inv = mw.inverted(); pad = lambda co: s_mm * (mw @ co)
        # affine texture map of the original end face around the old jack: sample exact UVs by ray casting
        me_old.calc_loop_triangles(); uvo = me_old.uv_layers.active.data
        PO = [pad(v.co) for v in me_old.vertices]
        tris = [([me_old.loops[li].vertex_index for li in t.loops], [_V(uvo[li].uv) for li in t.loops]) for t in me_old.loop_triangles]
        tree = BVHTree.FromPolygons(PO, [t[values['literal_L313_C39']] for t in tris])
        def uv_orig(x, z):
            loc, nrm, idx, d = tree.ray_cast(_V((x, -values['literal_L315_C49'], z)), _V((values['literal_L315_C64'], values['literal_L315_C69'], values['literal_L315_C74'])))
            if loc is None: return None
            vids, uvs = tris[idx]; a, b, c = (PO[i] for i in vids)
            v0, v1, v2 = b - a, c - a, loc - a
            d00, d01, d11, d20, d21 = v0.dot(v0), v0.dot(v1), v1.dot(v1), v2.dot(v0), v2.dot(v1); den = d00 * d11 - d01 * d01
            l1 = (d11 * d20 - d01 * d21) / den; l2 = (d00 * d21 - d01 * d20) / den
            return uvs[values['literal_L321_C19']] * (values['literal_L321_C25'] - l1 - l2) + uvs[values['literal_L321_C44']] * l1 + uvs[values['literal_L321_C58']] * l2
        cx, cz = JACK_C_ORIG; samp = []
        for dx, dz in ((values['literal_L323_C20'], values['literal_L323_C25']), (values['literal_L323_C32'], values['literal_L323_C37']), (-values['literal_L323_C45'], values['literal_L323_C50']), (values['literal_L323_C57'], -values['literal_L323_C63']), (values['literal_L323_C70'], values['literal_L323_C75']), (-values['literal_L323_C83'], -values['literal_L323_C89'])):
            uv = uv_orig(cx + dx, cz + dz)
            if uv is not None: samp.append((dx, dz, uv))
        import numpy as _np
        A_ = _np.array([[dx, dz, values['literal_L327_C29']] for dx, dz, _ in samp]); B_ = _np.array([[uv.x, uv.y] for _, _, uv in samp])
        M, *_ = _np.linalg.lstsq(A_, B_, rcond=None); fit_err = float(_np.abs(A_ @ M - B_).max())
        def tex(qx, qz):                                   # original end-face point (mm) -> uv
            r_ = _np.array([qx - cx, qz - cz, values['literal_L330_C42']]) @ M; return (float(r_[values['literal_L330_C70']]), float(r_[values['literal_L330_C84']]))
        sig = JACK_R_ORIG / JACK_R_NEW
        def mapping(x, z):
            dx, dz = x - JACK_C_NEW[values['literal_L333_C32']], z - JACK_C_NEW[values['literal_L333_C51']]; r = (dx * dx + dz * dz) ** values['literal_L333_C82']
            t = max(values['literal_L334_C16'], min(values['literal_L334_C25'], (r - JACK_R_NEW) / (JACK_R_CUT - JACK_R_NEW)))
            ox = JACK_OFF_BEVEL[values['literal_L335_C28']] + t * (JACK_OFF_RING[values['literal_L335_C52']] - JACK_OFF_BEVEL[values['literal_L335_C72']]); oz = JACK_OFF_BEVEL[values['literal_L335_C97']] + t * (JACK_OFF_RING[values['literal_L335_C121']] - JACK_OFF_BEVEL[values['literal_L335_C141']])
            return tex(cx + ox + sig * dx, cz + oz + sig * dz)
        bm = bmesh.new(); bm.from_mesh(me); uvl = bm.loops.layers.uv.active
        def rr(v):
            q = pad(v.co); return ((q.x - JACK_C_NEW[values['literal_L339_C49']]) ** values['literal_L339_C56'] + (q.z - JACK_C_NEW[values['literal_L339_C78']]) ** values['literal_L339_C85']) ** values['literal_L339_C91'], q
        def on_face(f): return (rot @ f.normal).normalized().y < -values['literal_L340_C62']          # end face / band, not the bore walls
        near = [f for f in bm.faces if on_face(f) and any(rr(v)[values['literal_L341_C60']] < JACK_R_CUT + values['literal_L341_C78'] and rr(v)[values['literal_L341_C92']].y < -values['literal_L341_C100'] for v in f.verts)]
        # 1. cut the circle: split every surface edge that crosses r = JACK_R_CUT
        cross = []
        for e in _ordered_bmesh(bm, {e for f in near for e in f.edges}):
            (ra, qa), (rb, qb) = rr(e.verts[values['literal_L345_C40']]), rr(e.verts[values['literal_L345_C56']])
            if (ra - JACK_R_CUT) * (rb - JACK_R_CUT) < values['literal_L346_C51'] and all(on_face(f) for f in e.link_faces) and qa.y < -values['literal_L346_C107'] and qb.y < -values['literal_L346_C124']:
                cross.append(e)
        new_verts = []
        for e in cross:
            va, vb = e.verts; (ra, qa), (rb, qb) = rr(va), rr(vb)
            lo, hi = values['literal_L351_C17'], values['literal_L351_C22']                                  # bisection for |p(t) - c| = R_CUT in x-z
            for _ in range(values['literal_L352_C23']):
                m = (lo + hi) / values['literal_L353_C28']; q = qa.lerp(qb, m); r = ((q.x - JACK_C_NEW[values['literal_L353_C74']]) ** values['literal_L353_C81'] + (q.z - JACK_C_NEW[values['literal_L353_C103']]) ** values['literal_L353_C110']) ** values['literal_L353_C116']
                if (r - JACK_R_CUT) * (ra - JACK_R_CUT) > values['literal_L354_C54']: lo = m
                else: hi = m
            ne, nv = bmesh.utils.edge_split(e, va, (lo + hi) / values['literal_L356_C59']); new_verts.append(nv)
        if new_verts: bmesh.ops.connect_verts(bm, verts=new_verts)
        # 2. UVs. Inside the circle: the scaled original ring. Outside it every vertex keeps its old UV, except where that
        #    UV lies inside the old ring in the texture (< 5.6 mm from its centre: the cut points on the old spokes carried
        #    the crescent's remains, a bright wedge under the jack); those are pushed out along their own texture
        #    direction to just outside the ring. A remap of the whole fan region was tried: it spread the original's
        #    bottom-edge bevel gradient (left/below the old jack) over a straight-edged patch; up-right the texture is
        #    flat (normal-map deviation 0.003), left/below it is a 0.02-0.09 gradient.
        ccx, ccz = cx + JACK_OFF_RING[values['literal_L364_C34']], cz + JACK_OFF_RING[values['literal_L364_C57']]
        Minv = _np.linalg.inv(M[:values['literal_L365_C29'], :])                          # uv offset -> mm offset (inverse of the affine map)
        def push(uv):
            d = (_np.array([uv[values['literal_L367_C27']], uv[values['literal_L367_C34']]]) - M[values['literal_L367_C43'], :]) @ Minv      # mm from the old hole centre
            qx, qz = cx + d[values['literal_L368_C24']] - ccx, cz + d[values['literal_L368_C41']] - ccz; rho = (qx * qx + qz * qz) ** values['literal_L368_C80']
            if rho >= values['literal_L369_C18'] or rho < values['literal_L369_C31']: return None
            return tex(ccx + values['literal_L370_C25'] * qx / rho, ccz + values['literal_L370_C47'] * qz / rho)
        def bore(f): return all(rr(v)[values['literal_L371_C34']] < JACK_R_NEW + values['literal_L371_C52'] for v in f.verts)
        nl = no = values['literal_L372_C14']
        for f in bm.faces:
            if bore(f): continue
            rs = [rr(v) for v in f.verts]
            if not any(r <= values['literal_L376_C24'] and q.y < -values['literal_L376_C40'] for r, q in rs): continue
            for lp, (r, q) in zip(f.loops, rs):
                if q.y >= -values['literal_L378_C23']: continue
                if r <= JACK_R_CUT + values['literal_L379_C33'] and q.y < -values['literal_L379_C49']: lp[uvl].uv = mapping(q.x, q.z); nl += values['literal_L379_C93']
                elif r <= values['literal_L380_C22'] and q.y < -values['literal_L380_C38']:
                    nw = push(tuple(lp[uvl].uv))
                    if nw is not None: lp[uvl].uv = nw; no += values['literal_L382_C58']
        bm.to_mesh(me); bm.free(); me.update()
        return len(cross), len(new_verts), nl, no, round(fit_err, values['literal_L384_C62'])

    # ---- expansion-port frame (owner issue 3: the frame's top was squashed) ----
    # Measured (exact ray-cast UVs on the original): the original opening is 17.3 x 3.82 mm (centre z -0.68); the frame
    # outline in the texture lies 2.1-2.4 mm below, 1.7-2.5 mm above and 2.2-3.4 mm beside the opening. The round's opening
    # is 21.0 x 3.79 mm (centre z 4.65); v5 moved it 5.3 mm up but the top row only 2.3 mm, so the frame's top margin
    # shrank to 1.0-1.5 mm. Fix: a rounded-rectangle loop of vertices 2.4-2.8 mm outside the opening; inside it the
    # original frame texture: the opening's own extent 1:1 in z and stretched in x to 21 mm, the frame around it (bezel
    # width, corner radii) scaled so that the frame's short side equals the jack ring's outer diameter (owner: on the real
    # pad the two are equal; upstream has the frame ~0.86 of the ring). Outside, only UVs that still point into the original
    # frame zone are pushed out of it.
    PORT_NEW = values['PORT_NEW']        # x0, x1, z0, z1 of the round's opening
    PORT_ORIG = values['PORT_ORIG']
    PORT_LOOP = values['PORT_LOOP']            # loop offsets outside the opening: sides, below, above; corner radius
    JACK_RING_OUTER_ORIG = values['JACK_RING_OUTER_ORIG']                 # upstream jack ring outer radius, mm (audit: 4.96-5.17 by direction)
    PORT_MARGIN_ORIG = values['PORT_MARGIN_ORIG']             # upstream frame outer edge beyond the opening, below / above, mm (audit)
    PORT_SIDE_ORIG = values['PORT_SIDE_ORIG']               # upstream frame outer edge beside the opening, left / right, mm (audit)
    PORT_GRAD_ORIG = values['PORT_GRAD_ORIG']                       # upstream bottom-edge gradient band starts this far below the opening, mm
    PORT_K = values['PORT_K']
    PORT_BELOW = values['PORT_BELOW'] # below: frame zone scaled by k up to the gradient band, then back to the
                                                # old 1:1 at 3.2 mm
    def port_frame_fix(me, mw, s_mm, me_old):
        import bmesh
        from mathutils import Vector as _V
        from mathutils.bvhtree import BVHTree
        rot = mw.to_3x3(); pad = lambda co: s_mm * (mw @ co)
        me_old.calc_loop_triangles(); uvo = me_old.uv_layers.active.data
        PO = [pad(v.co) for v in me_old.vertices]
        tris = [([me_old.loops[li].vertex_index for li in t.loops], [_V(uvo[li].uv) for li in t.loops]) for t in me_old.loop_triangles]
        tree = BVHTree.FromPolygons(PO, [t[values['literal_L413_C39']] for t in tris])
        def uv_orig(x, z):
            loc, nrm, idx, d = tree.ray_cast(_V((x, -values['literal_L415_C49'], z)), _V((values['literal_L415_C64'], values['literal_L415_C69'], values['literal_L415_C74'])))
            if loc is None or nrm.y > -values['literal_L416_C35'] or loc.y > -values['literal_L416_C51']: return None      # the end face only (not the connector inside)
            vids, uvs = tris[idx]; a, b, c = (PO[i] for i in vids)
            v0, v1, v2 = b - a, c - a, loc - a
            d00, d01, d11, d20, d21 = v0.dot(v0), v0.dot(v1), v1.dot(v1), v2.dot(v0), v2.dot(v1); den = d00 * d11 - d01 * d01
            l1 = (d11 * d20 - d01 * d21) / den; l2 = (d00 * d21 - d01 * d20) / den
            return uvs[values['literal_L421_C19']] * (values['literal_L421_C25'] - l1 - l2) + uvs[values['literal_L421_C44']] * l1 + uvs[values['literal_L421_C58']] * l2
        nx0, nx1, nz0, nz1 = PORT_NEW; ox0, ox1, oz0, oz1 = PORT_ORIG; side, below, above, rad = PORT_LOOP
        nhw, ohw = (nx1 - nx0) / values['literal_L423_C29'], (ox1 - ox0) / values['literal_L423_C46']; ncz, ocz = (nz0 + nz1) / values['literal_L423_C74'], (oz0 + oz1) / values['literal_L423_C91']; end = values['literal_L423_C100']; k = PORT_K
        def to_orig(x, z):
            # x: the frame ends (corners) scaled by k and anchored at the opening edge; the middle stretches; outside the
            # edge distances scale by 1/k. z: inside the opening height 1:1, outside it distances from the edge by 1/k.
            ax = abs(x); sx = values['literal_L427_C26'] if x >= values['literal_L427_C38'] else -values['literal_L427_C46']; ne = end * k
            if ax <= nhw - ne: xo = ax * (ohw - end) / (nhw - ne)
            else: xo = ohw - (nhw - ax) / k
            if z > nz1: zo = oz1 + (z - nz1) / k
            elif z < nz0:
                # below the opening the old mapping is 1:1 (the bottom-edge gradient follows): scale the frame zone by 1/k,
                # then return linearly to 1:1 at the loop, so the band rows outside it continue monotonically (a plain
                # 1/k there ran the texture backwards against the next row: a light bar under the frame)
                d = nz0 - z; df, dl = PORT_BELOW
                dd = d / k if d <= df else df / k + (d - df) * (dl - df / k) / (dl - df)
                zo = oz0 - dd
            else: zo = z - ncz + ocz
            return sx * xo, zo
        # loop: rounded rectangle, signed distance (negative inside), bounding the re-mapped region; plus a straight cut at
        # the breakpoint below the opening, so the two-segment mapping is realised on vertices (without it the faces
        # interpolated rim -> loop linearly and the bottom line landed 1.64-1.86 mm out).
        def make_sdf(off_side, off_below, off_above, r_):
            lx0, lx1, lz0, lz1 = nx0 - off_side, nx1 + off_side, nz0 - off_below, nz1 + off_above
            def f_(x, z):
                cx_, cz_ = (lx0 + lx1) / values['literal_L446_C37'], (lz0 + lz1) / values['literal_L446_C54']; hx, hz = (lx1 - lx0) / values['literal_L446_C80'] - r_, (lz1 - lz0) / values['literal_L446_C102'] - r_
                qx, qz = abs(x - cx_) - hx, abs(z - cz_) - hz
                return (max(qx, values['literal_L448_C28']) ** values['literal_L448_C36'] + max(qz, values['literal_L448_C48']) ** values['literal_L448_C56']) ** values['literal_L448_C62'] + min(max(qx, qz), values['literal_L448_C85']) - r_
            return f_
        sdf = make_sdf(side, below, above, rad)
        bm = bmesh.new(); bm.from_mesh(me); uvl = bm.loops.layers.uv.active
        def surface(f): return (rot @ f.normal).normalized().y < -values['literal_L452_C62'] and all(pad(v.co).y < -values['literal_L452_C89'] for v in f.verts)
        newv_all = []
        for fn_ in (sdf,):
            P = {v: pad(v.co) for v in bm.verts}
            cross = []
            for e in _ordered_bmesh(bm, {e for f in bm.faces if surface(f) for e in f.edges}):
                qa, qb = P[e.verts[values['literal_L458_C31']]], P[e.verts[values['literal_L458_C46']]]
                if fn_(qa.x, qa.z) * fn_(qb.x, qb.z) < values['literal_L459_C51'] and all(surface(f) for f in e.link_faces): cross.append(e)
            newv = []
            for e in cross:
                va, vb = e.verts; qa, qb = pad(va.co), pad(vb.co); lo, hi = values['literal_L462_C72'], values['literal_L462_C77']; sa = fn_(qa.x, qa.z)
                for _ in range(values['literal_L463_C27']):
                    m = (lo + hi) / values['literal_L464_C32']; q = qa.lerp(qb, m)
                    if fn_(q.x, q.z) * sa > values['literal_L465_C40']: lo = m
                    else: hi = m
                ne, nv = bmesh.utils.edge_split(e, va, (lo + hi) / values['literal_L467_C63']); newv.append(nv)
            if newv: bmesh.ops.connect_verts(bm, verts=newv)
            newv_all += newv
        # the breakpoint of the mapping below the opening is a straight line (z = bottom edge - PORT_BELOW[0]): cut it
        # straight across the inside of the loop (a rounded inner loop crossed the frame's lower corners: small kinks)
        inv_ = mw.inverted(); inv3t_ = rot.inverted().transposed()
        gf = [f for f in bm.faces if surface(f) and all(sdf(pad(v.co).x, pad(v.co).z) <= values['literal_L473_C85'] for v in f.verts)]
        nb0 = len(bm.verts)
        if gf:
            geom = gf + _ordered_bmesh(bm, {e for f in gf for e in f.edges}) + _ordered_bmesh(bm, {v for f in gf for v in f.verts})
            bmesh.ops.bisect_plane(bm, geom=geom, plane_co=inv_ @ (_V((values['literal_L477_C67'], -values['literal_L477_C73'], nz0 - PORT_BELOW[values['literal_L477_C96']])) / s_mm),
                                   plane_no=(inv3t_ @ _V((values['literal_L478_C54'], values['literal_L478_C59'], values['literal_L478_C64']))).normalized(), dist=values['literal_L478_C90'])
        newv = newv_all + [None] * (len(bm.verts) - nb0)
        P = {v: pad(v.co) for v in bm.verts}
        # inverse of the original end face's planar map near the port (for the push test), from 3 exact samples
        import numpy as _np
        smp = [(x, z, uv_orig(x, z)) for x, z in ((-values['literal_L483_C48'], values['literal_L483_C54']), (values['literal_L483_C61'], values['literal_L483_C67']), (values['literal_L483_C74'], values['literal_L483_C79']), (values['literal_L483_C86'], -values['literal_L483_C92']), (-values['literal_L483_C100'], -values['literal_L483_C107']))]
        smp = [t for t in smp if t[values['literal_L484_C31']] is not None]
        A_ = _np.array([[x, z, values['literal_L485_C27']] for x, z, _ in smp]); B_ = _np.array([[u.x, u.y] for _, _, u in smp]); M, *_ = _np.linalg.lstsq(A_, B_, rcond=None)
        Minv = _np.linalg.inv(M[:values['literal_L486_C29'], :])
        def orig_of_uv(uv):
            d = (_np.array([uv[values['literal_L488_C27']], uv[values['literal_L488_C34']]]) - M[values['literal_L488_C43'], :]) @ Minv; return float(d[values['literal_L488_C73']]), float(d[values['literal_L488_C86']])
        zx0, zx1, zz0, zz1 = ox0 - values['literal_L489_C31'], ox1 + values['literal_L489_C42'], oz0 - values['literal_L489_C53'], oz1 + values['literal_L489_C64']     # the original frame zone (outline + margin)
        nin = npush = values['literal_L490_C18']
        for f in bm.faces:
            if not surface(f): continue
            for lp in f.loops:
                q = P[lp.vert]
                if sdf(q.x, q.z) <= values['literal_L495_C32']:
                    if nx0 + values['literal_L496_C25'] < q.x < nx1 - values['literal_L496_C44'] and nz0 + values['literal_L496_C59'] < q.z < nz1 - values['literal_L496_C78']: continue      # inside the opening
                    xo, zo = to_orig(q.x, q.z)
                    # points on the opening edge map onto the original opening edge: sample 0.05 mm outside it
                    ex = max(ox0 - xo, xo - ox1, values['literal_L499_C45']); ez = max(oz0 - zo, zo - oz1, values['literal_L499_C80'])
                    if ex < values['literal_L500_C24'] and ez < values['literal_L500_C38']:
                        dxo = (-values['literal_L501_C28'] if xo < (ox0 + ox1) / values['literal_L501_C54'] else values['literal_L501_C61']); dzo = (-values['literal_L501_C75'] if zo < (oz0 + oz1) / values['literal_L501_C101'] else values['literal_L501_C108'])
                        if min(abs(xo - ox0), abs(xo - ox1)) < min(abs(zo - oz0), abs(zo - oz1)): xo += values['literal_L502_C100'] * dxo
                        else: zo += values['literal_L503_C32'] * dzo
                    uv = uv_orig(xo, zo)
                    if uv is not None: lp[uvl].uv = uv; nin += values['literal_L505_C59']
                else:
                    xo, zo = orig_of_uv(tuple(lp[uvl].uv))
                    if zx0 < xo < zx1 and zz0 < zo < zz1:                       # still points into the old frame: push out
                        dl, dr, db, dt = xo - zx0, zx1 - xo, zo - zz0, zz1 - zo; m_ = min(dl, dr, db, dt)
                        if m_ == dl: xo = zx0
                        elif m_ == dr: xo = zx1
                        elif m_ == db: zo = zz0
                        else: zo = zz1
                        r_ = _np.array([xo, zo, values['literal_L514_C44']]) @ M; lp[uvl].uv = (float(r_[values['literal_L514_C78']]), float(r_[values['literal_L514_C92']])); npush += values['literal_L514_C107']
        bm.to_mesh(me); bm.free(); me.update()
        return len(newv), len(newv), nin, npush, round(float(_np.abs(A_ @ M - B_).max()), values['literal_L516_C86'])

    # ---- parting line along the top of the bottom end (owner 2026-11-28: the line between the top and bottom shells was
    # thinner/broken between the grips) ----
    # The line is a double groove in the normal map below the end face's top edge (z 14.54, unchanged): original
    # 12.9/13.05-13.94 and 14.24-14.54 at every column. v5 moved the row under it up with the openings while the top edge
    # stayed, so the strip's texture was squeezed (13.5-13.65 to 14.18 and 14.36-14.54, varying per column: steps, and a
    # mismatch with the full-width groove on the grips). Fix: one row of vertices 2.0 mm below the top edge across the
    # end face; above it the original UVs at the same positions (1:1, the top edge did not move); the plain strip below
    # absorbs the compression.
    GROOVE_TOP, GROOVE_DEPTH = values['GROOVE_TOP'], values['GROOVE_DEPTH']       # end-face top edge; the groove pattern spans 1.64 mm below it
    def parting_line_fix(me, mw, s_mm, me_old, x_max=values['literal_L527_C49']):
        import bmesh
        from mathutils import Vector as _V
        from mathutils.bvhtree import BVHTree
        rot = mw.to_3x3(); inv = mw.inverted(); inv3t = rot.inverted().transposed(); pad = lambda co: s_mm * (mw @ co)
        me_old.calc_loop_triangles(); uvo = me_old.uv_layers.active.data
        PO = [pad(v.co) for v in me_old.vertices]
        tris = [([me_old.loops[li].vertex_index for li in t.loops], [_V(uvo[li].uv) for li in t.loops]) for t in me_old.loop_triangles]
        tree = BVHTree.FromPolygons(PO, [t[values['literal_L535_C39']] for t in tris])
        def uv_orig(x, z):
            loc, nrm, idx, d = tree.ray_cast(_V((x, -values['literal_L537_C49'], z)), _V((values['literal_L537_C64'], values['literal_L537_C69'], values['literal_L537_C74'])))
            if loc is None or nrm.y > -values['literal_L538_C35'] or loc.y > -values['literal_L538_C51']: return None
            vids, uvs = tris[idx]; a, b, c = (PO[i] for i in vids)
            v0, v1, v2 = b - a, c - a, loc - a
            d00, d01, d11, d20, d21 = v0.dot(v0), v0.dot(v1), v1.dot(v1), v2.dot(v0), v2.dot(v1); den = d00 * d11 - d01 * d01
            l1 = (d11 * d20 - d01 * d21) / den; l2 = (d00 * d21 - d01 * d20) / den
            return uvs[values['literal_L543_C19']] * (values['literal_L543_C25'] - l1 - l2) + uvs[values['literal_L543_C44']] * l1 + uvs[values['literal_L543_C58']] * l2
        bm = bmesh.new(); bm.from_mesh(me); uvl = bm.loops.layers.uv.active
        def endface(f):
            ps = [pad(v.co) for v in f.verts]
            return (rot @ f.normal).normalized().y < -values['literal_L547_C50'] and all(q.y < -values['literal_L547_C69'] and abs(q.x) <= x_max and q.z <= GROOVE_TOP + values['literal_L547_C120'] for q in ps) and max(q.z for q in ps) > GROOVE_TOP - GROOVE_DEPTH - values['literal_L547_C193']
        zc = GROOVE_TOP - GROOVE_DEPTH
        gf = [f for f in bm.faces if endface(f)]
        geom = gf + _ordered_bmesh(bm, {e for f in gf for e in f.edges}) + _ordered_bmesh(bm, {v for f in gf for v in f.verts})
        nf0 = len(bm.faces)
        bmesh.ops.bisect_plane(bm, geom=geom, plane_co=inv @ (_V((values['literal_L552_C62'], -values['literal_L552_C68'], zc)) / s_mm), plane_no=(inv3t @ _V((values['literal_L552_C110'], values['literal_L552_C115'], values['literal_L552_C120']))).normalized(), dist=values['literal_L552_C146'])
        n = values['literal_L553_C8']
        for f in bm.faces:
            if not endface(f): continue
            for lp in f.loops:
                q = pad(lp.vert.co)
                if q.z >= zc - values['literal_L558_C27']:
                    # sample inside the end face: at |x| > 30.5 the ray hits the grip piece (another texture island)
                    uv = uv_orig(max(-values['literal_L560_C34'], min(values['literal_L560_C44'], q.x)), min(q.z, GROOVE_TOP - values['literal_L560_C79']))
                    if uv is not None: lp[uvl].uv = uv; n += values['literal_L561_C57']
        nf = len(bm.faces) - nf0
        bm.to_mesh(me); bm.free(); me.update()
        return len(gf), nf, n

    # ---- bend band texture (owner issue: a faint line across the band near B/Q, strongest near the grips) ----
    # The upstream shell had a sharp low-poly edge here and painted its rounding into the normal map on both texture islands
    # (end face: G 0.57 -> 0.45 towards the edge; cover: G 0.58 -> 0.50 away from it). The round bends the geometry itself
    # (analytic band normals), so those painted gradients are redundant, and where the two islands meet on the smooth band
    # (B +- 1.5 mm) they jump: a visible line. Every band face between R and Q, outside the jack ring and the port-frame
    # zone, now samples plain texture: end-face-island faces the original end face at the same x and z = 8 mm (plain,
    # between the openings' frames and the parting line) where the round's own texel just above R is a feature, else
    # that texel (continuous at R); cover-island faces the round's own cover just past Q.
    FLAT_Z_ORIG = values['FLAT_Z_ORIG']
    def band_flatten(me, mw, s_mm, me_old, x_max=values['literal_L575_C45']):
        import bmesh
        from mathutils import Vector as _V
        from mathutils.bvhtree import BVHTree
        from mathutils.interpolate import poly_3d_calc
        if not _BEND: return None
        rot = mw.to_3x3(); pad = lambda co: s_mm * (mw @ co)
        me_old.calc_loop_triangles(); uvo = me_old.uv_layers.active.data
        PO = [pad(v.co) for v in me_old.vertices]
        otris = [([me_old.loops[li].vertex_index for li in t.loops], [_V(uvo[li].uv) for li in t.loops]) for t in me_old.loop_triangles]
        otree = BVHTree.FromPolygons(PO, [t[values['literal_L585_C40']] for t in otris])
        def uv_end(x):
            loc, nrm, idx, d = otree.ray_cast(_V((max(-values['literal_L587_C51'], min(values['literal_L587_C61'], x)), -values['literal_L587_C73'], FLAT_Z_ORIG)), _V((values['literal_L587_C98'], values['literal_L587_C103'], values['literal_L587_C108'])))
            if loc is None or nrm.y > -values['literal_L588_C35']: return None
            vids, uvs = otris[idx]; w = poly_3d_calc([PO[i] for i in vids], loc)
            return uvs[values['literal_L590_C19']] * w[values['literal_L590_C26']] + uvs[values['literal_L590_C35']] * w[values['literal_L590_C42']] + uvs[values['literal_L590_C51']] * w[values['literal_L590_C58']]
        bm = bmesh.new(); bm.from_mesh(me); uvl = bm.loops.layers.uv.active
        zR = BEND_POLY[values['literal_L592_C19']][values['literal_L592_C22']]; nx0, nx1, nz0, nz1 = PORT_NEW
        def protected(q):     # strictly inside the jack circle or the port-frame zone (vertices on their boundaries are not)
            if ((q.x - JACK_C_NEW[values['literal_L594_C30']]) ** values['literal_L594_C37'] + (q.z - JACK_C_NEW[values['literal_L594_C59']]) ** values['literal_L594_C66']) ** values['literal_L594_C72'] < JACK_R_CUT - values['literal_L594_C91']: return True
            return abs(q.x) < nx1 + max(PORT_SIDE_ORIG) * PORT_K + values['literal_L595_C63'] and q.z > nz0 - PORT_BELOW[values['literal_L595_C95']] + values['literal_L595_C100']
        # a vertex row at R on the end-face island (outside the jack circle and the port loop), so no face straddles it
        inv = mw.inverted(); inv3t = rot.inverted().transposed()
        def straddle(f):
            ps = [pad(v.co) for v in f.verts]
            return all(abs(q.x) <= x_max for q in ps) and min(q.z for q in ps) < zR - values['literal_L600_C82'] < zR + values['literal_L600_C94'] < max(q.z for q in ps) and \
                all(q.y < -values['literal_L601_C23'] for q in ps) and not any(protected(q) for q in ps) and all(l[uvl].uv.y > values['literal_L601_C101'] for l in f.loops)
        gf = [f for f in bm.faces if straddle(f)]
        ncut = values['literal_L603_C11']
        if gf:
            nv0 = len(bm.verts)
            bmesh.ops.bisect_plane(bm, geom=gf + _ordered_bmesh(bm, {e for f in gf for e in f.edges}) + _ordered_bmesh(bm, {v for f in gf for v in f.verts}),
                                   plane_co=inv @ (_V((values['literal_L607_C51'], -values['literal_L607_C57'], zR)) / s_mm), plane_no=(inv3t @ _V((values['literal_L607_C99'], values['literal_L607_C104'], values['literal_L607_C109']))).normalized(), dist=values['literal_L607_C135'])
            ncut = len(bm.verts) - nv0
        bm.faces.ensure_lookup_table()
        P = {v: pad(v.co) for v in bm.verts}
        ctris = [(f, [P[l.vert] for l in f.loops], [_V(l[uvl].uv) for l in f.loops]) for f in bm.faces]
        tri_list = []
        for f, ps, uvs in ctris:
            for i in range(values['literal_L614_C23'], len(ps) - values['literal_L614_C36']): tri_list.append((ps[values['literal_L614_C60']], ps[i], ps[i + values['literal_L614_C78']], uvs[values['literal_L614_C86']], uvs[i], uvs[i + values['literal_L614_C106']]))
        ctree = BVHTree.FromPolygons([q for t in tri_list for q in t[:values['literal_L615_C66']]], [(values['literal_L615_C73'] * i, values['literal_L615_C80'] * i + values['literal_L615_C88'], values['literal_L615_C91'] * i + values['literal_L615_C99']) for i in range(len(tri_list))])
        (qy, qz), (cy, cz) = BEND_POLY[-values['literal_L616_C36']], (-values['literal_L616_C42'], -values['literal_L616_C48'])
        dq = _V((values['literal_L617_C13'], cy - qy, cz - qz)).normalized(); nq = _V((values['literal_L617_C60'], dq.z, -dq.y))
        if nq.z > values['literal_L618_C14']: nq = -nq
        def uv_cover(x):
            o = _V((x, qy, qz)) + dq * values['literal_L620_C35'] + nq * values['literal_L620_C46']
            loc, nrm, idx, d = ctree.ray_cast(o, -nq, values['literal_L621_C50'])
            if loc is None: return None
            t = tri_list[idx]; w = poly_3d_calc(list(t[:values['literal_L623_C52']]), loc)
            uv = t[values['literal_L624_C15']] * w[values['literal_L624_C22']] + t[values['literal_L624_C29']] * w[values['literal_L624_C36']] + t[values['literal_L624_C43']] * w[values['literal_L624_C50']]
            return uv if uv.y < values['literal_L625_C28'] else None
        pts, cum, sQ = _BEND["pts"], _BEND["cum"], _BEND["sQ"]
        import numpy as _np
        PP = _np.array(pts)
        def s_of(q):
            d2 = (PP[:, values['literal_L630_C20']] - q.y) ** values['literal_L630_C33'] + (PP[:, values['literal_L630_C44']] - q.z) ** values['literal_L630_C57']; k = int(d2.argmin()); return cum[k], d2[k] ** values['literal_L630_C106']
        def uv_above_R(x):    # the round's own end-face texel just above R at this x (keeps the texture continuous at R)
            # only away from the openings (near them the texel above R belongs to the jack's pushed ring zone or the frame)
            if abs(x - JACK_C_NEW[values['literal_L633_C30']]) < JACK_R_CUT + values['literal_L633_C49'] or abs(x) < nx1 + PORT_LOOP[values['literal_L633_C81']] + values['literal_L633_C86']: return None
            loc, nrm, idx, d = ctree.ray_cast(_V((x, -values['literal_L634_C50'], zR + values['literal_L634_C61'])), _V((values['literal_L634_C73'], values['literal_L634_C78'], values['literal_L634_C83'])), values['literal_L634_C90'])
            if loc is None or loc.y > -values['literal_L635_C35'] or protected(loc): return None
            t = tri_list[idx]; w = poly_3d_calc(list(t[:values['literal_L636_C52']]), loc); uv = t[values['literal_L636_C70']] * w[values['literal_L636_C77']] + t[values['literal_L636_C84']] * w[values['literal_L636_C91']] + t[values['literal_L636_C98']] * w[values['literal_L636_C105']]
            return uv if uv.y > values['literal_L637_C28'] else None
        ne = nc = values['literal_L638_C14']; cache_e, cache_c = {}, {}
        for f in bm.faces:
            ps = [P[v] for v in f.verts]
            if any(abs(q.x) > x_max for q in ps) or any(q.y > -values['literal_L641_C59'] for q in ps): continue
            if any(q.z > zR + values['literal_L642_C26'] for q in ps) or any(protected(q) for q in ps): continue
            ss = [s_of(q) for q in ps]
            if any(dd > values['literal_L644_C20'] or sv > sQ + values['literal_L644_C37'] for sv, dd in ss): continue
            vs = [l[uvl].uv.y for l in f.loops]
            if all(v > values['literal_L646_C19'] for v in vs):
                for l in f.loops:
                    key = round(P[l.vert].x, values['literal_L648_C41'])
                    if key not in cache_e: cache_e[key] = uv_above_R(P[l.vert].x) or uv_end(P[l.vert].x)
                    if cache_e[key] is not None: l[uvl].uv = cache_e[key]
                ne += values['literal_L651_C18']
            elif all(values['literal_L652_C17'] < v < values['literal_L652_C28'] for v in vs):
                for l in f.loops:
                    key = round(P[l.vert].x, values['literal_L654_C41'])
                    if key not in cache_c: cache_c[key] = uv_cover(P[l.vert].x)
                    if cache_c[key] is not None: l[uvl].uv = cache_c[key]
                nc += values['literal_L657_C18']
        bm.to_mesh(me); bm.free(); me.update()
        return ncut, ne, nc

    def merge_within_pieces(bm, pad, region, dist):
        """remove_doubles restricted to one connected piece at a time, so separate pieces (seams) never merge."""
        import bmesh
        comp = {}; cid = values['literal_L664_C21']
        for f in bm.faces:
            if f in comp: continue
            st = [f]; comp[f] = cid
            while st:
                h = st.pop()
                for e in h.edges:
                    for k in e.link_faces:
                        if k not in comp: comp[k] = cid; st.append(k)
            cid += values['literal_L673_C15']
        groups = {}
        for v in bm.verts:
            if not v.link_faces or not region(pad(v.co)): continue
            groups.setdefault(comp[v.link_faces[values['literal_L677_C44']]], []).append(v)
        n0 = len(bm.verts)
        for vs in groups.values():
            if len(vs) > values['literal_L680_C21']: bmesh.ops.remove_doubles(bm, verts=vs, dist=dist)
        return n0 - len(bm.verts)

    def repair_tjunctions(bm, pad, region):
        """Pieces of the shell meet along coincident open boundaries (seams). When cuts split the edge on one side only,
        split the partner edge at the same points (same positions), so both sides move together and stay unwelded."""
        import bmesh
        total = values['literal_L687_C12']
        for _ in range(values['literal_L688_C19']):
            bedges = [e for e in bm.edges if e.is_boundary and region(pad(e.verts[values['literal_L689_C78']].co)) and region(pad(e.verts[values['literal_L689_C109']].co))]
            bverts = _ordered_bmesh(bm, {v for e in bedges for v in e.verts}); Pp = {v: pad(v.co) for v in bverts}
            n = values['literal_L691_C12']
            for e in bedges:
                if not e.is_valid: continue
                a, b = e.verts; pa, pb = Pp[a], Pp[b]; ab = pb - pa; L2 = ab.length_squared
                if L2 < values['literal_L695_C20']: continue
                on = []
                for v in bverts:
                    if v is a or v is b or not v.is_valid: continue
                    t = (Pp[v] - pa).dot(ab) / L2
                    if values['literal_L700_C19'] < t < values['literal_L700_C30'] - values['literal_L700_C34'] and (pa + ab * t - Pp[v]).length < values['literal_L700_C74']: on.append((t, v))
                if not on: continue
                on.sort(key=lambda tv: tv[values['literal_L702_C38']]); cur_e, cur_a, prev = e, a, values['literal_L702_C70']
                for t, v in on:
                    fac = (t - prev) / (values['literal_L704_C36'] - prev)
                    ne, nv = bmesh.utils.edge_split(cur_e, cur_a, fac); nv.co = v.co.copy(); n += values['literal_L705_C94']
                    cur_e = next(x for x in nv.link_edges if b in x.verts); cur_a, prev = nv, t
            total += n
            if n == values['literal_L708_C16']: break
        return total

    def bend_v2(me_new, mw_new, s_mm, step_deg=values['literal_L711_C43'], out_full=values['literal_L711_C58'], out_zero=values['literal_L711_C72'], in_full=values['literal_L711_C85'], in_zero=values['literal_L711_C98'], x_full=values['literal_L711_C110'], x_zero=values['literal_L711_C123'],
                x_cut=values['literal_L712_C18'], x_corner=values['literal_L712_C33']):
        import bmesh
        from mathutils import Vector as _V
        pts, ths = _bend_curve()
        cum = [values['literal_L716_C11']]
        for a_, b_ in zip(pts[:-values['literal_L717_C28']], pts[values['literal_L717_C36']:]): cum.append(cum[-values['literal_L717_C58']] + ((b_[values['literal_L717_C68']] - a_[values['literal_L717_C76']]) ** values['literal_L717_C83'] + (b_[values['literal_L717_C91']] - a_[values['literal_L717_C99']]) ** values['literal_L717_C106']) ** values['literal_L717_C112'])
        def c_at(sv):
            for j in range(values['literal_L719_C23'], len(cum)):
                if cum[j] >= sv:
                    t = (sv - cum[j - values['literal_L721_C34']]) / max(cum[j] - cum[j - values['literal_L721_C61']], values['literal_L721_C65'])
                    return (pts[j - values['literal_L722_C32']][values['literal_L722_C35']] + t * (pts[j][values['literal_L722_C52']] - pts[j - values['literal_L722_C65']][values['literal_L722_C68']]), pts[j - values['literal_L722_C81']][values['literal_L722_C84']] + t * (pts[j][values['literal_L722_C101']] - pts[j - values['literal_L722_C114']][values['literal_L722_C117']])), ths[j]
            return pts[-values['literal_L723_C20']], ths[-values['literal_L723_C29']]
        def s_near(q):
            k = min(range(len(pts)), key=lambda j: (pts[j][values['literal_L725_C55']] - q[values['literal_L725_C62']]) ** values['literal_L725_C69'] + (pts[j][values['literal_L725_C81']] - q[values['literal_L725_C88']]) ** values['literal_L725_C95']); return cum[k], ths[k]
        PL = BEND_POLY; seg = []; ucum = [values['literal_L726_C38']]
        for a_, b_ in zip(PL[:-values['literal_L727_C27']], PL[values['literal_L727_C34']:]):
            dy, dz = b_[values['literal_L728_C20']] - a_[values['literal_L728_C28']], b_[values['literal_L728_C35']] - a_[values['literal_L728_C43']]; ln = (dy * dy + dz * dz) ** values['literal_L728_C75']; seg.append((a_, (dy / ln, dz / ln), ln)); ucum.append(ucum[-values['literal_L728_C140']] + ln)
        uQ = ucum[-values['literal_L729_C15']]
        def param(y, z):                                       # (u along the polyline, signed offset: + outside the shell)
            best = None
            for (a_, (ty, tz), ln), u0 in zip(seg, ucum):
                t = max(values['literal_L733_C20'], min(ln, (y - a_[values['literal_L733_C41']]) * ty + (z - a_[values['literal_L733_C60']]) * tz)); fy, fz = a_[values['literal_L733_C84']] + t * ty, a_[values['literal_L733_C100']] + t * tz
                dd = ((y - fy) ** values['literal_L734_C30'] + (z - fz) ** values['literal_L734_C46']) ** values['literal_L734_C52']
                if best is None or dd < best[values['literal_L735_C41']]:
                    side = (y - fy) * tz - (z - fz) * ty           # outward normal of a segment going down/back is (tz, -ty)
                    best = (u0 + t, dd if side >= values['literal_L737_C46'] else -dd, dd)
            return best[values['literal_L738_C20']], best[values['literal_L738_C29']]
        def poly_at(u):
            for (a_, (ty, tz), ln), u0 in zip(seg, ucum):
                if u <= u0 + ln + values['literal_L741_C30']: return (a_[values['literal_L741_C47']] + (u - u0) * ty, a_[values['literal_L741_C70']] + (u - u0) * tz), (ty, tz)
            return PL[-values['literal_L742_C19']], seg[-values['literal_L742_C28']][values['literal_L742_C31']]
        sR, thR = s_near(PL[values['literal_L743_C24']]); sQ, thQ = s_near(PL[-values['literal_L743_C50']])
        (cRy, cRz), _ = c_at(sR); (cQy, cQz), _ = c_at(sQ)
        d0 = (cRy - PL[values['literal_L745_C19']][values['literal_L745_C22']], cRz - PL[values['literal_L745_C35']][values['literal_L745_C38']]); d1 = (cQy - PL[-values['literal_L745_C59']][values['literal_L745_C62']], cQz - PL[-values['literal_L745_C76']][values['literal_L745_C79']])
        # pins: S (top of the bend on the end face), R (rim under the openings) and Q (first cover-plane row) stay put;
        # the correction is piecewise-linear between them (pinning only S and Q moved R and the port frame 0.14 mm)
        knots = [values['literal_L748_C13'], ucum[values['literal_L748_C23']], uQ]
        def pin(uk):
            lam = uk / uQ; (cy, cz), _ = c_at(sR + lam * (sQ - sR)); (py, pz), _ = poly_at(uk); return (cy - py, cz - pz)
        kd = [pin(k) for k in knots]
        def corr(u):
            for (ka, kb), (da, db) in zip(zip(knots[:-values['literal_L753_C50']], knots[values['literal_L753_C60']:]), zip(kd[:-values['literal_L753_C75']], kd[values['literal_L753_C82']:])):
                if u <= kb + values['literal_L754_C25']:
                    t = max(values['literal_L755_C24'], min(values['literal_L755_C33'], (u - ka) / (kb - ka))); return (da[values['literal_L755_C73']] + t * (db[values['literal_L755_C86']] - da[values['literal_L755_C94']]), da[values['literal_L755_C102']] + t * (db[values['literal_L755_C115']] - da[values['literal_L755_C123']]))
            return kd[-values['literal_L756_C19']]
        def shift(u):                                          # curve minus profile at the same parameter (<= ~0.5 mm)
            lam = max(values['literal_L758_C18'], min(values['literal_L758_C27'], u / uQ)); (cy, cz), _ = c_at(sR + lam * (sQ - sR))
            c0, c1 = corr(u); cy, cz = cy - c0, cz - c1
            (py_, pz_), _ = poly_at(u)
            return (cy - py_, cz - pz_)
        def weight(q):
            ax = abs(q.x)
            if ax >= x_zero: return values['literal_L764_C32'], None, values['literal_L764_C43']
            u, off = param(q.y, q.z)
            if u <= values['literal_L766_C16'] or u >= uQ - values['literal_L766_C34']: return values['literal_L766_C47'], u, off
            full, zero = (out_full, out_zero) if off >= values['literal_L767_C52'] else (in_full, in_zero)
            dd = abs(off)
            if dd >= zero: return values['literal_L769_C30'], u, off
            wx = values['literal_L770_C13'] if ax <= x_full else values['literal_L770_C38'] * (values['literal_L770_C45'] + _m.cos(_m.pi * (ax - x_full) / (x_zero - x_full)))
            wd = values['literal_L771_C13'] if dd <= full else values['literal_L771_C36'] * (values['literal_L771_C43'] + _m.cos(_m.pi * (dd - full) / (zero - full)))
            return wx * wd, u, off
        inv = mw_new.inverted(); inv3t = mw_new.to_3x3().inverted().transposed()
        pad = lambda co: s_mm * (mw_new @ co)
        bm = bmesh.new(); bm.from_mesh(me_new)
        # weld coincident vertices of the bottom end first: the end face and the back plane are separate pieces whose
        # seam (the B row) otherwise shades as a crisp line, and welded pieces are cut and moved as one surface
        # Only below the rim R: above it the end face, the port pocket and the jack bore are separate pieces on purpose
        # (welding them merged the mouth edges into one smooth fan and tilted the end-face normals by up to 45 deg).
        # Not across the grip seam either (|x| > 30.5): the grip and the bottom are separate pieces, and that piece
        # boundary is the visible parting line around the pad (welding it filled the line at both bottom corners).
        reg = [v for v in bm.verts if (lambda q: abs(q.x) <= values['literal_L782_C57'] and -values['literal_L782_C67'] <= q.y <= -values['literal_L782_C83'] and -values['literal_L782_C93'] <= q.z <= values['literal_L782_C107'])(pad(v.co))]
        nv0 = len(bm.verts); bmesh.ops.remove_doubles(bm, verts=reg, dist=values['literal_L783_C70'] / s_mm); welded = nv0 - len(bm.verts)
        # cut rows: one per step_deg of the design bend between R and Q, skipping rows next to A and B
        cuts = []; th = (int(_m.degrees(thR) / step_deg) + values['literal_L785_C55']) * step_deg
        while _m.radians(th) < thQ - _m.radians(values['literal_L786_C44']):
            j = min(range(len(ths)), key=lambda k: abs(ths[k] - _m.radians(th)) + (values['literal_L787_C79'] if cum[k] <= sQ else values['literal_L787_C102']))
            lam = (cum[j] - sR) / (sQ - sR); u = lam * uQ
            if all(abs(u - uc) > values['literal_L789_C29'] for uc in ucum): cuts.append(u)
            th += step_deg
        def geom_faces():                                      # band faces only: grip-wall faces are not cut (they get the
            out = []                                          # new corner vertices through the welded shared edges)
            for f in bm.faces:
                ps = [pad(v.co) for v in f.verts]
                if all(abs(q.x) <= x_cut for q in ps) and any(weight(q)[values['literal_L795_C68']] > values['literal_L795_C73'] for q in ps): out.append(f)
            return out
        for u in cuts:
            (py, pz), (ty, tz) = poly_at(u)
            gf = geom_faces(); geom = gf + _ordered_bmesh(bm, {e for f in gf for e in f.edges}) + _ordered_bmesh(bm, {v for f in gf for v in f.verts})
            bmesh.ops.bisect_plane(bm, geom=geom, plane_co=inv @ (_V((values['literal_L800_C66'], py, pz)) / s_mm), plane_no=(inv3t @ _V((values['literal_L800_C111'], ty, tz))).normalized(), dist=values['literal_L800_C145'])
        nrep = repair_tjunctions(bm, pad, lambda q: abs(q.x) <= values['literal_L801_C60'] and -values['literal_L801_C70'] <= q.y <= -values['literal_L801_C86'] and -values['literal_L801_C96'] <= q.z <= values['literal_L801_C111'])
        # surface vertices (on a face that lies on the profile) snap onto the curve; all other vertices in reach (the
        # walls of the port pocket and the jack bore near their mouths) are only translated with it. Snapping those
        # walls flared the mouths (a glow above the port, a dark wedge at the jack).
        rot = mw_new.to_3x3()
        def poly_n(u):
            (_, _), (ty, tz) = poly_at(max(values['literal_L807_C39'], min(uQ, u))); return (tz, -ty)
        cosS = _m.cos(_m.radians(values['literal_L808_C29']))
        surf = set()
        for f in bm.faces:
            ps = [pad(v.co) for v in f.verts]; c = sum(ps, _V()) / len(ps)
            if abs(c.x) > x_zero: continue
            u, off = param(c.y, c.z)
            if abs(off) > values['literal_L814_C22'] or u < -values['literal_L814_C34'] or u > uQ + values['literal_L814_C50']: continue
            n = (rot @ f.normal).normalized()
            if max(n.y * a + n.z * b for a, b in (poly_n(u - values['literal_L816_C57']), poly_n(u), poly_n(u + values['literal_L816_C85']))) >= cosS:
                surf.update(f.verts)
        key = lambda q: (round(q.x * values['literal_L818_C33']), round(q.y * values['literal_L818_C51']), round(q.z * values['literal_L818_C69']))      # 2 um grid: unwelded duplicates
        surf_pos = {key(pad(v.co)) for v in surf}
        surf = {v for v in bm.verts if key(pad(v.co)) in surf_pos}               # same rule for every copy of a point
        moved = values['literal_L821_C12']; touched = set(); corner_q = []
        rows_all = sorted(set([round(c, values['literal_L822_C36']) for c in ucum] + [round(c, values['literal_L822_C66']) for c in cuts]))
        # corner columns below R: put each vertex on the nearest row (within 0.6 mm); vertices that would end up closer
        # than 0.45 mm along the profile share one parameter (v10b's junction had two vertices whose order reverses when
        # snapped: a flipped sliver). They become coincident inside their own piece and are collapsed by
        # dissolve_degenerate below; merging across pieces would weld the grip seam.
        cu = sorted({round(param(pad(v.co).y, pad(v.co).z)[values['literal_L827_C55']], values['literal_L827_C59']) for v in bm.verts if abs(pad(v.co).x) >= x_corner and weight(pad(v.co))[values['literal_L827_C134']] > values['literal_L827_C139']
                     and param(pad(v.co).y, pad(v.co).z)[values['literal_L828_C53']] > ucum[values['literal_L828_C63']] + values['literal_L828_C68']})
        groups = []
        for u_ in cu:
            if groups and u_ - groups[-values['literal_L831_C35']][values['literal_L831_C38']] < values['literal_L831_C43']: groups[-values['literal_L831_C57']].append(u_)
            else: groups.append([u_])
        corner_u = {}
        for gr in groups:
            m_ = sum(gr) / len(gr); r_ = min(rows_all, key=lambda r: abs(r - m_)); rep = r_ if abs(r_ - m_) <= values['literal_L835_C107'] else m_
            for u_ in gr: corner_u[u_] = rep
        if os.environ.get("BEND_DEBUG"):
            L("    debug sR sQ uQ", round(sR, values['literal_L838_C42']), round(sQ, values['literal_L838_C56']), round(uQ, values['literal_L838_C70']), "d0", [round(c, values['literal_L838_C90']) for c in d0], "d1", [round(c, values['literal_L838_C123']) for c in d1], "cuts", [round(c, values['literal_L838_C158']) for c in cuts])
            for v in bm.verts:
                q = pad(v.co)
                if abs(q.x - values['literal_L841_C25']) < values['literal_L841_C33'] and q.y < -values['literal_L841_C48'] and -values['literal_L841_C56'] < q.z < values['literal_L841_C66']:
                    w, u, off = weight(q); L("    debug v", [round(c, values['literal_L842_C66']) for c in q], "w %.2f u %s off %.2f" % (w, None if u is None else round(u, values['literal_L842_C143']), off), "shift", [round(c, values['literal_L842_C172']) for c in shift(u)] if u is not None else None)
        for v in bm.verts:
            q = pad(v.co); w, u, off = weight(q)
            if w <= values['literal_L845_C16']: continue
            # surface vertices snap onto the curve (this also flattens v10b's grip edge-strip step, which otherwise left
            # slivers); feature vertices keep their offset (translated)
            if abs(q.x) >= x_corner and u > ucum[values['literal_L848_C45']] + values['literal_L848_C50']:                 # corner column below R: one vertex per row
                uk = round(u, values['literal_L849_C26'])
                if uk in corner_u: u = corner_u[uk]; corner_q.append(v)
            (py_, pz_), _ = poly_at(u); dy_, dz_ = shift(u)
            k = values['literal_L852_C12'] if (v in surf or abs(q.x) >= values['literal_L852_C45']) else values['literal_L852_C56']   # openings (|x| <= 22) keep their walls; at the grips
                                                                  # everything snaps (keeping v10b's step there made spikes)
            ty_ = py_ + dy_ + k * (q.y - py_); tz_ = pz_ + dz_ + k * (q.z - pz_)
            nq = _V((q.x, q.y + w * (ty_ - q.y), q.z + w * (tz_ - q.z)))
            v.co = inv @ (nq / s_mm); moved += values['literal_L856_C43']
            for f in v.link_faces: touched.add(f)
        for f in touched: f.smooth = True
        # near the corners several source edges converge at the junction, so cut points land < 0.4 mm apart and make
        # sliver faces (stretched texture, odd normals). Cluster vertices by position (single linkage, 0.4 mm) and move
        # every member of a cluster, in every piece, to the cluster mean: coincident copies on the grip seam stay
        # coincident (no crack, no weld); inside a piece the collapsed edges are dissolved below.
        zone = lambda q: values['literal_L863_C21'] <= abs(q.x) <= values['literal_L863_C41'] and -values['literal_L863_C51'] <= q.y <= -values['literal_L863_C67'] and -values['literal_L863_C77'] <= q.z <= values['literal_L863_C91']
        zv = [v for v in bm.verts if zone(pad(v.co))]
        pos = {}
        for v in zv: pos.setdefault(key(pad(v.co)), []).append(v)
        keys = list(pos.keys()); kp = {k: pad(pos[k][values['literal_L867_C49']].co) for k in keys}; parent = {k: k for k in keys}
        def root(k):
            while parent[k] != k: parent[k] = parent[parent[k]]; k = parent[k]
            return k
        for i, a in enumerate(keys):
            for b in keys[i + values['literal_L872_C26']:]:
                if (kp[a] - kp[b]).length < values['literal_L873_C40']: parent[root(a)] = root(b)
        clusters = {}
        for k in keys: clusters.setdefault(root(k), []).append(k)
        nclu = values['literal_L876_C11']
        for ks in clusters.values():
            if len(ks) < values['literal_L878_C21']: continue
            tgt = sum((kp[k] for k in ks), _V()) / len(ks); nclu += values['literal_L879_C64']
            for k in ks:
                for v in pos[k]: v.co = inv @ (tgt / s_mm)
        nmerge = nclu
        nv1 = len(bm.verts)
        # remove zero-area faces left by the merge (they broke the wireframe overlay and would reach the STL)
        rv = [v for v in bm.verts if (lambda q: abs(q.x) <= values['literal_L885_C56'] and -values['literal_L885_C66'] <= q.y <= -values['literal_L885_C82'] and -values['literal_L885_C92'] <= q.z <= values['literal_L885_C106'])(pad(v.co))]
        re_ = _ordered_bmesh(bm, {e for v in rv for e in v.link_edges})
        nf0 = len(bm.faces); bmesh.ops.dissolve_degenerate(bm, dist=values['literal_L887_C64'] / s_mm, edges=re_)
        tiny = [f for f in bm.faces if f.calc_area() * s_mm * s_mm < values['literal_L888_C65'] and any(v in set(rv) for v in f.verts)]
        if tiny: bmesh.ops.delete(bm, geom=tiny, context="FACES_ONLY")
        degen = nf0 - len(bm.faces); merged = nv1 - len(bm.verts)
        # check: faces on the band that face inward (flipped) after the move
        rot_ = mw_new.to_3x3(); flipped = values['literal_L892_C38']
        for f in bm.faces:
            ps = [pad(v.co) for v in f.verts]; c = sum(ps, _V()) / len(ps)
            if abs(c.x) > x_cut + values['literal_L895_C30'] or not (-values['literal_L895_C43'] <= c.y <= -values['literal_L895_C59'] and -values['literal_L895_C69'] <= c.z <= values['literal_L895_C83']): continue
            u_, off_ = param(c.y, c.z)
            if abs(off_) > values['literal_L897_C23']: continue
            (_, _), (ty, tz) = poly_at(max(values['literal_L898_C39'], min(uQ, u_))); n = (rot_ @ f.normal).normalized()
            if n.y * tz + n.z * (-ty) < -values['literal_L899_C37']:
                flipped += values['literal_L900_C23']
                if os.environ.get("BEND_DEBUG"): L("    flipped face at", [round(t, values['literal_L901_C80']) for t in c], "verts", [[round(t, values['literal_L901_C116']) for t in q] for q in ps], "area %.4f" % (f.calc_area() * s_mm * s_mm))
        _BEND["flipped"] = flipped
        bm.to_mesh(me_new); bm.free(); me_new.update()
        _BEND.update(pts=pts, ths=ths, cum=cum, sQ=sQ)
        return welded, len(cuts), nmerge, nrep, moved, len(touched), merged, degen, _BEND["flipped"], round(_m.degrees(thR), values['literal_L905_C121']), round(_m.degrees(thQ), values['literal_L905_C148'])

    return locals()
