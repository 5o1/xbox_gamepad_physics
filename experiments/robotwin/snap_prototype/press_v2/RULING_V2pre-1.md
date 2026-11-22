# Ruling V2pre-1 (reviewer): the read-back triangles are not exact hull faces; define every surface quantity on the convex hull of the read-back vertex set

Record this ruling verbatim in your report. Revision round 1 of 3 for Task V2-pre. Q1 and Q2 bug budgets reset to 3.

You were right to stop. I located the residual myself from your NPZ (per link, centroid-oriented triangle planes, max vertex outside any own triangle plane): `hand_base_link` 38.741 mm (one triangle, area 33 mm^2, edges 16-40 mm, so not a sliver); proposed legal links 0.105-1.287 mm (index_distal 0.266, thumb_distal 0.220, thumb_metacarpals 1.287); CMC housings 0.957 and 2.500 mm. For every link, all read-back vertices are vertices of their own Qhull convex hull, and the maximum vertex residual against the Qhull facet planes is 0.0 mm. This is the same kind of discrepancy v1 found (0.27 mm on index_distal). Root cause: my task said "the read-back hull" without saying which representation defines the surface. The read-back triangles are not an exact facet set; the vertex set is what PhysX's GJK support mapping uses, and the shape is conv(vertices).

Decisions:
1. The collision surface of every link is the convex hull of its read-back link-frame vertices, computed with Qhull (scipy.spatial.ConvexHull; record version and options). Use its facet planes (`equations`) for outward normals, phi, the c_pad ray exit, the d_pad surface iso-lines, and the "palm-side support plane" check. Do not use the read-back triangles for any of these. Gate (critical): every vertex inside every Qhull halfspace within 1e-9 m, per link.
2. Keep the read-back triangles in the data as recorded. Report the per-link triangle-plane residual table (max outward residual, the offending triangle index, its area and edge lengths) as a result. Do not "fix" it.
3. Recompute Q1 and re-render the four Q2 figures with the Qhull surface; nothing else in the definitions changes. Report the change in c_pad, n-ray exit s and phi statistics against your previous values.
4. If the node renderer environment lacks scipy, you may run Q1/Q2 locally with an existing local environment that has numpy/scipy/matplotlib (no installs anywhere); record which interpreter and versions. The Q0 readback stays as is (it passed).
5. Your palm-side reference-plane choice for the half-limit sign check is accepted as a disclosed choice; keep it, with the plane now from the Qhull hull.

Everything else is unchanged. Stop after Q2.
