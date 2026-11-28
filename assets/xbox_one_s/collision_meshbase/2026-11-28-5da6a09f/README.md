# Xbox One S automatic collision mesh base

Generated from direct sim_visual geometry using all triangle primitives and A-2/P3. The body shell and front plate are area-ranked; ABXY use the largest capped-volume piece; stick body and grip ring remain separate overlapping closed shells.

P3 retains decorative recess detail. The reviewed 2026-10-11 meshbase filled the underside connector recess; this version does not implement that fill policy. Occupied openings and openings closed only for watertightness are recorded separately in generation_details.json. Branched boundaries have unresolved occupancy and are reported explicitly.

Two independent P3 runs must produce identical OBJ bytes. Every rounded output shell must be closed, manifold, consistently wound, outward, with zero frozen-test SAT pairs. These geometry gates do not establish contact-physics readiness or appearance approval.

Model by BatonyRobson, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode). Package/orchestration code is MIT. The separate scripts/maintainer_tools/pymeshlab_repair.py program is GPL-3.0-or-later and uses PyMeshLab 2025.7.post1; users consume these versioned mesh outputs without running that tool. Regenerate with scripts/regenerate_assets.py.
