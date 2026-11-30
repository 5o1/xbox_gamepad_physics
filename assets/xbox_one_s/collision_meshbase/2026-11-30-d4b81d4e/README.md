# Xbox One S automatic collision mesh base

Generated from direct sim_visual geometry using all triangle primitives and A-5/P1e. The body shell and front plate are area-ranked; ABXY use the largest capped-volume piece; stick body and grip ring remain separate overlapping closed shells.

P1e uses zero-displacement pinch splitting, minimum-area DP caps, and at most six SAT repair passes with adjacency rings 1,2,3,3,3,3. Scalar Python round(value,9) runs immediately after the unchanged weld/cleanup and before piece selection. No post-quantization weld, smoothing or centroid-fan repair is used.

The Guide's prismatic swept range (rest to full travel, from the motion contract) is carved out of the shell pieces it intersects (owner 2026-11-30); see swept_carve in generation_details.json.

Decorative recess detail is not systematically removed. The reviewed 2026-10-11 meshbase filled the underside connector recess; this version does not implement that fill policy. Occupied openings and openings closed only for watertightness are recorded separately in generation_details.json. Branched boundaries have unresolved occupancy and are reported explicitly.

Two independent P1e runs must produce identical OBJ bytes. Raw repair coordinates must match manually parsed output float64 bytes, including sign-zero; serialization must be idempotent. Every parsed output shell must be closed, manifold, consistently wound, outward, with zero frozen-test SAT pairs. These geometry gates do not establish contact-physics readiness or appearance approval.

Model by BatonyRobson, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode). The repair path is MIT and calls no GPL code. Model licensing is independent of the repair implementation. Regenerate with scripts/regenerate_assets.py.
