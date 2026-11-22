# Ruling SP-1 (reviewer): the T4 centre is the frozen plan file, not a fresh contact_plan; score with the frozen T4 scorer

Record this ruling verbatim in your report. Revision round 1 of 3 for Task SP. S1 and S2 bug budgets reset to 3.

You were right to stop. Root cause: my protocol text. It says the centre is "The T4 contact_plan point unchanged (tests/acceptance/robotwin/probe.py)". The intent was "the T4 centre point unchanged". As you found, the frozen T4 suite loads its plans from `tests/acceptance/data/ruling20_sdf303_v1.json` (executor.reset_case does not call probe.contact_plan), and V4 passed with those plans. Where my wording and the T4 behavior differ, the protocol's governing phrase "T4 criteria unchanged" and the reproduction control decide.

Decisions:
1. Centre = the frozen plan of each case, loaded exactly as the frozen executor loads it (every field, including point_m, direction, start_m). Gate (critical): the centre plans you run are byte-for-byte the frozen ones.
2. Off-centre positions: u1, u2 by PCA of the pressed link's cooked hull vertices projected on the plane perpendicular to the FROZEN press direction, in the same cap state the executor has at case reset; h1, h2 as the protocol says (D-pad: u1 = normalize(cross(frozen direction, D-pad joint axis)) as probe.contact_plan does, h1 = h2 = 4 mm). Offset point = frozen point_m +/- 0.5 h u. Contact = probe.ray_surface(pressed-link hulls, offset point, outward = -frozen direction). Start = contact + outward * (radius + approach_clearance_m), the same start rule as probe.contact_plan. A missed ray is 'position off cap'.
3. Keep your fresh-vs-frozen centre comparison (up to 1.198 mm; limits fields differ for A, B, X, Y) as a recorded result in the report. Do not investigate it further and do not use the fresh centres anywhere.
4. Scoring: use the frozen T4 scoring code exactly as V4 ran it (its target threshold per channel, including 0.3 for the D-pad, and its misfire evaluation, whatever function it uses). The protocol's mention of `probe.misfires` is my shorthand for "the T4 misfire rule"; if the T4 scorer differs from probe.misfires, the T4 scorer wins; report which function it is. Item 3 (point force) and the CFM-0 cases use the same scorer on their signal traces. Item 3's crossing and release forces use the same per-channel target threshold.
5. Re-render the S1 figures with the corrected positions (at most 4), then continue with S2 and S3 as in the task.

Everything else is unchanged.
