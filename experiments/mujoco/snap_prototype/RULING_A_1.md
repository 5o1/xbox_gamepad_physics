# Ruling A-1 (reviewer): one post-registration MuJoCo diagnostic group, `click_limit`

Record this ruling verbatim in your report.

I reviewed your A1-A4 deliverables. I recomputed MuJoCo cells from raw traces with my own code (A 4 ms C1: H 0.0048 %Fp, L 0.0173 %Fp, release P/Fr 0.9905, overtravel 165 %T; Guide 1 ms C1: 0.0026/0.0094 %Fp, overtravel 293 %T) and audited `reference/convergence.json` (184/184 comparisons pass at 1.25 us, max |dq| 0.00128 T). They match your tables. The registered MuJoCo result stays NO_GO (K5) exactly as you reported; nothing in the registered tables changes.

Finding to isolate: every MuJoCo failure is K5, from the inherited native soft limit (solreflimit 0.02 s) on 0.2-1.3 g bodies. Even the 0.3 Fp preload sits about 0.17 T beyond the top stop at rest.

## Add one diagnostic group (report-only; label: "added after registration, 2026-11-19, after the K5 finding")

`click_limit`: identical to `MuJoCo_main` except that the four button joints use the project's existing, owner-approved click limit response, `CLICK_LIMIT_RESPONSE` in `src/xbox_gamepad_physics/mujoco/numerics.py` (read-only): solreflimit [1e-6, 5.0], solimplimit [0.9999, 0.9999, 0.001, 0.5, 2.0], margin 1e-8 m, applied with the same mechanism the project builder uses for the stick clicks (`builder.py` around line 203; reuse its semantics including the margin/reference shift it documents), and the option flags that policy states (refsafe as the policy says). Record every value. That policy was approved for stick clicks at 0.5 ms; its use here at 1 and 4 ms on these joints is a diagnostic, not a claim that it is approved for them.

Run all point-force cases and all probe cases for 4 buttons x 2 dt in this group, evaluate with the unchanged `metrics.evaluate`, and add:
- a `click_limit` table in the same format as the registered MuJoCo table, plus its probe table and dynamics vs both references;
- C1 and C4 comparison plots that overlay `click_limit` with the registered MuJoCo traces and both references (new files; keep the existing ones).

Do not change anything else (relay, spring expression, damping, contact parameters, metrics, protocol). If the click-limit response cannot be applied to these joints as the builder does it, stop and say why.

Commit the script changes (`chore: add MuJoCo click-limit diagnostic group`), update `trackA_REPORT.md` (keep the registered verdict at the top unchanged; add the diagnostic results in a separate clearly labelled section), and end with the same style of final message (failures in the new group, paths).
