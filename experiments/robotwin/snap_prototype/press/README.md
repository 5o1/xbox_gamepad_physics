# Registered realistic-press executor

The frozen specification is
`experiments/common/snap_prototype/realistic_press_v1.json` at `20a8b45`.
This report-only task does not change the v3 verdict or decision 1.

Execution stopped at the P0 upstream URDF comparison, before loading SAPIEN
or starting any dynamics. The vendor URDF differs by its robot name and by
omitting the upstream file's final newline. All XML content agrees after the
robot-name substitution, but the task explicitly requires a stop for any
other difference. No input was normalized or modified.

Reproduce that gate with the already downloaded upstream file:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src python3 -m experiments.robotwin.snap_prototype.press.verify_urdf \
  --upstream "$UPSTREAM_URDF" --vendor "$G20_URDF" \
  --output build/experiments/snap_phase3/press/inputs
```

Exit status 2 records the stop. Exact hashes, the diff, byte counts, newline
flags, pending gates, and reviewer question are in the generated
`build/experiments/snap_phase3/press/PRESS_REPORT.md` and `inputs/` sidecars.
No scene-S or scene-P runner has executed. The next action requires the
reviewer's explicit ruling on the final newline; P1 remains a separate
mandatory review gate before dynamics.
