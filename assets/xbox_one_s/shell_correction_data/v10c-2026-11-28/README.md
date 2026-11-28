# Xbox One S v10c shell correction data

This is the frozen input recipe for the reproducible shell-correction stage. It
retains the reviewed historical algorithm and displacement values. It is a visual
geometry correction, not a calibrated mechanical replica or contact-physics
acceptance result. The source model and textures remain subject to their original
CC BY 4.0 attribution recorded elsewhere in this repository.

`v10b_displacement.npz` is an unchanged byte copy of the historical
`build/experiments/body_parts_export/v5/v10b_displacement.npz`. Its MD5 is
`374d077774fdb8cc1981aca1095495d8`. The arrays `v0_table_mm`, `d_table_mm`, and
`table_from_pad_mm` use millimeters in the fixture table frame (the last array is
the pad-to-table homogeneous transform). The stage matches source shell positions
to this field and applies only the shell's displacements. Other components retain
their upstream data.

`parameters.json` records every named recipe constant and numeric literal of
`apply_round_in_approved_blend.py`, historical MD5
`b1240ad8c8a162a8f701bf2f514c350e`. Literal identifiers preserve the original
one-based source line and zero-based column, for example `literal_L62_C54`.
The identifier is an implementation location, not a hand-picked mesh face index.
Signed literals retain the original unary operator in the ported code.

Each parameter has `value`, `units`, `source`, `derivation`, and `uncertainty`.
A null source has a reason. `implementation_source` identifies where a frozen
literal was recorded even when its physical origin is unknown. A null unit means
the available record did not establish that expression's unit; this avoids
assigning millimeters to array indices, UVs, normal components, and mixed-unit
expressions by guessing. Null uncertainty means no quantified uncertainty was
recorded, rather than zero error. The numeric executable recipe remains available
to reproduce history; none of these nulls is replaced by a simulator default.

The named evidence is drawn from the historical scripts in
`build/experiments/body_parts_export/v5/`, the owner's
`<owner-local>/controller_mesh_iter/CHANGELOG.txt`, and
`docs/shell_correction_stage_design.md`. These are historical records: the ignored
script has no git history. The report
`docs/reports/xbox_one_s_physics_asset_report_review.md` records the original 153 mm
overall-width source and the limitation of uniform scaling. The scratch scripts
and owner changelog are not runtime dependencies.

The largest provenance limits are explicit:

| Parameter or group | Evidence and limitation |
| --- | --- |
| Overall width, `CONTROLLER_WIDTH_MM` | Microsoft 1708 product-sheet width, 153 mm; overall scaling only, no product tolerance recorded. |
| `TOP_YZ`, `BEND_S0`, `BEND_POLY`, latch row positions | Digital source/v10b profile measurements and script comments; not controller metrology. |
| `BEND_L`, `BEND_ALPHA` | Historical 18 mm design bend; 10.37 degrees is the rounded solved tangent angle, not an owner-measured angle. |
| Jack center and radii | Historical digital hole fits; the owner's 3.55 mm bore target was applied upstream in v5, but the frozen UV radius is 1.779 mm. |
| Jack bevel and ring offsets | Normal-map feature circle fits from exact ray-cast source UV samples. |
| Port bounds and margins | Digital bounds and normal-map feature audits; 21 mm width follows owner measurement. The approximately 3.79 mm lip height remains inherited. |
| `PORT_K`, `PORT_BELOW` | Derived from the named recorded constants in their original arithmetic order. |
| Groove top/depth and band sampling height | Digital source groove audit and historical texture mapping choices. |
| `TOL_MM`, `JACK_R_CUT`, `PORT_LOOP`, `DISPLACEMENT_MIN_MM`, `SHARP_ANGLE_DEG` | Values are in the historical executable record; exact selection rationale was not found, so source is null. |
| Remaining numeric literals | Original script location recorded individually; undocumented units or physical provenance remain null. |

All six UV-patch switches are enabled by default: `narrow_face_uv`, `latch_uv`,
`jack_ring_uv`, `parting_line_uv`, `port_frame_uv`, and `band_flatten_uv`. A future
texture re-bake can disable them explicitly. Changing a switch produces a
different recipe and output version. The baseline recipe retains the original
step order: displacement, narrow face, latch, bend, jack, parting line, port,
band flatten, whole-shell T-junction repair, and shading/normals.

Use the stage with pinned Blender 4.5.9 LTS and glTF add-on 4.5.51:

```sh
python scripts/build_shell_correction.py \
  --source assets/xbox_one_s/source/xbox_one_s_controllergamepad_animated.glb \
  --data assets/xbox_one_s/shell_correction_data/v10c-2026-11-28 \
  --output 'assets/xbox_one_s/corrected_source/{version}' \
  --blender /path/to/blender-4.5.9-linux-x64/blender
```

The stage expands `{version}` to the date and canonical recipe fingerprint. An
existing version directory is never overwritten. To replay this dated snapshot,
add `--created 2026-11-28`. The generated `stats.json` retains generator blob ids,
input digests, stage counts, transplant observations and Blender verification.

Export both fixture STLs from that generated GLB with a built profile:

```sh
python scripts/export_fixture_stl.py \
  --source assets/xbox_one_s/corrected_source/GENERATED_VERSION/xbox_one_s_controllergamepad_animated.corrected.glb \
  --data assets/xbox_one_s/shell_correction_data/v10c-2026-11-28 \
  --kinematics /path/to/resources/kinematics/xbox_one_s.json \
  --output /path/on/compute-node/fixture-output \
  --blender /path/to/blender-4.5.9-linux-x64/blender
```

Scale is read from `visual.meters_per_native_unit` in that profile. The fixture
frame is read from the unchanged NPZ. Open edges are reported without repair;
these visual surfaces are not guaranteed printable solids.

`version.json` follows the fixed resource-version schema. File digests record
provenance; the stage does not assert them at runtime. This owner-specified data
snapshot retains the identifier `v10c-2026-11-28`.
