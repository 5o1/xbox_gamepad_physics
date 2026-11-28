# Xbox One S correction data with topology cleanup

This version preserves every value and displacement byte from
`v10c-2026-11-28`, then enables a final, switchable `topology_cleanup` step.
See the original snapshot README for historical algorithm/data provenance.
The complete copied parameter records remain in this version's parameters.json.

Owner Task C2 (2026-11-28) fixes minimum triangle height at 1e-5 mm and
maximum vertex movement at 1e-4 mm in the pad frame. These are algorithm
settings, not metrology. Their parameter records cite that instruction;
physical uncertainty is not claimed. Collapse is restricted to one original
piece. Partner seams retain distinct vertices even when coordinates align.

`step_switches.topology_cleanup` is true by default. Set it to false in a
new data version to disable cleanup; never overwrite this snapshot. Previous
correction steps and all six UV patch switches are unchanged. The old data and
corrected_source/2026-11-28-307bc409 remain preserved.

Use scripts/build_shell_correction.py with this data directory, the original
author GLB, pinned Blender 4.5.9 LTS, and a new output `{version}` directory.
The resulting stats include all removed/split-face pad-frame locations and
piece-local collapse/displacement records. Digests are provenance only.

Final shading uses deterministic NumPy N2w, with its smoothing angle fitted from the upstream authored split structure. Historical N0 normal settings remain only to preserve the geometry exporter record layout; their normal values are overwritten. Original polygon provenance is generated during each build, never read from a frozen candidate.
