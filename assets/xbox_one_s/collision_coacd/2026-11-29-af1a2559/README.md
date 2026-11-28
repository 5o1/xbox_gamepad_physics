# Xbox One S CoACD resource

Generated automatically from the selected collision_meshbase. Model by BatonyRobson, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode).

`manifest.json` records the policy, actual CoACD defaults, thresholds and per-shell hull counts. `components.*.file` points to the source hull OBJ; `coacd` names its runtime destination. User builds copy these hulls and derive SDF shells from meshbase; they never run CoACD.

H1 checks every source meshbase vertex against the hull union at the unchanged 10 um normalized-halfspace tolerance. Missed vertices are assigned in batches to the hull with the smallest true Euclidean outside distance, with lowest ordinal on exact ties, then those hulls are grown by a convex hull and rechecked. The manifest records changed components/hulls and growth. A no-op retains the original CoACD OBJ bytes. This vertex gate is not a continuous-triangle surface or solid-interior containment certificate.

Regenerate with `python3 scripts/regenerate_assets.py --through collision_coacd`. A new version does not imply appearance, contact or hardware validation. Previous versions remain available through resource_versions.json.
