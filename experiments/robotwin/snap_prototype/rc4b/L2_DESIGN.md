# L2 design note: expose solver batch thresholds (no build)

This is a thin-binding design, not an RC4 drive or limit fix. The historical
32/1 and 128/16 full-matrix solution is correct but expensive in the station;
batch isolation could reduce its cost while the pad and robots are disconnected.
It cannot give a contacting robot fewer substeps than the pad. It is also not
needed to explain the R-1 result that the drive deficit is absent on the measured
dynamic and articulation-fingertip paths.

The source reference is PhysX tag `107.3-physx-5.6.1`, commit
`5ca9f472105a90d70d957c243cb0ef36fe251a9f`:

- `physx/include/PxScene.h:1630-1648`: set/getSolverBatchSize.
- `physx/include/PxScene.h:1650-1668`: set/getSolverArticulationBatchSize.
  Both setters must run outside simulation.
- `physx/include/PxSceneDesc.h:733-763`: task-chain threshold semantics,
  overhead warning, default rigid-body threshold 128 and articulation threshold 16.
- `physx/source/lowleveldynamics/src/DyTGSDynamics.cpp:688-729`: merges complete
  islands into a batch while both thresholds have not been reached; line 719 is
  the controlling condition. A threshold does not split an existing island.
- The same file, `:1003-1018`, `:1686-1703`, `:1802`, and `:1936`, takes iteration
  maxima from rigid bodies and articulations. `:1897-1899` derives substep dt
  from the resulting position count.

Links:
[public scene API source](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/include/PxScene.h#L1630-L1668),
[batch construction](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L688-L729).

Proposed SAPIEN surface: optional scene-creation fields `solver_batch_size` and
`solver_articulation_batch_size`, plus paired system getters and idle-scene
setters using the exact existing PhysX APIs. Omitting fields preserves SDK
defaults; no default policy changes. Reject invalid zero/out-of-range values
according to the SDK contract, and prohibit mutation during scene.step.
Serialize requested values and expose actual readback as with the external-force
flag. Preserve system reconstruction/clone paths where applicable.

First candidate after approval: articulation threshold 1; retain rigid threshold
128 initially. This allows the loop to stop after the first complete island that
contains an articulation. If a rigid-body-only island is also a concern, evaluate
the rigid threshold independently rather than lowering both without attribution.
These are scheduling choices, not physical parameters.

Acceptance after a separately approved implementation: repeat project-policy
and boosted pad settings in the same pinned station, with default thresholds
and articulation threshold 1; measure native and full-step wall/CPU distributions,
island/contact ownership, effective iteration behavior, and frozen case results.
Use disconnected and contacting controls. Support the cost hypothesis if the
disconnected robot work falls while pad behavior is unchanged. Refute it if
runtime stays high or task overhead dominates. Predict no isolation benefit
within an actually connected pad/hand island; verify that explicitly.

No binding, adapter, SDK rebuild, or batch-size prototype was produced for Task R.
Existing historical adapters were not invoked to change scene batching.
