# Draft only — not submitted

Title: Opt-in TGS articulation drive response control for a kinematic-contact force deficit

## Problem and evidence

On CPU PhysX 5.6.1, a force-driven one-DOF articulation held by a kinematic
sphere delivers less force than nominal k times actual joint displacement from
the drive target. The ratio agrees with the implicit-drive free-response factor
`x = 1/(1+h*(h*k+c)*r)`. Increasing position iterations reduces h and the deficit,
but a shared island/batch can spread the increased count to large robot
articulations.

This is path-specific in our measurements. A 0.2 kg dynamic sphere pinned in
translation by a separate world joint, and a 0.02 kg position-driven prismatic
articulation fingertip, both balance the nominal spring against actual joint
displacement without this deficit. External qf=k*e equilibrium also has no
deficit. We do not propose changing defaults or compensating every contact.

Environment: SAPIEN `3.0.3+concon.physx5.6.1.a3.l2dev1`, CPU TGS, PhysX public
tag `107.3-physx-5.6.1`, commit
`5ca9f472105a90d70d957c243cb0ef36fe251a9f`. External forces every TGS iteration
is on. The reported a3 PhysX changes affect build/cooking, not these solver
formulas. Results are prototype numerical controls, not hardware calibration.

## Compact reproduction parameters

Use a fixed root, one prismatic child, gravity/friction/armature zero, force
drive, wide limits, and a frictionless 4 mm kinematic sphere against a flat cap.
For the Guide fixture: child mass 0.000200000053 kg; k=1866.207092 N/m;
c=0.07283001454 N*s/m, T=0.0007251785396074228 m, and H reference
q_ref=-0.30*0.87/k m. Hold a fixed sphere target for 0.5 s with nominal joint
displacements 0.1T, 0.3T, 0.6T; use the final 0.1 s and actual measured q.
The corresponding travel scale is a diagnostic profile parameter, not an
identified controller specification. No licensed controller mesh is needed.

At 1 ms / 10 position iterations, x_pred=0.885170913. At 4 ms / 64 it is
0.944100988. The actual-displacement force ratio follows these values. Across
four fixture joints and four iteration settings, the maximum absolute mismatch
is about 1.394e-6. With the finite-mass paths, all 48 ratios per path are within
2.383e-6 of 1. Raw traces and complete fixture code can accompany the issue.

The original test used commanded sphere depth in the denominator and was mixed
(33/48), because contacts did not hold the button at exactly that depth. After
seeing those data, the reviewer registered a separately labeled post-hoc gate
using actual joint displacement. Both verdicts and depth errors are retained.
CFM=0 controls nearly eliminate the tested depth loss without removing the
implicit-drive factor. These are two effects, not interchangeable evidence.

## Source pointers and request

The force-drive helper is in
[`DyCpuGpuArticulation.h:74-90`](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/lowleveldynamics/shared/DyCpuGpuArticulation.h#L74-L90).
Free joint response is passed at
[`DyFeatherstoneArticulation.cpp:2610-2615`](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L2610-L2615)
and `:2692-2699`. Dynamic contacts run before the drive at
[`DyTGSDynamics.cpp:2576-2587`](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L2576-L2587);
kinematic/static contacts run internally after the drive at
`DyFeatherstoneArticulation.cpp:4725-4733`.

Would maintainers consider an opt-in per-DOF scale on response used only in
implicit-drive coefficient calculation, or a contact-aware effective response?
The default would remain 1/current behavior. Actual mass/contact/limit impulse
responses must remain unchanged. A zero response scale must affect only the
coefficient denominator while preserving the original positive-response validity
test: the existing helper returns x=0 for a zero unitResponse input, so simply
passing scaled response zero into it would disable the drive. We recognize the transient/stability risks of
reducing implicit numerical damping, and do not claim a static match alone is
a general passivity fix.

An application-side contact-conditional gain compensation passes 184/184
point-force and 30/32 kinematic probe cases at project iteration counts. Its
remaining failures are released-limit D-pad K5 failures at 4 ms, not residual
static drive-force failures. The proposed response option is not claimed to
resolve those or replace limit validation. No engine implementation or build
has been made for this request; this draft has not been sent upstream.
