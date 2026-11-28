# L4 design note: opt-in drive-response control (not implemented)

R-1 distinguishes a kinematic-contact drive deficit from contact depth loss.
The actual-displacement gate confirms the kinematic formula in all 48 cells;
the same deficit is absent in 48 dynamic-sphere and 48 articulation-fingertip
cells. Therefore an engine option must be opt-in, preserve the default, and
avoid assuming every contact needs the kinematic correction.

In PhysX `107.3-physx-5.6.1` (commit
`5ca9f472105a90d70d957c243cb0ef36fe251a9f`), the force-drive coefficient is
`x = 1/(1+h*(h*k+c)*r)`:

- `physx/source/lowleveldynamics/shared/DyCpuGpuArticulation.h:74-90` computes the
  force-drive coefficient; `:92-108` has the acceleration-drive counterpart.
- `physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2565-2577`
  computes the revolute self-response; `:2648-2658` is the prismatic counterpart.
- `:2610-2615` and `:2692-2699` pass free response and TGS stepDt to the drive
  formula. Actual contact-constrained response is not included there.
- `:4630` freezes the existing drive impulse during velocity iterations.
- `:4725-4733` resolves static contacts after the link drive;
  `DyTGSDynamics.cpp:2576-2587` resolves dynamic contacts before the drive.

Proposed small API: a dimensionless per-DOF drive coefficient response scale
alpha in [0,1], default 1. For an opted-in force drive, only the coefficient
denominator uses `alpha*r`; actual response used to propagate impulses, solve
contacts, friction, and limits remains unchanged. Preserve the helper's validity
test against the original positive r: line 81 returns x=0 when its unitResponse
argument is zero, so naively passing alpha*r=0 into the existing helper would
disable the drive rather than produce x=1. The proposed expression is
`original_r > 0 ? 1/(1+a*alpha*original_r) : 0`. Alpha=0 then makes x=1 for a
valid DOF; it does not give the body infinite mass. An acceleration-drive implementation needs
the mathematically equivalent denominator change, not an arbitrary change to
force units. Defer modes, envelope behavior, and platforms not yet validated
instead of guessing compatibility.

An application could choose alpha only for a known held static contact. A
contact-aware engine version could estimate the effective response under active
contact constraints. That is more principled than requiring users to know the
island's effective h, but it is a larger change: speculative contacts, multiple
normals, friction, moving kinematics, finite-mass pressers, and contact activation
must be handled. Treat the estimate as an unvalidated design, not r_eff=0 for
every reported contact. The R-1 dynamic-path result is a required control.

Unlike gain compensation, response scaling leaves nominal physical k and c
unchanged. It still changes integration and can reduce numerical damping in
free motion if applied there. No claim of stability or passivity follows from
matching a static force. Default alpha=1 must be identical to current behavior.
Runtime writes must follow the engine's supported joint-property update rules;
CPU/GPU data layout, serialization, articulation rebuild, and cloning require
explicit implementation work. The helper is shared CPU/GPU code, but that does
not establish complete GPU support for a new field.

Required validation after approval: old and revised hold gates side by side;
external qf equilibrium; the entire frozen v2 matrix at 10/1 and 64/16; static,
dynamic, and articulation contacts; free return, snap switching, contact release,
and the frozen pad suite with its exact binding/exception rules. Measure station
native/full-step cost and retain all known limit failures. Reject a candidate
that overcompensates the dynamic path or changes no-contact behavior without an
explicitly registered reason.

Task R's L1 compensation leaves 4 ms D-pad released-limit K5 failures. A drive
response option is not demonstrated to fix those. Do not promise full RC4/v2 GO
or realtime from this design. Limit-row behavior requires a separate diagnosis;
the reported 5.7 prismatic-limit fix does not directly address this revolute case.

No SDK/SAPIEN source, binary, default, or environment was changed or built.
