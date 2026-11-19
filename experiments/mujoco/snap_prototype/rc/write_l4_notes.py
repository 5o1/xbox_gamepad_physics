"""Author the requested L4 design and unfiled Feature-Request draft.

This writes documentation only. It neither edits the fork nor contacts GitHub.
"""
import argparse
import hashlib
import json
from pathlib import Path

DESIGN = r'''# L4 design: opt-in predictive scalar joint limits

Status: design only; no core implementation, build, precision test or upstream
submission has occurred. Numerical predictions below are hypotheses until a
future approved fork experiment. The fork is ours: discuss the feature in an
upstream issue first, implement/test in our fork after owner authorization, and
propose upstream only after maintainer feedback. No default change is proposed.

## Problem and experimental evidence

RC3 is an availability problem before it is a stiffness problem. The current
scalar limit path instantiates a row only when the start-state distance is less
than margin. A native row cannot oppose motion in a step in which it is absent.
The minimal impact fixture has q=.9, range [0,1], v=200/s: at h=.001 it ends at
1.1 with zero rows/impulse; at h=.004 it ends at 1.7. A hard solref changes only
subsequent steps. The real snap fixture also crosses from nearly zero velocity:
A C1 at 1 ms starts at .450398T with v=.000522857 m/s, so q+h*v=.450826T, yet
ends at 1.07550T. A start-velocity-only test would miss that crossing.

M1–M3 found no passing L1 configuration in the bounded search; the best tested
0.125 ms physics setting still reached 16.3502%T. The L3 callback adds a stop
force found through repeated complete forward solves. The M5 results and cost
projection in M_REPORT.md quantify why a native coupled solution is desirable.
This feature is independent of the snap relay: ordinary force/actuator-driven
prismatic and hinge stops need the same crossing-step availability.

## Proposed XML and C/Python surface

Proposed names, subject to maintainer review:

```xml
<option integrator="discrete" solver="Newton">
  <flag predictivelimit="enable"/>
</option>
```

Add an enable bit `mjENBL_PREDICTIVELIMIT` (allocate the next free bit rather
than hard-coding a collision with future flags), flag keyword/schema entry,
`mjNENABLE` update, option default disabled, serialization/XML round-trip and
Python enum binding. C/Python users set the bit in `opt.enableflags` before
stepping. There is no per-step model mutation and no new persistent state. A
shared model with multiple mjData works because each data constructs its own
rows. This global opt-in affects all **limited scalar slide/hinge joints**;
ball/free joints and tendons retain existing handling. Keep global limit-disable
precedence, sleeping filters, island behavior and existing joint enable rules.

Version one supports discrete + Newton/CG. Loading or stepping with the flag
and Euler/RK4/implicit/implicitfast or PGS should produce an explicit unsupported
combination error, including when options are changed after load. MJX/Warp or
other backends without the feature must reject the bit rather than silently
ignore it. No claim of their implementation is made.

## Activation and reference rule

Use the conservative, general-purpose baseline: when enabled, instantiate **both
finite sides of every limited scalar joint**, regardless of step-start distance.
Continue to pass the real signed distance and original margin to the row:

- lower: g=q-L-margin, J=+1;
- upper: g=U-q-margin, J=-1;
- each multiplier remains unilateral (lambda >= 0).

Synchronize the count-only, sparse and dense instantiation paths and row-capacity
accounting. Do not replace `efc_pos` with a predicted position, move the range,
expand margin or project the integrated q/v. Row existence is separated from
physical violation; the solver can assign zero force to a harmless row.

This intentionally avoids a speculative distance cutoff based on old v. Both
rows exist before current actuator/external/contact acceleration is solved.
The discrete row is evaluated with the end-state transport g+h*Jv and its
implicit factor. Its response participates in the same solve as the smooth
forces and contacts, so acceleration-driven crossing can engage the row even
when v at the step start is zero. Unlike a smooth-only predicted window, it
also cannot miss a crossing caused by a coupled contact impulse. A later
performance optimization may cull rows only with a demonstrably conservative
bound on the **current** coupled end velocity; that optimization is not needed
for the first implementation. A window based only on q+h*v is unacceptable.

For one row define kappa=h^2*K*I and beta=h*B. Research c derives that the
near-rigid discrete row approaches g+h*Jv_end >= 0 when kappa >> 1+beta. The
finite response may stop early by an amount of order (beta/kappa)*h*|v_end|;
this is approximate predictive compliance, not exact hard projection. At
solref=(1e-6,5), h=1 ms, beta/kappa is about .05; with damping ratio 1 it is
about .002. These describe the scale multiplying step motion, not an automatic
5%/0.2% travel error. Existing soft solref=.02 remains soft: the flag alone does
not promise <=1%T under arbitrary forces. The future acceptance experiment must
measure both penetration and premature stopping, especially their K1/K3/K6
consequences. An always-present far row can brake early if configured soft or
heavily damped; document that effect rather than conceal it by parameter changes.

## solref, impedance, refsafe and margin

Retain original `efc_margin` and distance. Upper effective stop is U-margin;
lower is L+margin. Enlarging range to [-margin,T+margin] restores [0,T] but is
not necessary to create rows with this feature. The activation envelope is now
independent of that reference. Nonzero and overlapping margins need tests;
overlapping references can intentionally generate opposing compliant forces.

Keep native positive and direct-negative solref formats, impedance clamping,
R regularization and discrete implicit row factors. Positive residuals must
remain meaningful to the reference and impedance calculations; do not zero
positive gaps before solving. Constant d0=dwidth=.9999 removes width variation
but retains compliance. Low impedance can still permit substantial penetration.
No new physical parameter or hidden stiffness/damping is introduced.

Refsafety remains enabled/disabled as selected by the caller. In the pinned
fork, discrete positive-solref refsafe changes unresolved rows to its resolved
response; disabling it permits a near-rigid limit at small time constant.
Direct-negative parameters follow their existing path. Test these separately:
row availability and compliant response are distinct controls. No implicit
switch to refsafe-off and no exception to native impedance ceilings is proposed.

## Integrator behavior

| Integrator | Version-one behavior | Reason / future work |
| --- | --- | --- |
| discrete + Newton/CG | Supported opt-in after tests | End-state reference and effective metric include current force/actuator derivatives. |
| discrete + PGS | Reject | Do not promise equivalent coupled metric/actuator behavior; separately design and validate before enabling. |
| Euler | Reject | Reference uses start-position residual; merely adding an early row does not yield the discrete endpoint inequality. |
| implicit / implicitfast | Reject | Velocity implicitness does not supply the same position-implicit constraint reference. |
| RK4 | Reject | Stage-dependent rows and weighted impulses require a different definition; no claim that stage rebuilding gives a hard stop. |

A future non-discrete formulation may derive an integrator-specific reference
from an endpoint inequality, similar to MuJoCo speculative-contact synthetic
distances. It must include current acceleration and coupled impulses, not only
pre-step velocity, and prove passivity/force units. Do not reuse the discrete
formula blindly. Existing behavior is unchanged for all integrators when off.

## Sensors, forces, derivatives and state

The current pinned sensor implementation stops at the first matching joint-limit
row. With both sides instantiated, that would mask an active upper row behind
an inactive lower row. Row presence must no longer be mistaken for active force.
Proposed opt-in sensor policy (requires maintainer agreement and tests):

- `jointlimitfrc`: sum the nonnegative multiplier magnitudes of all limit rows
  for that joint. This retains its usual single-active-side force magnitude and
  exposes both sides if overlapping margins load both. It is not a signed net
  torque; signed generalized reaction remains sum(J^T*lambda), available from
  the row readback. Preserve the old first-row behavior when the option is off.
- `jointlimitpos`/`jointlimitvel`: choose the nearer physical reference residual
  (minimum g, lower side on ties), using that row's distance/velocity. Positive
  gap values can now exist before force is needed. Document this opt-in change;
  do not read the first instantiated row unconditionally.
- `qfrc_constraint` includes predictive stop reaction in the crossing step,
  rather than a later explicit qfrc_applied correction. Force/torque sensors,
  jointactuatorfrc, inverse dynamics and joint-limit sensor timing need explicit
  checks. The affine relay still lives in actuator force, not passive-spring
  force or built-in spring energy; frozen K6 uses analytic branch potential.

Rows increase nefc/nl even while their forces are zero. Update arena estimates,
solver diagnostics, sparse patterns/islands, warm starts and constraint-state
reporting accordingly. Deterministic side order must be retained. There is no
new serialized relay/predictor history. Restore integration state and recompute
forward consistently. Derivatives across active-force transitions remain
nonsmooth as with existing unilateral constraints; test finite differences away
from transitions and document the boundary. No new simulator energy channel is
invented: limit work and integration error remain observable in the K6 budget.

## Required implementation, documentation and acceptance tests (not executed)

No tests below have been run because no L4 code is authorized or implemented.
Future fork work must use the upstream test fixture precision helpers and run
**both double and mjUSESINGLE**, plus sanitizer/configuration coverage where
appropriate. Do not claim exact 1e-10 tolerances in single precision.

1. Default-off regression: same rows, sensors, trajectories and serialized
   options as the baseline; old MJCF loads unchanged. Opt-in XML/API round-trip,
   enabling/disabling between steps, unsupported solver/integrator validation,
   sleeping, limit-disable, ball/free and tendon unaffected.
2. Standalone slide and hinge impact, lower/upper sides, 1/4 ms and h-refinement:
   first crossing has a row and nonzero reaction under hard response; bounded
   penetration and stop-short measured. Begin at exact limit, just inside,
   outside, stationary, approaching and moving away. Static load and release
   must not leave attraction, artificial restitution or persistent braking.
3. Acceleration-only reproduction: q below stop, v=0, large point force or
   native affine actuator causes the unconstrained endpoint to cross. A
   q+h*v-only control must demonstrably fail while the new solve responds.
   Add a contact impulse/coupled joint that changes the crossing during solve.
4. solref positive/direct, refsafe on/off, impedance .9/.9999 and variable width,
   margins zero/nonzero, expanded range, narrow ranges and opposing loaded
   sides. Test no false force far from stops and do not hide compliant failures.
5. Count-only/dense/sparse agreement, Newton/CG, warm starts, multiple mjData
   with one immutable model, islands/sleep and reset/state restore. Measure
   rows, iterations, memory and cost on scalar fixtures and full built assets.
6. Sensor tests for a solely active upper row, solely active lower row, no
   reaction, and both loaded rows. Assert projected generalized reaction,
   magnitude sensor, pos/vel selection and crossing-step timing; include
   postconstraint force/torque reads and inverse dynamics where supported.
7. Registered v2 full-matrix comparison using the M4 affine relay; no changes
   to armature, damping, physical inertia, load clocks or thresholds. Compare
   L4 with main and L3 in overtravel, rebounds, K1–K6, energy, snap time and cost.
8. Scale tests across meters/radians, inertia and force scales; include the tiny
   generalized residual floor found in M4 so a tolerance artifact cannot be
   confused with loss of implicit stiffness. Use MjTol/MjNear and calibrate
   precision tolerances rather than silently broadening physical criteria.

Document XML/API flag defaults and supported combinations, compliant rather
than exact hard-stop semantics, margin/reference independence, sensor changes,
row-count/cost tradeoffs, release notes/changelog and reproducible examples.
Add no speculative distance constants with hidden physical scale. Keep the PR
small and self-contained. CLA/maintainer review and precision tests precede an
upstream PR; the upstream Feature Request precedes approved fork implementation.

## Comparison with existing approaches

| Engine | Mechanism / relevance | Boundary of comparison |
| --- | --- | --- |
| PhysX 5.6.1 articulation | Uses current iterative velocity plus accumulated position delta to anticipate a crossing; accumulates unilateral limit impulses. | Similar coupled-step goal; not evidence that MuJoCo should copy PhysX's clamp, CFM or solver. No PhysX run in M6. |
| Box2D | Its velocity inequality includes positive gap divided by h; lower and upper constraints remain available while solver velocities change. | Supports the conservative two-row design; Box2D separates position correction and is not MuJoCo's compliant dynamics. |
| Drake SAP | Research c's pinned source uses a window based on max(start velocity, free velocity), including applied-force effects. | More acceleration-aware than old-v-only activation; finite window is not adopted before a conservative bound is proven for coupled impulses. SAP compliance/relaxation differs. |

This is a general scalar-stop proposal, not a special snap-relay core feature.
The M4 affine actuator already expresses the stateful branch without core work.
A passive plugin adds forces but has no documented custom native limit-row API;
M5 measures the costly official-callback alternative rather than ignoring it.

## Primary-source and research handles

- Research c/d/e are the reviewer-provided read-only reports; source claims were
  checked against the pinned fork `ac1bfe32700667d98b0eea412900beef5d98cbc2`.
  The local source checkout HEAD differs; do not mix its line numbers with that
  release. Binary/source reproducible-build identity is not independently attested.
- [Pinned activation, reference and impedance source](https://github.com/5o1/mujoco/blob/ac1bfe32700667d98b0eea412900beef5d98cbc2/src/engine/engine_core_constraint.c)
- [Pinned effective metric](https://github.com/5o1/mujoco/blob/ac1bfe32700667d98b0eea412900beef5d98cbc2/src/engine/engine_metric.c)
- [MuJoCo contribution requirements](https://github.com/google-deepmind/mujoco/blob/main/CONTRIBUTING.md)
- [PhysX articulation limit source](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/lowleveldynamics/shared/DyCpuGpuArticulation.h)
- [Box2D predictive limits](https://box2d.org/posts/2020/04/predictive-joint-limits/)
- [Drake SAP activation](https://github.com/RobotLocomotion/drake/blob/407526d3e2bd3bacfbbddb8932827711aa6f4fc2/multibody/plant/sap_driver.cc#L297-L376)
'''

ISSUE = r'''# Feature request: opt-in predictive scalar joint-limit rows

DRAFT ONLY. Not filed. Uses the required headings in MuJoCo's
`.github/ISSUE_TEMPLATE/Feature-Request.yaml`: The feature, motivation and pitch;
Alternatives; Additional context. This is an enhancement request rather than a
claim that existing compliant limits violate the documented API.

## The feature, motivation and pitch

I work on simulated small controls and general actuator-driven scalar joints.
Could MuJoCo offer opt-in scalar slide/hinge limit rows that participate in the
step that crosses the stop, while preserving all current defaults?

A limit row currently appears only after the start-state coordinate enters its
margin. If a light body crosses the stop in one step, strengthening solref and
solimp cannot affect that absent row. A standalone impact with no spring, relay,
contact or actuator reproduces this: range [0,1], q=.9, v=200/s, h=.001 gives
q_next=1.1 and zero limit rows/impulse. The next step has a row. A near-rigid
response then returns toward the stop and can rebound. With h=.004 the first
step ends at 1.7 with zero limit rows/impulse.

Expected opt-in behavior: the lower/upper unilateral limit rows are available
in that first crossing step and oppose the motion in the same native coupled
solve. Near-rigid parameters should bound the first excursion, with explicit
compliance/stop-short semantics. Current behavior and defaults remain unchanged
when disabled. No mandatory clamp, button-specific mechanics or mass/damping
scaling is requested.

For discrete, the row's end-of-step reference suggests a small general solution:
conservatively instantiate both scalar sides, retain the actual geometric
residual and margin, and let the native unilateral solve determine reaction.
A test using only q+h*v is inadequate: our A snap starts at .450398T and old-v
prediction .450826T, but its unconstrained endpoint is 1.07550T because the
current step accelerates it. Both-row availability also avoids missing a coupled
contact-driven crossing. Numerical performance, stop-short effects, refsafe and
sensor semantics need maintainer feedback and tests before any core change.
The option name/surface and unsupported integrators remain proposals.

This is our own MuJoCo fork. No L4 change has been implemented. The intended
sequence is this upstream design issue, owner-approved implementation/testing
in our fork, then an upstream proposal guided by maintainers. We are not asking
maintainers to accept an untested patch or treating a fork-only run as an
independently verified stock-release regression.

## Alternatives

- Existing solref/solimp: affect a row only once it exists. Positive and direct
  negative-form hard responses leave the first missing-row crossing.
- Margin: moves activation and spring reference together. Expanding range to
  compensate restores the original activation boundary. Our tap plateaus were
  approximately .700T for margin=.3T and 1.000T with the matching range offset.
- Smaller timesteps: valid but expensive; our bounded 0.5/.25/.125 ms scan with
  held 1/4 ms commands still reached 16.3502%T in its best complete setting.
  This is not a proof that arbitrarily small steps cannot solve the fixture.
- Other integrators: tested only diagnostically under our hard response; they
  became unstable. This is not a claim about every configuration of them.
- Public mjcb_control: our L3 scratch-data forward predictor finds an explicit
  applied stop force through repeated native solves. See the completed M5
  report for full-matrix scores and real-model cost projection. It is a working
  prototype route to compare with, not a native many-DOF limit-row extension.
- Stateful spring plugin/model changes: the snap relay itself is now a native
  affine actuator with z in ctrl, retaining discrete implicit stiffness. No new
  stateful passive-spring feature is needed. Plugins have no documented custom
  joint-limit-row insertion interface for this problem.

## Additional context

### Setup and provenance

__SETUP__

The pinned release-source handle is
`ac1bfe32700667d98b0eea412900beef5d98cbc2` (tag
`v3.16.0-concon.sdf3689.2`). The local read-only clone HEAD is different;
release code was read through git show. A reproducible binary-to-source build
identity has not been independently attested. Only the supplied existing
MuJoCo environment was executed; do not claim reproduction on latest stock
upstream, other operating systems or single precision. Before filing, refresh
the issue/discussion search, check a current supported upstream release without
installing into the shared environment, and include that result or clearly
retain this limitation. No unchecked template attestation is marked complete.

### Complete minimal reproduction

Save as `minimal_impact.py` (the experiment script, not a link to private assets):

```python
__REPRO__
```

Run:

```bash
python minimal_impact.py --hard
python minimal_impact.py --hard --dt .004
```

`--integrator discrete` is the default. An Euler option is supplied as a
portability diagnostic, not evidence of reproduction on another engine build.

Observed with --hard at 1 ms:

| Step | q_start | q_end | Limit rows | Limit impulse |
| --- | --- | --- | --- | --- |
| 0 | .9 | 1.1 | 0 | 0 |
| 1 | 1.1 | 1.0047984564767467 | 1 | 295.2015435230094 |
| 2 | 1.0047984564767467 | .9095969129534934 | 1 | 0 |

At 4 ms the first step is .9 -> 1.7, zero rows/impulse. Units in this generic
fixture are m, m/s and N s; the mass is 1 kg. The later rebound is observed,
not an identified material restitution coefficient.

### Design and contribution scope

See accompanying L4_DESIGN.md for option surface, conservative activation,
integrator restrictions, impedance/margin/refsafe behavior, sensors (the current
first-row sensor lookup needs attention with both rows present), default-off
regression, double/mjUSESINGLE tests and CPU cost. No implementation/tests of
L4 have run. CLA status and maintainer agreement must be resolved before an
upstream PR; neither is asserted here.

Primary sources: [Feature-Request template](https://github.com/google-deepmind/mujoco/blob/main/.github/ISSUE_TEMPLATE/Feature-Request.yaml),
[contribution guide](https://github.com/google-deepmind/mujoco/blob/main/CONTRIBUTING.md),
[pinned limit activation/reference](https://github.com/5o1/mujoco/blob/ac1bfe32700667d98b0eea412900beef5d98cbc2/src/engine/engine_core_constraint.c).
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco'))
    args = ap.parse_args()
    manifest = json.loads((args.output/'m5/manifest.json').read_text())
    library = json.loads((args.output/'verification.json').read_text())['shared_library_sha256']
    setup = '\n'.join('- '+k+': `'+str(manifest[k])+'`' for k in ('mujoco','distribution_version','python','platform','machine'))
    setup += '\n- Shared-library SHA256: `'+json.dumps(library,sort_keys=True)+'`'
    repro = Path(__file__).with_name('minimal_impact.py').read_text().rstrip()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'L4_DESIGN.md').write_text(DESIGN)
    (args.output/'ISSUE_DRAFT.md').write_text(ISSUE.replace('__SETUP__',setup).replace('__REPRO__',repro))
    print('Wrote L4_DESIGN.md and ISSUE_DRAFT.md; no engine changes or filing')


if __name__ == '__main__':
    main()
