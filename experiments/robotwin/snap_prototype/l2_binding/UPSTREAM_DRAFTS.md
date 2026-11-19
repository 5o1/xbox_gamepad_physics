# SAPIEN upstream drafts (not submitted)

These are two independent thin-binding proposals. Start with feature-request
issues, asking the maintainer to confirm the base before opening PRs. Prior
maintainer guidance used `dev` ([PR #274](https://github.com/haosulab/SAPIEN/pull/274)).
The present implementation is tested against a self-built 3.0.3 / PhysX 5.6.1
port, not an official SAPIEN wheel or the upstream migration branch. Attach the
actual `sapien info --all` output and installed-wheel test results from the B2
evidence directory when submitting. On the delivery host, `sapien info --all`
exits 139 for both this wheel and the unchanged a3 control; preserve those failed
diagnostics and use the basic version/package outputs rather than implying a
successful device-summary report.

## Proposal 1: expose the creation-time TGS external-force option

Issue title: Expose PhysX's creation-time external-forces-every-TGS-iteration flag

A small fixed-base articulation driven by an implicit force drive settles to an
incorrect frame-end equilibrium under constant external joint force with the
legacy TGS force timing. PhysX already provides
`PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`; SAPIEN currently does
not expose it. Can we add an opt-in
`PhysxSceneConfig.enable_external_forces_every_iteration` (default False), plus
readback from the created scene? Which base should this use: the ongoing PhysX
migration branch or `dev` after that migration lands?

Version availability matters: upstream's PhysX 5.3.1 lacks this flag; it is
available starting with PhysX 5.4. This patch targets 5.6.1 and cannot be applied
to 5.3.1 without a version policy agreed by maintainers. In contrast, proposal 2
can use the 5.3.1 API already.

Minimal reproduction, CPU pipeline, Linux x86_64, CPython 3.10:

```python
from sapien import physx
physx.set_scene_config(enable_tgs=True, enable_external_forces_every_iteration=True)
system = physx.PhysxCpuSystem()
assert system.get_enable_external_forces_every_iteration()
physx.set_scene_config(enable_tgs=False, enable_external_forces_every_iteration=True)
# ValueError before scene creation, rather than dereferencing a rejected scene.
physx.PhysxCpuSystem()
```

For the mechanical reproduction, attach `tests/rc1_smoke.py`, its copied fixture,
the shared protocol and minimal URDF inertial input. It holds branch H fixed for
2 s at dt=1 ms, TGS 10/1, qf=0.6 Fp, and compares frame-end q with q* + F/k over
the final 0.25 s. B2_REPORT.md records the actual off/on measurements and hashes.
Measured on both build and delivery hosts: flag off error 12.81309873% T,
flag on error 0.0000061657% T; q/T changes from 0.0647263983 to 0.1928570812
against expected 0.1928571429. This isolates force timing without armature,
extra damping, or mass scaling.

PR title: Expose opt-in external forces on every TGS position iteration

PR description draft: Add a default-False scene configuration field and apply
its PhysX flag before `createScene` in both CPU and GPU constructors. Reject
PGS plus this option before scene creation. Append the kwargs argument to retain
existing positional call behavior; append the pickle field and accept old
7-element states as False. Expose a readback method using `PxScene::getFlags()`
and update `physx.pyi`. No solver implementation or default changes.

Validation to include in `unittest/test_physx/`: defaults, kwargs and config-object
overloads, new pickle roundtrip, old 7-element state, actual created-scene flag,
PGS rejection without a crash, and the one-DOF equilibrium comparison. The B2
build compiles both CPU/GPU constructors; execution covers CPU and GPU invalid
configuration rejection only. Do not imply GPU dynamics validation.

Risks to state explicitly: the option is immutable after scene creation and only
supports TGS. Free-fall displacement depends on position iteration count. Incoming
joint-force reporting has known risks: [PhysX issue #607](https://github.com/NVIDIA-Omniverse/PhysX/issues/607)
reports phantom forces under applied joint efforts with this option; B2 does not
validate incoming joint-force sensing. GPU sleep/removal behavior also has
[issue #553](https://github.com/NVIDIA-Omniverse/PhysX/issues/553). Keep opt-in.

Primary API source: [PxSceneDesc.h, PhysX 5.6.1](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/include/PxSceneDesc.h).

## Proposal 2: expose and preserve articulation-link CFM scale

Issue title: Expose PxArticulationLink CFM scale and preserve it across link rebuilds

PhysX already offers `setCfmScale/getCfmScale`, including in PhysX 5.3.1. Would a
small PR targeting `dev` be welcome? Proposed Python API:

```python
from sapien import physx
root = physx.PhysxArticulationLinkComponent()
child = physx.PhysxArticulationLinkComponent(root)
assert abs(child.cfm_scale - 0.025) < 1e-7
child.cfm_scale = 0.0
assert child.get_cfm_scale() == 0.0
child.set_cfm_scale(0.125)
other = physx.PhysxArticulationLinkComponent()
child.set_parent(other)
assert child.cfm_scale == 0.125
cloned = other.articulation.clone_links()
```

CFM scale is dimensionless. Preserve PhysX's 0.025 default. Validate finite values
in [0, 1] in SAPIEN, since the release SDK omits checked-build range validation.
Reject setters while simulation is pending. Preserve values for every moved
subtree link in `setParent`'s `LinkProperties` cache and for every cloned link in
`cloneArticulation`. No tuning, default change, or claim that CFM=0 fixes all
limit/contact issues.

PR title: Bind articulation-link CFM scale with validation and rebuild preservation

PR description draft: Add the `cfm_scale` property and explicit get/set methods,
forwarding to the existing PhysX link API. Validate the input and forbid updates
during simulation. Cache and restore the value across re-parenting and copy it
when cloning. Update `physx.pyi`; add range/NaN/Inf, endpoint, detach/re-parent,
subtree-preservation and clone tests under `unittest/test_physx/`.

The CPU step uses a pending-step flag shared with the existing GPU async path so
the setter can reject in-flight updates. This is internal state only, without an
additional Python API. Public setters remain available between CPU steps and
outside the GPU step_start/step_finish interval. Actual GPU update effectiveness
is not established by B2: see [PhysX #551](https://github.com/NVIDIA-Omniverse/PhysX/issues/551)
and [PR #552](https://github.com/NVIDIA-Omniverse/PhysX/pull/552), and the GPU CFM
update limitation noted in later PhysX changelogs. CFM affects conditioning of
contacts/constraints; a zero value should not be marketed as universally safer.

Primary API source: [PxArticulationLink.h, PhysX 5.6.1](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/include/PxArticulationLink.h).

For upstream submission, regenerate stubs using the selected branch's stubgen
workflow and keep each PR focused. The local patch updates only the relevant
`physx.pyi` declarations to avoid unrelated generator churn. No PhysX PR is
needed: both capabilities already exist in its API.
