# Scope

This independent repository owns Xbox gamepad physical assets and validation.
Do not modify sibling game RL, VLA, or original asset directories as an implicit
part of work here. No hardware IO or physical robot commands.
The software-only Linux uinput virtual system gamepad output (`vdev/`) is in scope; it never reads, grabs or relays to physical devices, only logs force feedback, and host permission changes need the owner.

The user-selected visual reference is the Boiler Room Cycles frame recorded
in `assets/xbox_one_s/approved_render.json`. The v0.6.0 delivery includes native RoboTwin/SAPIEN and MuJoCo assets, plus
an Isaac Lab preview. The robotwin extra pins SAPIEN
`3.1.0.dev0+concon.physx5.11.a6` on CPython 3.11/3.12, Linux x86_64.
RoboTwin selects articulation solver iterations by scene timestep (1 ms 10/1,
4 ms 64/16), with explicit overrides and pad.solver_policy readback.
a6 supports CUDA physics and batched snap relay. Create native mimic before
scene insertion with per-iteration external forces enabled. The opt-in a6
cap-letter renderer is documented in docs/robotwin_cap_letters.md.
Keep preview and known contact/limit failures explicit.
The mujoco extra pins official MuJoCo 3.17.0 PyPI wheels by SHA-256 for
Python 3.10/3.11 on Linux x86_64. The 2026-12-02 owner decision retires
the 3.16.0+concon.sdf3689.2 fork adopted on 2026-10-19. Upstream merged
the mesh SDF sign fix (PR #3689) on 2026-10-21 and shipped it in 3.17.0.
Runtime and doctor require 3.17.0.
The Isaac preview requires external Python 3.12, Isaac Sim 6.2.0, Isaac Lab
3.0.0, compatible PyTorch and NVIDIA Linux driver 595.58.03 or newer.
Run USD authoring after AppLauncher. Preserve the historical MuJoCo resource tree; use the
new backend builder for current outputs. Reuse the source geometry, 2K textures and material evidence;
the reference image does not require running Cycles for interactive display.
Use each target platform's native renderer and let the user confirm the result.
Keep visual/kinematic inspection separate from contact-physics readiness.

Research primary documentation before making new design choices. Every adopted
physical parameter needs traceable evidence with units, source applicability,
derivation, and uncertainty. Validate at subsystem boundaries in proportion to
risk; do not create a separate harness for every field or for an unimplemented
future schema. Keep unsupported values null with an explanation; never silently
fill them with simulator defaults.
Distinguish geometry previews from dynamics/contact validation and RL results.

Distribute only Xbox One S model assets. Other controller models remain archived
on the GPU node. Preserve historical reports and provenance records in this repo.

Geometry identity is a prerequisite, not a deferred warning. The archived Casper
Xbox mesh was rejected only as a 1708 match. It remains an archived Xbox Series
X|S / 1914 appearance candidate, inferred from rendered features, not a verified
mechanical replica. Do not register 1708 mechanics to it. Its archive retains the intact
44-part original for 1914; do not reuse the 1708-width/Share-removed derivative
as a validated 1914 asset. Preserve both for provenance.
For every proposed replacement, download the actual file, render its front view,
and present it to the user for confirmation before adoption. Website promotional
images, filenames, width scaling and software tests do not establish identity.
Do not substitute unrelated viewer features for resolving a failed geometry gate.

Keep large meshes, datasets, weights and intermediates on the GPU node. Respect
upstream licenses and keep source files unchanged. Downloads must follow the
user's real-IP direct-first networking requirement, with port FALLBACK_PROXY_PORT proxy only
as fallback after verified direct failure.

Keep self-test harnesses, evidence audits, and assertions about validation status in `tests/`.
Build and runtime paths should load data and report missing or invalid inputs, not gate use on status booleans.
Unknown physical values remain null with their reasons.

Keep downstream user examples in `examples/`. Put frozen-suite execution and scoring
in `tests/acceptance/<backend>/`, and one-off diagnostics, probes, benchmarks, and
review renders in checkout-only `experiments/<backend>/`. Do not duplicate shared tools.
