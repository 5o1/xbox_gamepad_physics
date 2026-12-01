# Xbox One S Gamepad Physics

Xbox One S physical gamepad assets for RoboTwin/SAPIEN and MuJoCo, with an
Isaac Lab preview, 20 active joints,
21 game input channels plus a separate Pair event, and a 32-dimensional canonical
state. The `full_controls` profile uses SDF collision meshes by default; CoACD
is available as an explicit option.

## Demo

Keyboard and mouse teleoperation of a floating gripper interacting with the
Xbox One S gamepad (v0.3.0, SDF + SAPIEN 3.0.3). Full Release video:
[`xbox_teleop_demo_v0.3.0.mp4`](https://github.com/5o1/xbox_gamepad_physics/releases/download/v0.3.0/xbox_teleop_demo_v0.3.0.mp4).

https://github.com/user-attachments/assets/437b2daa-8db3-4d99-9adf-82efef8c7dae

## Features

- Textured Xbox One S model with 2K PBR textures and articulated controls.
- Load into an existing RoboTwin task or SAPIEN scene with a caller-selected pose.
- Read signals and set joint positions or drive targets by name.
- Fix or release the root at runtime with CPU PhysX.
- Packaged examples, browser viewer, signal overlay, and local teleoperation.
- Offline resource import and local generation from approved inputs.
- Threshold-force stick presses, shell-fixed click motion, and 1.22 mm ABXY travel.

## Requirements

Targets are Linux x86_64. RoboTwin uses Python 3.10, glibc 2.35 or newer,
the [RoboTwin fork](https://github.com/5o1/RoboTwin), and the supplied
`3.0.3+concon.physx5.6.1.a5` SAPIEN build, which the `robotwin` extra installs.
Its wheel, source bundle and patches are attached to the
[engine release](https://github.com/5o1/SAPIEN/releases/tag/3.0.3-concon.physx5.6.1.a5) of the 5o1/SAPIEN fork (branch `concon/3.0.3-physx5.6.1`);
a4 and a3 builds remain supported. v0.4.3 and earlier used a3. CPU physics works without a CUDA
toolkit; rendering needs a compatible graphics driver. Stick-click preload is
currently supported by CPU physics, with GPU rendering available.
MuJoCo supports Python 3.10/3.11 with the fork wheel below; rendering requires
a working graphics driver. The Isaac preview requires the external Python 3.11,
Lab 2.3.2 / Sim 5.1 stack and compatible torch. Optional tools depend on the entry point:

| Feature | Additional requirements |
| --- | --- |
| Teleoperation | FFmpeg with working `h264_nvenc`, NVIDIA drivers/Vulkan, and a browser supporting H.264 WebCodecs and Pointer Lock; your own RoboTwin aloha-agilex gripper assets |
| Cycles viewer | Blender 4.5, supplied with `--blender` |
| Checkout npm entry points and JavaScript tests | Node 22 |

Node and Blender are not required for packaged local teleoperation. Python
extras install Python dependencies; external tools and RoboTwin assets must be
provided separately.

## Backend and rendering support

| Backend | Version | Raster | Ray tracing | Status⁶ |
| --- | --- | --- | --- | --- |
| SAPIEN | 3.0.3 port / PhysX 5.6.1 | Yes¹ | Optional² | Ready; timestep-selected iterations⁷ |
| Blender | 4.5.9 | — | Cycles³ | Reference |
| MuJoCo | 3.16.0 | Yes⁴ | — | Ready |
| Isaac Sim | 5.1 | — | Yes⁵ | Preview |

¹ SAPIEN raster uses the frozen `visual_meshbase` face groups for ABXY lettering. Use `load_into_scene`; direct mesh/URDF imports bypass materials and SDF setup. SDF is the default; provide a static box, not `add_ground`, as support.

² SAPIEN ray tracing is optional. Firefly noise and faint ABXY lettering are known issues; OIDN helps noise but does not resolve the lettering limitation. Opting into review rendering changes global shader settings.

³ Cycles is the approved Boiler Room appearance reference, not an interactive runtime requirement.

⁴ MuJoCo uses the owner-maintained `3.16.0+concon.sdf3689.2` fork wheels from its Release, selected by `[mujoco]`. They fix 3.16.0 mesh SDF sign errors using upstream PR #3689 (merged on 2026-10-21); this release retains the tested fork. SDF is the default; CoACD is an explicit comparison. The classic-renderer appearance was approved on 2026-10-21. A strict continuous 23° bound is not established; the historical first-peak overrun remains documented. Archived acceptance cost was 10.45 ms per 4 ms simulation step, not a real-time guarantee for this release.

⁵ Isaac is a preview with external Python 3.11, Isaac Lab 2.3.2, Isaac Sim 5.1 and compatible torch prerequisites; its extra does not install them. Start AppLauncher before building USD or importing pxr. SDF 0.5 mm is the default. Real-time RTX (`RaytracedLighting`) makes ABXY blurrier; use path tracing for high-quality images. With GPU PhysX in the 4 ms production scene, a stick can stop about 6.8 mrad short of the native cone, read 0.976–0.981 at full tilt, and report 4–8 rad/s while stationary. The frozen probe pushes up to 16 N along the press axis while trying to reach 0.98. With the v2 probe, `right_x_neg` and `right_x_pos` reproducibly diverged and produced NaNs after reaching that force limit. The precise solver operation that initiates the divergence remains unknown. Use a 1 ms physics timestep for the Isaac preview. Both frozen probe suites passed 26/26 at 1 ms with finite traces. Instantiate the returned asset configuration's `class_type` so click preload is initialized automatically; see the Isaac guide.

⁶ Ready describes supported loading and reviewed appearance; Preview retains the documented limitations. Neither rendering support nor the press scores below establish hardware calibration or complete contact qualification. SAPIEN and Cycles images were rendered on 2026-10-16; MuJoCo and Isaac images were rendered by the released backends and reviewed on 2026-10-21.

### Historical contact acceptance (26 frozen presses)

| Backend | Passed⁷ |
| --- | --- |
| SAPIEN | 23/26 at 4 ms; 25/26 at 1 ms |
| MuJoCo | 25/26 |
| Isaac | 23/26 |

⁷ At 4 ms, SDF results with the frozen rules: SAPIEN fails Pair/L3/R3; MuJoCo fails Pair; Isaac fails Guide/Pair/R3. The RoboTwin full-controls profile selects articulation solver iterations from the scene timestep: 10/1 at 1 ms and 64/16 at 4 ms (ceiling selection between verified points). At 1 ms, the resampled suite passes 25/26 with Pair still failing. See the [timestep policy and repeatable acceptance entry](docs/robotwin_backend.md#按物理步长选择迭代2026-11-10). These are simulation observations, not hardware calibration or qualification for arbitrary loads. See [the current plan and known issues](docs/plan.md), [MuJoCo usage](docs/mujoco_backend.md) and [Isaac preview usage](docs/isaac_backend.md).

<table>
<tr>
<td><a href="docs/media/backends/a_sapien_raster_full.webp"><img src="docs/media/backends/a_sapien_raster_full.webp" width="320" alt="SAPIEN raster full view"></a><br>SAPIEN · raster<br>Full · 2026-10-16</td>
<td><a href="docs/media/backends/a_sapien_raster_abxy.webp"><img src="docs/media/backends/a_sapien_raster_abxy.webp" width="320" alt="SAPIEN raster ABXY close-up"></a><br>SAPIEN · raster<br>ABXY · 2026-10-16</td>
</tr>
<tr>
<td><a href="docs/media/backends/b_sapien_rt_full.webp"><img src="docs/media/backends/b_sapien_rt_full.webp" width="320" alt="SAPIEN ray tracing full view"></a><br>SAPIEN · ray tracing (OIDN)<br>Full · 2026-10-16</td>
<td><a href="docs/media/backends/b_sapien_rt_abxy.webp"><img src="docs/media/backends/b_sapien_rt_abxy.webp" width="320" alt="SAPIEN ray tracing ABXY close-up"></a><br>SAPIEN · ray tracing (OIDN)<br>ABXY · 2026-10-16</td>
</tr>
<tr>
<td><a href="docs/media/backends/c_cycles_full.webp"><img src="docs/media/backends/c_cycles_full.webp" width="320" alt="Cycles reference full view"></a><br>Blender · Cycles<br>Full · 2026-10-16</td>
<td><a href="docs/media/backends/c_cycles_abxy.webp"><img src="docs/media/backends/c_cycles_abxy.webp" width="320" alt="Cycles reference ABXY close-up"></a><br>Blender · Cycles<br>ABXY · 2026-10-16</td>
</tr>
<tr>
<td><a href="docs/media/backends/e_mujoco_m2_full.webp"><img src="docs/media/backends/e_mujoco_m2_full.webp" width="320" alt="Approved MuJoCo classic full view"></a><br>MuJoCo · classic<br>Full · review 2026-10-21</td>
<td><a href="docs/media/backends/e_mujoco_m2_abxy.webp"><img src="docs/media/backends/e_mujoco_m2_abxy.webp" width="320" alt="Approved MuJoCo classic ABXY close-up"></a><br>MuJoCo · classic<br>ABXY · review 2026-10-21</td>
</tr>
<tr>
<td><a href="docs/media/backends/f_isaac_pathtracing_full.webp"><img src="docs/media/backends/f_isaac_pathtracing_full.webp" width="320" alt="Isaac preview path tracing full view"></a><br>Isaac Sim · path tracing<br>Full · review 2026-10-21</td>
<td><a href="docs/media/backends/f_isaac_pathtracing_abxy.webp"><img src="docs/media/backends/f_isaac_pathtracing_abxy.webp" width="320" alt="Isaac preview path tracing ABXY close-up"></a><br>Isaac Sim · path tracing<br>ABXY · review 2026-10-21</td>
</tr>
</table>

## Install

Download the wheel and resource zip from the
[latest Release](https://github.com/5o1/xbox_gamepad_physics/releases/latest).
The package is distributed through Release attachments rather than PyPI.

```sh
python3.10 -m pip install "./xbox_gamepad_physics-0.5.1-py3-none-any.whl[build,robotwin]"
python3.10 -m xbox_gamepad_physics build-resources \
  --archive ./xbox_gamepad_physics-resources-0.5.1.zip \
  --resources ./gamepad_resources --offline
export XBOX_GAMEPAD_PHYSICS_RESOURCES="$PWD/gamepad_resources"
```

For MuJoCo on Linux x86_64 with Python 3.10 or 3.11, install the `mujoco`
extra (add `build` when generating resources):

```sh
python -m pip install "./xbox_gamepad_physics-0.5.1-py3-none-any.whl[mujoco]"
```

The extra selects a matching wheel directly from the owner-maintained
[fork Release v3.16.0-concon.sdf3689.2](https://github.com/5o1/mujoco/releases/tag/v3.16.0-concon.sdf3689.2),
with a pinned SHA256. It corrects MuJoCo 3.16.0 mesh SDF sign errors using
[upstream PR #3689](https://github.com/google-deepmind/mujoco/pull/3689), merged
on 2026-10-21. This release retains the tested fork. The installed distribution is
`3.16.0+concon.sdf3689.2`. Other Python/platform combinations have no fork wheel
selected by this extra. Isaac Lab, Isaac Sim and torch are external prerequisites;
the `isaac` extra does not install them.

For the Isaac preview, use your existing Python 3.11 / Lab 2.3.2 / Sim 5.1
installation and its compatible torch. Install the wheel in that environment
(or a venv inheriting it); these platform dependencies are external:

```sh
python -m pip install "./xbox_gamepad_physics-0.5.1-py3-none-any.whl[build,isaac]"
```

Start AppLauncher before the dedicated `isaac.build_usd` path. The generic
`build-resources --backend isaac` entry reports the platform prerequisite;
it does not launch Isaac automatically. Follow [Isaac preview usage](docs/isaac_backend.md)
for the common-input preparation and native build/load sequence.

Add the `example` extra for exported examples or `teleop` for teleoperation,
for example `[build,robotwin,example,teleop]`. The Release attachments are public.
For offline or restricted networks, download them first and import the zip with
`--archive` as shown above.

The resource zip is build input (source meshes and frozen snapshots), not
ready-to-load resources: run `build-resources` once to generate the URDF and
manifests. The wheel builds runtime resources in your resource directory from the approved
input zip. Basic resource generation requires neither Blender nor a CoACD run.
Loaders report missing or invalid inputs with build instructions; see
[resource import documentation](docs/importing.md) for details.

## Quick start

Add this method to your RoboTwin task, or merge its contents into your existing
`load_actors()`. Choose the root pose for your own scene; the example uses meters
and quaternion order `[qw, qx, qy, qz]`.

```python
from xbox_gamepad_physics import GamepadState, XBOX_ONE_S_CHANNELS
from xbox_gamepad_physics.robotwin import load_into_scene


def load_actors(self):
    self.gamepad = load_into_scene(
        self.scene,
        pose=[0.0, 0.0, 0.8, 1.0, 0.0, 0.0, 0.0],
        fixed_root=True,
        profile="full_controls",
        collision="sdf",  # Use "coacd" to select convex hulls.
    )
    state = self.gamepad.gamepad_state()
    print(state.channel("left_x"), state.channel("south"))
    target = GamepadState.from_mapping(
        {"left_x": 0.5, "south": 1.0},
        device_id=state.device_id,
        available_channels=XBOX_ONE_S_CHANNELS,
    )
    self.gamepad.set_gamepad_targets(target)
    self.gamepad.set_joint_target("left_stick_x", 0.0)
    self.gamepad.set_root_fixed(False)
```

Drive targets take effect during subsequent physics steps. For direct state
synchronization, `set_gamepad_state(target)` writes joint positions instead.
Call `set_root_fixed(bool)` only between completed physics steps; it supports
CPU PhysX, including GPU rendering, and rejects GPU/batched PhysX. Full
integration details are in [RoboTwin backend documentation](docs/robotwin_backend.md).

### Scene option: external forces every iteration

Create the SAPIEN scene with `enable_external_forces_every_iteration=True`
(production configuration since 2026-11-22; iteration policy unchanged).
Without it, PhysX TGS applies joint and external forces (`set_qf`, `add_force`)
as one impulse at the start of each step instead of spreading them over the
position iterations. In the snap-button study this biased static button
equilibria by up to 76.7% of travel at the project iteration policy; with the
option, the registered protocol v3 passed every case. Evidence:
[snap-prototype report](docs/reports/2026-11-19-snap-prototype/README.md)
(RC1, protocol v3).

- The option needs SAPIEN `3.0.3+concon.physx5.6.1.a4` or later (a3 plus this option's
  binding and readback; default False, as upstream); the pinned a5 includes it.
- PhysX reads it only when the scene is created, and it requires TGS. Whoever
  creates the scene enables it. `robotwin.create_scene` does so for the scenes it
  creates (on a4 or a5 with TGS): it sets the option only for that creation and then
  restores the previous global PhysX scene config. `load_into_scene` never changes
  global settings or your scene.
- `load_into_scene` reads the created scene back into `pad.scene_flags` and
  emits `SceneFlagWarning` (a `RuntimeWarning`) when the option is False or the
  installed SAPIEN has no readback (a3, upstream 3.0.3). Loading always continues.
- `recommended_scene_config(timestep_s)` returns the validated values
  (`enable_tgs`, `enable_external_forces_every_iteration`, and the iterations the
  loader selects for that timestep) without applying them.
- Isaac Lab: set `PhysxCfg.enable_external_forces_every_iteration=True`.

```python
import sapien
from xbox_gamepad_physics.robotwin import load_into_scene, recommended_scene_config

config = recommended_scene_config(0.001)
sapien.physx.set_scene_config(  # global: affects scenes created afterwards
    enable_tgs=config["enable_tgs"],
    enable_external_forces_every_iteration=config["enable_external_forces_every_iteration"],
)
scene = sapien.Scene()
scene.set_timestep(config["timestep_s"])
pad = load_into_scene(scene, pose=[0, 0, 0.8, 1, 0, 0, 0], fixed_root=True)
assert pad.scene_flags.enable_external_forces_every_iteration is True
```

Details: [scene option section](docs/robotwin_backend.md#场景选项每迭代施加外力sapien-a42026-11-29).

### Snap buttons (RoboTwin)

`load_into_scene` registers a snap relay for the 12 snap joints (A/B/X/Y/View/Menu/Xbox,
LB/RB/Pair, both D-pad rockers; L3/R3 keep the linear model). Each joint switches
between a released and a pressed linear drive branch with a four-state relay
(released, pressing, pressed, releasing) evaluated from the joint position at the
start of each step; the curves are per-family modeling choices, not 1708
measurements (`references/full_controls.json` `snap_switch_model`).

- SAPIEN `3.0.3+concon.physx5.6.1.a5` with CPU PhysX runs the relay automatically:
  a C++ band check per pad calls Python only when a key leaves its band. On a quiet
  node the cost on steps without a switch was 0.27-0.40 µs per pad (median; p99 at
  most 0.76 µs). a5 is published on the 5o1/SAPIEN fork; the recipe is in
  `experiments/robotwin/sapien_a5/README.md`.
- On a3, a4 or upstream SAPIEN (no pre-step hook) the snap law is disabled: the keys
  keep the production linear drive, `pad.snap_modes()` reports `"production"`, and the
  loader warns (`SnapUpdateWarning`). To use the snap law there, call
  `pad.enable_snap(manual=True)`; from then on
  `xbox_gamepad_physics.robotwin.update_snap(scene)` is required before every
  `scene.step()`, otherwise the keys stay on their last snap branch.
- GPU PhysX: the snap law is disabled (production linear drive) and cannot be enabled.
- `set_joint_target` / `set_gamepad_targets` put snap keys in scripted mode (the
  production linear drive) until `restore_passive_targets()`. `pad.snap_modes()` and
  `pad.snap_states()` read the mode and relay state back.
- While releasing, the drive follows the reference unload curve as flat plateaus
  (owner 2026-11-30): a position-held release meets force steps of at most about
  0.09 Fp instead of one jump of about 1.1 Fp, and a plateau boundary lies exactly at
  r_on. The press itself is unchanged: under position control the restoring force
  still drops by about 0.8-0.9 Fp at the peak, and an aborted press rises by a similar
  amount.

Validation (CPU, 1 and 4 ms): protocol v4.1 184/184 point-force and 32/32 sphere-probe
cases, no chatter; the frozen T1/T2/cone/T3v2/T4 pass sets equal the a4 baseline.
Details: [snap relay section](docs/robotwin_backend.md#弹片按键继电器sapien-a52026-11-29).

## Integration checklist

1. Use Linux x86_64 with compatible graphics, Python 3.10 and the supplied SAPIEN build
   (required for SDF). Install the wheel with `[build,robotwin]`, import the input
   zip offline, and run `xbox-gamepad-physics doctor`.
2. Load through `xbox_gamepad_physics.robotwin.load_into_scene` into your own
   scene and choose its pose. Direct mesh or URDF loading loses the appearance
   materials, SDF configuration and signal mapping. Generated resource directories
   are internal build products; their README files point back to this API.
3. Interact through the returned handle and adapt signals by channel name
   (see the button names below).
   Use a static box as the supporting table: SDF does not contact `add_ground`
   planes. Call `diagnose_scene(scene)` to inspect integration mistakes without
   changing the scene.
4. Keep your existing scene, lights and cameras. The default raster renderer
   displays ABXY lettering using the frozen split visual mesh. For a new scene,
   use the public `robotwin.create_scene` API. The optional
   `robotwin.apply_review_rendering` reproduces review rendering by changing
   SAPIEN **global** camera shader and ray tracing settings, affecting all cameras;
   call it only when you intend that change.
5. Run `xbox-gamepad-physics guide` for the full instructions or
   `xbox-gamepad-physics example export ./gamepad_example` for a standalone runner.
   Import public APIs from `robotwin`; do not depend on internal `examples`
   modules for downstream integration.

Channel names follow SDL3 and name buttons by position, not by Xbox label:

| Xbox control | Channel | Range |
| --- | --- | --- |
| A / B / X / Y | `south` / `east` / `west` / `north` | 0–1 |
| View / Xbox / Menu | `back` / `guide` / `start` | 0–1 |
| LB / RB | `left_shoulder` / `right_shoulder` | 0–1 |
| LT / RT | `left_trigger` / `right_trigger` | 0–1 |
| Left stick tilt | `left_x`, `left_y` | −1–1 |
| Right stick tilt | `right_x`, `right_y` | −1–1 |
| Stick click | `left_stick` / `right_stick` | 0–1 |
| D-pad | `dpad_up` / `dpad_down` / `dpad_left` / `dpad_right` | 0–1 |

For example, `GamepadState.xbox_one_s({"south": 1.0, "left_x": 0.8})` presses A
and tilts the left stick. Pair is a physical event, not a channel.

The loader reserves collision `groups[2]` bit31 (`0x80000000`) and sets
`groups[3] = 0x5842` to filter contacts between gamepad shapes. It preserves
`groups[0]` and `groups[1]`. Check your application's collision group allocation:
reusing this bit and identifier on other objects can suppress intended contacts.

## Entry points

Examples export a runner and two configurations into a directory you choose:

```sh
xbox-gamepad-physics example export ./gamepad_example
python3.10 ./gamepad_example/run_robotwin.py ./gamepad_example/smoke_full_controls.yaml --resources ./gamepad_resources
python3.10 ./gamepad_example/run_robotwin.py ./gamepad_example/render_review.yaml --resources ./gamepad_resources --output ./review_output
```

Local teleoperation is the default. Supply your RoboTwin checkout and a new
session output directory; open the URL printed when the session is ready:

```sh
xbox-gamepad-physics teleop --robotwin-root /path/to/RoboTwin --gpu 0 --resources ./gamepad_resources --output ./teleop_session
```

`--gpu` selects an index in the caller-visible device list. Remote mode and
replay are described in [the teleoperation documentation](docs/importing.md).

Start the viewer or overlay with the installed commands:

```sh
xbox-gamepad-physics viewer --resources ./gamepad_resources --offline --blender /path/to/blender
xbox-gamepad-physics overlay
xbox-gamepad-physics overlay --trace-dir ./my_traces
```

The viewer is a kinematic inspector using the approved Blender/Cycles scene,
with the shell taken from the selected asset versions.
Without Blender, the page opens but Cycles rendering is unavailable. The overlay
prints a URL with a synthetic canonical demo trace. For your own trace, use the
printed address with `trace=/traces/<file>.json&autoplay=1`. See
[viewer documentation](viewer/README.md). From a checkout, the corresponding
entries are `npm run viewer -- --blender /path/to/blender` and
`npm run gamepad-overlay`.

## Signals and state

`GamepadState` uses `sdl3-gamepad-core-v2`: six SDL3 axes followed by 26 buttons,
with `available_mask`, `task_mask`, and `device_id`. Adapt by channel name rather
than array index. Unavailable channels are zero; `action_mask` is the intersection
of both masks. Xbox One S exposes 21 game channels; Pair is read separately with
`physical_events()` and written with `set_physical_events()`.

Axes are continuous; every button is a contact state, exactly 0 or 1 (v1 buttons
were continuous travel fractions, so v1 data is not v2 data).

`GamepadSignalController` handles normalization, saturation, stick radial limits,
D-pad splitting, deadzones, masks, and contact closure: a digital channel (including
each D-pad direction) closes when its normalized travel reaches `r_on`, the midpoint
of the snap-through segment of the registered snap curve (`signal_policy.contact_closure`
in `references/full_controls.json`). The curves are per mechanism family, modeling
choices from vendor force-stroke windows (owner 2026-11-29), not 1708 measurements:
r_on is 0.55 for the rubber-dome and tact buttons and 0.575 for the D-pad. L3/R3
keep the owner's linear stick-click model (no snap) and a retained threshold of 0.55. Real domes close near the post-peak valley;
r_on follows the owner's midpoint rule. The rule is stateless; the hysteresis comes from the physical snap model. On RoboTwin the loader registers the snap relay (below), so a key under a steady force does not rest between the peak and the release point and crosses r_on only during a snap; a position-controlled presser can still hold a key at r_on. MuJoCo and the Isaac preview have no snap model yet, so there a key under steady force can rest near r_on.
`encode_travel()` / a handle's `travel()` return the pre-closure travel as physical
telemetry for acceptance scoring. The browser's 21-value W3C layout is a
boundary adapter. See [full controls](docs/full_controls.md) for the interface and
[project background](docs/project_background.md) for the detailed contracts.

## Virtual system gamepad (Linux)

`xbox_gamepad_physics.vdev` exposes a `GamepadState` to the operating system as an
Xbox 360 compatible uinput gamepad (045e:028e, version 0x0110, named
`Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)`), so programs that
read system gamepads through evdev or SDL can see the simulated pad. Install the
`vdev` extra (python-evdev, Linux only):

```python
from xbox_gamepad_physics.state import GamepadState
from xbox_gamepad_physics.vdev import VirtualGamepadOutput
from xbox_gamepad_physics.vdev.linux_uinput import UinputXbox360Sink

with VirtualGamepadOutput(UinputXbox360Sink()) as pad:
    pad.submit(GamepadState.xbox_one_s({"south": 1.0, "left_x": 0.5}))
    pad.submit(GamepadState.xbox_one_s())
    pad.flush()
```

The layer only validates, quantizes, packs and sends; it adds no deadzones,
thresholds or smoothing. Digital buttons must already be exactly 0 or 1
(`sdl3-gamepad-core-v2` semantics); other values raise `StateValidationError`
and are never binarized. `GamepadSignalController` output can be sent directly;
`examples/virtual_gamepad_demo.py --dry-run` uses synthetic states and needs no device. Sticks map to
ABS_X/Y/RX/RY (−32768…32767, Y positive down), triggers to ABS_Z/RZ (0…255), the
D-pad to ABS_HAT0X/Y, and X/Y to the historical BTN_X/BTN_Y codes. Output is
capped at 250 Hz on a wall clock without losing press or release edges. Rumble
requests are acknowledged and logged only. Pair is not reported.

The process needs read/write access to `/dev/uinput`, and consumers need read
access to the created `/dev/input/eventN`; the package never changes system
permissions. See [the virtual device guide](docs/virtual_device.md) (Chinese) for
the mapping, quantization and udev examples. There is no Windows backend yet.

## Known limitations

- Physical parameters remain estimates pending real-device calibration.
- Teleoperation still exhibits passive finger overspeed under external loads,
  inertia, and depenetration; diagnosis remains unresolved.
- Gripper contact with sticks can penetrate by approximately 2 mm.
- Freezing a tilted gamepad can produce stick signals of approximately 0.03.
- SAPIEN SDF does not collide with `add_ground` planes or another SDF object; use a
  static box for the supporting table.
- MuJoCo requires the fork wheel; transient limit overshoot and non-real-time
  acceptance cost remain as documented above.
- Isaac is a preview with the contact, batch and rendering limits in its
  [usage guide](docs/isaac_backend.md).

Loading and signal round trips do not establish contact-physics readiness or RL
results. See [release status and limitations](docs/plan.md) for the recorded scope.

## Documentation

The following documents are in Chinese:

- [Installation and resource import](docs/importing.md)
- [RoboTwin backend integration](docs/robotwin_backend.md)
- [MuJoCo backend integration](docs/mujoco_backend.md)
- [Isaac preview integration](docs/isaac_backend.md)
- [Full controls and signal interface](docs/full_controls.md)
- [Linux virtual system gamepad](docs/virtual_device.md)
- [Pending visual review and measurements](docs/pending_user_review.md)
- [Release status and plans](docs/plan.md)
- [Collision optimization](docs/collision_optimization.md)
- [Project background, evidence, and maintenance history](docs/project_background.md)

## Checkout examples

User examples cover [RoboTwin/SAPIEN](examples/robotwin/README.md),
[MuJoCo](examples/mujoco/README.md) and the [Isaac preview](examples/isaac/README.md).
They demonstrate loading, named drives, reference rendering and launcher usage.
Checkout-only frozen suites live in `tests/acceptance/`; diagnostics and one-off
reviews live in `experiments/`. These directories are excluded from the wheel.

## Development

Install from a checkout with the build extra, then run the local regression:

```sh
python3.10 -m pip install -e ".[build]"
python3.10 scripts/run_regression.py fast
```

Node 22 is needed for the JavaScript portion. Tests requiring optional dependencies
report skips. Existing setuptools 59 environments can use `--no-build-isolation`;
maintainer resource and evidence workflows are documented in
[project background](docs/project_background.md).

Maintainer asset versions are selected in
[`assets/xbox_one_s/resource_versions.json`](assets/xbox_one_s/resource_versions.json).
Pin a version for reproducibility or rollback; a missing or empty entry selects
the newest version compatible with its selected upstream resources.
`corrected_source: {"version": "none"}` keeps the original author geometry.
`python3 scripts/regenerate_assets.py` regenerates stale assets in dependency
order using Blender 4.5.9 and CoACD 1.0.14. Each output is a new version; an
existing version can only be reused with identical files. Normal user builds
consume selected versions without invoking these maintainer tools. See the
[asset README](assets/xbox_one_s/README.md) for provenance and acceptance limits.

## License and attribution

Project code is [MIT licensed](LICENSE). The Xbox One S model is
[BatonyRobson's Xbox One S Controller/Gamepad (Animated)](https://sketchfab.com/3d-models/xbox-one-s-controllergamepad-animated-a62cf7475b7d4ead9fbf1a86e5a2b6a4),
licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The packed Boiler Room HDR by Oliksiy Yakovlyev / Poly Haven is CC0.
The gamepad-overlay renderer is Unlicense; Three.js is MIT.
See [third-party notices](THIRD_PARTY_NOTICES.md) and
[Three.js license](src/xbox_gamepad_physics/web/static/vendor/three/LICENSE).

Contact acceptance tools and the frozen press suite live in `tests/acceptance/`
in a source checkout. They are excluded from the wheel. Engine adapters remain
available through the runtime APIs above.
