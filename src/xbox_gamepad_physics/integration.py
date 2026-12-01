"""Backend integration documentation; no environment self-test harness."""

from .backends.registry import MUJOCO_RELEASE_GUIDANCE, MUJOCO_VERSION

GUIDE = """Xbox One S integration guide

1. Environment and installation
   Supported: Linux x86_64, glibc 2.35+, CPython 3.11/3.12, SAPIEN a6.
   On Python 3.10, [robotwin] installs no SAPIEN dependency.
   Install the Release wheel with [build,robotwin]:
     python3.11 -m pip install './xbox_gamepad_physics-VERSION-py3-none-any.whl[build,robotwin]'
     xbox-gamepad-physics build-resources --archive INPUT.zip --resources ./gamepad_resources --offline
   Set XBOX_GAMEPAD_PHYSICS_RESOURCES to the prepared directory.

2. Load into your existing scene
   from xbox_gamepad_physics.robotwin import load_into_scene
   gamepad = load_into_scene(scene, pose=[0, 0, 0.8, 1, 0, 0, 0], fixed_root=True)
   print(gamepad.gamepad_state().channel('left_x'))
   For a new standalone scene use the public robotwin.create_scene().
   Create your own scene with the SAPIEN option enable_external_forces_every_iteration=True
   (sapien.physx.set_scene_config before creating it; see robotwin.recommended_scene_config()).
   load_into_scene warns (SceneFlagWarning) when the option is off or cannot be read back.
   On a6, the snap relay runs on CPU and GPU. The a5 CPU path also runs it automatically.
   On a3/a4 CPU, pad.enable_snap(manual=True) enables the relay. Call
   robotwin.update_snap(scene) before each step for this manual path.
   set_joint_target/set_gamepad_targets switch snap keys to scripted mode until
   restore_passive_targets().
   Do not import internal examples modules. Export runnable examples with:
     xbox-gamepad-physics example export ./gamepad_example

3. Interaction
   Read gamepad_state(); set_gamepad_state(state) writes joint positions;
   set_gamepad_targets(state) writes drives, followed by your scene.step().
   Adapt by channel name, never tensor index. Pair is a separate physical event.
   Channel names follow SDL3 (by position, not by Xbox label):
     A south, B east, X west, Y north, View back, Xbox guide, Menu start,
     LB left_shoulder, RB right_shoulder, LT left_trigger, RT right_trigger,
     left stick tilt left_x/left_y, right stick tilt right_x/right_y,
     stick clicks left_stick/right_stick, D-pad dpad_up/down/left/right.
   Sticks range -1..1; triggers and buttons range 0..1.
   Example: GamepadState.xbox_one_s({'south': 1.0, 'left_x': 0.8})
   Your scene owns timestep, lights, cameras and object poses.

4. Rendering
   Default raster rendering supports the frozen materials and ABXY lettering.
   SAPIEN a6 cameras can opt into ABXY relief at the owner's 2.0 mm
   render-only thickness. Bind one pad per camera binding and rebind after
   re-adding the camera or pad. Raster shadow maps retain the original glyphs.
   OIDN can shift other pixels in an opted-in RT image, and cap glare can
   hide strokes at steep angles. CUDA camera groups support raster only.
   load_into_scene does not select shaders or change global render settings.
   Optional: robotwin.apply_review_rendering() reproduces the review RT settings.
   It changes SAPIEN GLOBAL camera shaders and other rendering settings, affecting
   ALL cameras in ALL scenes in the process. Use it only for review reproduction,
   before renderer/camera creation, never as a required integration step.

5. Common pitfalls
   Resource meshes and URDF are internal build artifacts. Direct loading omits
   appearance materials, SDF configuration and signal mapping.
   SDF cannot collide with add_ground planes or another SDF: use a static box.
   Internal collision filtering reserves groups[2] bit31 and groups[3]=0x5842;
   sharing these with external objects can suppress intended contacts.
   robotwin.diagnose_scene(scene) reports official loads, suspected raw imports,
   planes below SDF gamepads and the active global camera shader without edits.
   Successful loading/signals are separate from contact or dynamics validation.
"""


MUJOCO_GUIDE = f"""MuJoCo Xbox One S integration guide

1. Install with [build,mujoco]:
     python -m pip install './xbox_gamepad_physics-VERSION-py3-none-any.whl[build,mujoco]'
   {MUJOCO_RELEASE_GUIDANCE}
     xbox-gamepad-physics build-resources --backend mujoco --archive INPUT.zip --resources ./gamepad_resources --offline
   Set XBOX_GAMEPAD_PHYSICS_RESOURCES to the prepared directory.
   Inspect generated paths with status --backend mujoco.

2. Let the caller compile its model, then bind by name:
   import mujoco
   from xbox_gamepad_physics.mujoco import attach_to_spec, load_standalone
   parent = mujoco.MjSpec.from_string('<mujoco/>')
   binding = attach_to_spec(parent, prefix='pad_', fixed_root=True)
   model = parent.compile()
   data = mujoco.MjData(model)
   pad = binding.bind(model, data)
   Choose fixed_root before compile. The fragment does not set global options.
   For standalone use: scene = load_standalone(fixed_root=True).

3. Read gamepad_state() and set_gamepad_targets(state) by channel name.
   The caller owns stepping: mujoco.mj_step(model, data). Pair remains separate.
   Binding checks named controls; pad.findings reports collision-bit overlap and material
   degradation. Classic Phong rendering approximates the upstream PBR material;
   successful loading and signals do not establish contact acceptance.
"""


BACKEND_ENTRIES = """Xbox One S backend entrypoints

RoboTwin: xbox_gamepad_physics.robotwin.load_into_scene
  xbox-gamepad-physics guide --backend robotwin
  xbox-gamepad-physics build-resources --backend robotwin --archive INPUT.zip --offline
MuJoCo: xbox_gamepad_physics.mujoco.load_standalone / attach_to_spec
  xbox-gamepad-physics guide --backend mujoco
  xbox-gamepad-physics build-resources --backend mujoco --archive INPUT.zip --offline
Isaac (preview): xbox_gamepad_physics.isaac.build_usd / bind_articulation
  xbox-gamepad-physics guide --backend isaac
  build-resources --backend isaac requires a caller-owned AppLauncher process;
  it never starts Isaac automatically. See the dedicated native builder below.

The default instructions follow for RoboTwin.
"""

ISAAC_GUIDE = """Isaac Xbox One S preview integration guide

External prerequisites: Python 3.12, Isaac Lab 3.0.0, Isaac Sim 6.2.0,
compatible PyTorch, and NVIDIA Linux driver 595.58.03 or newer.
The [isaac] extra has no dependencies.
Start AppLauncher before importing pxr or authoring USD.
Prepare common resources from the matching Release input zip, then build_usd
with root_mode="fixed" or "free". Construct cfg=make_articulation_cfg(...), then
native=cfg.class_type(cfg), or let InteractiveScene honor cfg.class_type.
After caller reset, bind_articulation; the caller owns flush/step/update.
The configured class initializes the persistent -7.4 N click effort. USD alone
contains a zero-target spring, not that runtime preload. A caller replacing
click effort targets must include the bias in new commands.
The generic build-resources --backend isaac does not launch the platform.
See docs/isaac_backend.md and examples/isaac for the direct authoring example.

Use a 1 ms physics timestep. The 4 ms GPU production scene has known
contact failures, numerical divergence and a probe execution error.
Use path tracing for clearer ABXY. See docs/isaac_backend.md for details.
"""


def diagnose_environment(*, backends=("robotwin",)):
    """Report installed versions and actual resource problems without loading engines."""
    from importlib import metadata
    import platform
    from .errors import XboxGamepadPhysicsError
    from .resources import resource_status
    extras = {
        'build': ('numpy', 'trimesh', 'Pillow', 'manifold3d'),
        'robotwin': ('sapien',), 'mujoco': ('mujoco',), 'isaac': (),
        'example': ('PyYAML', 'numpy', 'Pillow', 'transforms3d'),
        'teleop': ('aiohttp', 'PyYAML', 'numpy', 'Pillow', 'transforms3d', 'opencv-python', 'trimesh', 'manifold3d'),
        'maintainer': ('coacd',),
    }
    def version(name):
        try:
            return metadata.version(name)
        except metadata.PackageNotFoundError:
            return None
    versions = {name: version(name) for name in ('sapien', 'mujoco', 'isaaclab', 'isaacsim', 'torch')}
    issues = []
    for backend in backends:
        dependency = {'robotwin': 'sapien', 'mujoco': 'mujoco', 'isaac': 'isaacsim'}[backend]
        installed = versions[dependency]
        if installed is None:
            issues.append(f'{dependency} is not installed')
        elif backend == 'mujoco' and installed != MUJOCO_VERSION:
            issues.append(f'MuJoCo requires official {MUJOCO_VERSION} via [mujoco]; installed {installed}')
        elif backend == 'robotwin':
            import re
            parts = re.match(r'(\d+)\.(\d+)\.(\d+)', installed)
            if parts is None or tuple(map(int, parts.groups())) < (3, 0, 3):
                issues.append('SAPIEN SDF requires version 3.0.3 or newer')
    try:
        resources = resource_status(backends=backends)
        if resources['missing']:
            issues.append('Resources are missing; run xbox-gamepad-physics build-resources --archive INPUT.zip --offline')
        if any(node['stale'] for node in resources['nodes']):
            issues.append('Resources are stale; run xbox-gamepad-physics build-resources --archive INPUT.zip --offline')
    except (XboxGamepadPhysicsError, ImportError, OSError, ValueError) as error:
        resources = {'error': str(error)}
        issues.append(str(error))
    return {'python': platform.python_version(), 'backends': list(backends),
            'versions': versions, 'resources': resources,
            'extras': {name: {dep: version(dep) for dep in dependencies} for name, dependencies in extras.items()},
            'issues': issues}

GUIDE += """
SAPIEN a6 supports CPU and GPU full-controls physics, including click preload
and the snap relay. The GPU path requires external CUDA PyTorch. Initialize
the caller's GPU system after loading the pads, then use bind_gpu_batch.
When applying external forces every solver iteration, create native mimic
joints through the builder before inserting the articulation into the scene.
For details, see docs/robotwin_gpu.md.

CPU load_into_scene adds persistent -7.4 N preload without initializing or
stepping the caller's scene. The 10.4 N cap applies to the spring drive.
On CPU, compose caller loads with the existing qf. On GPU, use
gpu_force_composer(system) to preserve the preload. The native D6 cone uses
the a6 build from [robotwin]. Manually installed a2 through a5 builds can
still load the native cone.
"""
