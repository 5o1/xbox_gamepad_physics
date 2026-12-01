"""SAPIEN a4 scene-option binding and loader warning against an installed wheel.

CPU PhysX only; no renderer and no CUDA device lookup. The binding checks run
with the a4 through a6 wheels. The loader check runs with any SAPIEN that can load the
built full_controls resources, and expects a warning unless the option is on.
"""
from importlib import metadata, util
from pathlib import Path
import pickle
import sys
import unittest
import warnings

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

A4_VERSION = "3.0.3+concon.physx5.6.1.a4"
A5_VERSION = "3.0.3+concon.physx5.6.1.a5"
from xbox_gamepad_physics.robotwin.physical import NATIVE_D6_SAPIEN_VERSION

HOOK_VERSIONS = (A5_VERSION, NATIVE_D6_SAPIEN_VERSION)
OPTION_VERSIONS = (A4_VERSION, *HOOK_VERSIONS)
try:
    INSTALLED = metadata.version("sapien")
except metadata.PackageNotFoundError:
    INSTALLED = None


@unittest.skipUnless(INSTALLED in OPTION_VERSIONS, "requires a SAPIEN wheel with the external-forces scene option")
class SapienA4BindingsTest(unittest.TestCase):
    def setUp(self):
        from sapien import physx
        self.physx = physx
        self.addCleanup(physx.set_scene_config)

    def test_defaults_and_no_cfm_binding(self):
        p = self.physx
        config = p.PhysxSceneConfig()
        self.assertFalse(config.enable_external_forces_every_iteration)
        self.assertTrue(config.enable_tgs)
        p.set_scene_config()
        self.assertFalse(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())
        self.assertFalse(hasattr(p.PhysxArticulationLinkComponent, "cfm_scale"))

    def test_both_config_overloads_and_created_scene_readback(self):
        p = self.physx
        p.set_scene_config(enable_external_forces_every_iteration=True)
        system = p.PhysxCpuSystem()
        self.assertTrue(system.get_enable_external_forces_every_iteration())
        p.set_scene_config()
        self.assertTrue(system.get_enable_external_forces_every_iteration())
        self.assertFalse(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())
        p.set_scene_config([0, 0, 0], 2.0, True, True, False, False, True, 0)
        self.assertFalse(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())
        config = p.PhysxSceneConfig()
        config.enable_external_forces_every_iteration = True
        p.set_scene_config(config)
        self.assertTrue(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())

    def test_pgs_rejected_before_cpu_or_gpu_scene_creation(self):
        p = self.physx
        p.set_scene_config(enable_tgs=False, enable_external_forces_every_iteration=True)
        # PhysxGpuSystem(None) enters the C++ constructor without the string
        # overload's eager CUDA device lookup; no GPU is used.
        for constructor in (p.PhysxCpuSystem, lambda: p.PhysxGpuSystem(None)):
            with self.assertRaisesRegex(ValueError, "requires enable_tgs=True"):
                constructor()
        p.set_scene_config(enable_tgs=False)
        self.assertFalse(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())

    def test_pickle_and_legacy_seven_field_state(self):
        p = self.physx
        for enabled in (False, True):
            config = p.PhysxSceneConfig()
            config.enable_external_forces_every_iteration = enabled
            restored = pickle.loads(pickle.dumps(config))
            self.assertEqual(restored.enable_external_forces_every_iteration, enabled)
            state = config.__getstate__()
            self.assertEqual(len(state), 8)
            old = p.PhysxSceneConfig.__new__(p.PhysxSceneConfig)
            old.__setstate__(state[:7])
            self.assertFalse(old.enable_external_forces_every_iteration)

    def test_create_scene_helper_sets_option_only_for_creation(self):
        from xbox_gamepad_physics.robotwin.scene import _external_forces_for_creation
        p = self.physx
        p.set_scene_config(gravity=[0, 0, -1.5], enable_external_forces_every_iteration=False)
        with _external_forces_for_creation(p):
            self.assertTrue(p.get_scene_config().enable_external_forces_every_iteration)
            system = p.PhysxCpuSystem()
        self.assertTrue(system.get_enable_external_forces_every_iteration())
        restored = p.get_scene_config()
        self.assertFalse(restored.enable_external_forces_every_iteration)
        self.assertAlmostEqual(float(restored.gravity[2]), -1.5)
        self.assertFalse(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())
        with self.assertRaises(RuntimeError), _external_forces_for_creation(p):
            raise RuntimeError("creation failed")
        self.assertFalse(p.get_scene_config().enable_external_forces_every_iteration)
        p.set_scene_config(enable_tgs=False)
        with _external_forces_for_creation(p):
            self.assertFalse(p.get_scene_config().enable_external_forces_every_iteration)
            self.assertFalse(p.PhysxCpuSystem().get_enable_external_forces_every_iteration())


@unittest.skipUnless(INSTALLED in HOOK_VERSIONS, "requires a SAPIEN wheel with native callbacks and mimic controls")
class SapienA5HookTest(unittest.TestCase):
    """Pre-step callback hook and step counter; inert unless a callback is registered."""

    def setUp(self):
        import sapien
        self.sapien = sapien
        self.addCleanup(sapien.physx.set_scene_config)

    def _scene(self):
        sapien = self.sapien
        system = sapien.physx.PhysxCpuSystem()
        scene = sapien.Scene([system])
        scene.set_timestep(0.001)
        builder = scene.create_actor_builder()
        builder.add_box_collision(half_size=[0.05, 0.05, 0.05])
        box = builder.build(name="box")
        return scene, system, box

    def test_callbacks_run_in_order_before_each_step(self):
        scene, system, _ = self._scene()
        seen = []
        first = system.register_pre_step_callback(lambda: seen.append(("a", system.step_count)))
        system.register_pre_step_callback(lambda: seen.append(("b", system.get_step_count())))
        scene.step()
        scene.step()
        self.assertEqual(seen, [("a", 0), ("b", 0), ("a", 1), ("b", 1)])
        self.assertEqual(system.step_count, 2)
        system.unregister_pre_step_callback(first)
        scene.step()
        self.assertEqual(seen[-1], ("b", 2))
        self.assertEqual(len(seen), 5)
        with self.assertRaises(ValueError):
            system.unregister_pre_step_callback(first)

    def test_exception_propagates_before_simulation(self):
        scene, system, box = self._scene()
        before = [float(v) for v in box.pose.p]

        def fail():
            raise RuntimeError("callback failed")

        handle = system.register_pre_step_callback(fail)
        with self.assertRaisesRegex(RuntimeError, "callback failed"):
            scene.step()
        self.assertEqual([float(v) for v in box.pose.p], before)
        self.assertEqual(system.step_count, 0)
        system.unregister_pre_step_callback(handle)
        scene.step()
        self.assertEqual(system.step_count, 1)
        self.assertNotEqual([float(v) for v in box.pose.p], before)

    def test_mutation_during_callbacks_is_rejected(self):
        scene, system, _ = self._scene()
        errors = []

        def mutate():
            for action in (lambda: system.register_pre_step_callback(lambda: None),
                           lambda: system.unregister_pre_step_callback(handle)):
                try:
                    action()
                except RuntimeError as error:
                    errors.append(str(error))

        handle = system.register_pre_step_callback(mutate)
        scene.step()
        self.assertEqual(len(errors), 2)
        self.assertTrue(all("while callbacks run" in message for message in errors))

    def _slider(self):
        sapien = self.sapien
        scene, system, _ = self._scene()
        builder = scene.create_articulation_builder()
        root = builder.create_link_builder()
        root.set_name("root")
        child = builder.create_link_builder(root)
        child.set_name("slider")
        child.set_joint_name("slide")
        child.set_joint_properties("prismatic", [[-1.0, 1.0]], sapien.Pose(), sapien.Pose(), 0.0, 0.0)
        child.add_box_collision(half_size=[0.01, 0.01, 0.01])
        return scene, system, builder.build(fix_root_link=True)

    def test_band_callback_runs_only_outside_its_band(self):
        import numpy as np
        scene, system, art = self._slider()
        band = lambda lo, hi: (np.array([lo], np.float32), np.array([hi], np.float32))
        calls = []
        handle = system.register_pre_step_band_callback(art, *band(-0.5, 0.5), lambda: calls.append(system.step_count))
        for _ in range(3):
            scene.step()
        self.assertEqual(calls, [])  # q = 0 lies inside (-0.5, 0.5)
        system.set_pre_step_bands(handle, *band(0.1, np.inf))  # q (about 0) <= lower: outside
        scene.step()
        scene.step()
        self.assertEqual(calls, [3, 4])

        def widen():
            calls.append("widen")
            system.set_pre_step_bands(handle, *band(-np.inf, np.inf))  # allowed inside callbacks

        system.unregister_pre_step_callback(handle)
        handle = system.register_pre_step_band_callback(art, *band(0.1, np.inf), widen)
        scene.step()
        scene.step()
        self.assertEqual(calls[-2:], [4, "widen"])
        self.assertEqual(calls.count("widen"), 1)
        with self.assertRaises(ValueError):
            system.set_pre_step_bands(handle, np.zeros(2, np.float32), np.zeros(2, np.float32))
        with self.assertRaises(ValueError):
            system.register_pre_step_band_callback(art, np.zeros(2, np.float32), np.ones(2, np.float32), lambda: None)
        plain = system.register_pre_step_callback(lambda: None)
        with self.assertRaises(ValueError):
            system.set_pre_step_bands(plain, *band(0.0, 1.0))

    def test_counter_without_callbacks(self):
        scene, system, _ = self._scene()
        for _ in range(3):
            scene.step()
        self.assertEqual(system.step_count, 3)


MIMIC_URDF = """<?xml version="1.0"?>
<robot name="finger">
  <link name="base"><inertial><mass value="0.1"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="proximal"><inertial><origin xyz="0 0.025 0"/><mass value="0.02"/><inertia ixx="5e-6" iyy="1e-6" izz="5e-6" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="distal"><inertial><origin xyz="0 0.02 0"/><mass value="0.01"/><inertia ixx="2e-6" iyy="5e-7" izz="2e-6" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="leader" type="revolute"><parent link="base"/><child link="proximal"/><axis xyz="1 0 0"/>
    <limit lower="-3" upper="3" effort="10" velocity="100"/></joint>
  <joint name="follower" type="revolute"><parent link="proximal"/><child link="distal"/><origin xyz="0 0.05 0"/><axis xyz="1 0 0"/>
    <limit lower="-3" upper="3" effort="10" velocity="100"/><mimic joint="leader" multiplier="0.6" offset="0.05"/></joint>
</robot>
"""


@unittest.skipUnless(INSTALLED in HOOK_VERSIONS, "requires a SAPIEN wheel with native callbacks and mimic controls")
class SapienA5MimicTest(unittest.TestCase):
    """a5 rev3: native PhysX mimic joints (owner 2026-11-30). PhysX enforces
    q_a + gear_ratio * q_b + offset = 0; URDF mimic maps to a = follower, b = leader,
    gear_ratio = -multiplier, offset = -URDF offset."""

    M, O = 0.6, 0.05

    def setUp(self):
        import sapien
        if not hasattr(sapien.physx.PhysxArticulation, "create_mimic_joint"):
            self.skipTest("this a5 build has no mimic-joint binding (before rev3)")
        self.sapien = sapien
        self.addCleanup(sapien.physx.set_scene_config)
        sapien.physx.set_scene_config(gravity=[0, 0, 0])
        import tempfile
        self.urdf = Path(tempfile.mkdtemp()) / "finger.urdf"
        self.urdf.write_text(MIMIC_URDF)

    def _load(self, native=False):
        sapien = self.sapien
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        scene.set_timestep(0.001)
        loader = scene.create_urdf_loader()
        loader.fix_root_link = True
        loader.native_mimic_joints = native
        art = loader.load(str(self.urdf))
        for joint in art.get_active_joints():
            joint.set_drive_properties(0.0, 0.0)
            joint.set_friction(0.0)
        return scene, art

    def test_round_trip_and_rejections(self):
        scene, art = self._load()
        self.assertEqual(art.get_mimic_joints(), [])  # the default URDF path makes tendons only
        leader, follower = art.find_joint_by_name("leader"), art.find_joint_by_name("follower")
        handle = art.create_mimic_joint(follower, "auto", leader, "auto", -self.M, -self.O)
        (info,) = art.get_mimic_joints()
        self.assertEqual((info["handle"], info["joint_a"], info["axis_a"], info["joint_b"], info["axis_b"]),
                         (handle, "follower", "twist", "leader", "twist"))
        self.assertAlmostEqual(info["gear_ratio"], -self.M, places=6)
        self.assertAlmostEqual(info["offset"], -self.O, places=6)
        self.assertEqual((info["natural_frequency"], info["damping_ratio"]), (0.0, 0.0))
        self.assertEqual(art.mimic_joints, art.get_mimic_joints())
        soft = art.create_mimic_joint(follower, "twist", leader, "twist", 2.0, 0.0, 10.0, 1.0)
        self.assertEqual([(m["handle"], m["natural_frequency"], m["damping_ratio"]) for m in art.mimic_joints][1],
                         (soft, 10.0, 1.0))
        art.remove_mimic_joint(handle)
        self.assertEqual([m["handle"] for m in art.mimic_joints], [soft])
        art.remove_mimic_joint(soft)
        self.assertEqual(art.mimic_joints, [])
        with self.assertRaises(RuntimeError):
            art.remove_mimic_joint(handle)
        with self.assertRaises(RuntimeError):  # the x axis of a revolute joint is locked
            art.create_mimic_joint(follower, "x", leader, "auto", -self.M, 0.0)
        with self.assertRaises(RuntimeError):
            art.create_mimic_joint(follower, "sideways", leader, "auto", -self.M, 0.0)
        _, other = self._load()
        with self.assertRaises(RuntimeError):
            art.create_mimic_joint(other.find_joint_by_name("follower"), "auto", leader, "auto", -self.M, 0.0)
        scene.step()  # still a valid articulation in its scene

    def test_urdf_switch_builds_native_mimic(self):
        scene, art = self._load(native=True)
        (info,) = art.get_mimic_joints()
        self.assertEqual((info["joint_a"], info["joint_b"]), ("follower", "leader"))
        self.assertAlmostEqual(info["gear_ratio"], -self.M, places=6)
        self.assertAlmostEqual(info["offset"], -self.O, places=6)

    def test_hard_mimic_holds_the_ratio_under_load(self):
        import numpy as np
        scene, art = self._load(native=True)
        art.set_qpos(np.array([0.0, self.O], dtype=np.float32))
        art.set_qf(np.array([0.004, -0.003], dtype=np.float32))  # N m on leader and follower
        errors = []
        for _ in range(800):
            scene.step()
            q = art.get_qpos()
            errors.append(abs(float(q[1]) - (self.M * float(q[0]) + self.O)))
        self.assertGreater(abs(float(art.get_qpos()[0])), 0.1)  # it actually moved
        self.assertLess(max(errors), 1e-4)

    def test_constraint_impulse_is_work_conjugate(self):
        """From rest, a generalized force on the leader alone; the constraint's generalized
        impulse g = M qdd - f must point along the gradient (-m, 1) (leader, follower)."""
        import numpy as np
        dt, f = 0.001, 1e-4
        q0 = np.array([0.0, self.O], dtype=np.float32)

        def accel(art, scene, load):
            art.set_qpos(q0)
            art.set_qvel(np.zeros(2, dtype=np.float32))
            art.set_qf(np.asarray(load, dtype=np.float32))
            scene.step()
            return np.asarray(art.get_qvel(), dtype=float) / dt

        scene, free = self._load_free()
        inverse_mass = np.stack([accel(free, scene, [f, 0.0]) / f, accel(free, scene, [0.0, f]) / f], axis=1)
        mass = np.linalg.inv(inverse_mass)
        scene, art = self._load(native=True)
        g = mass @ accel(art, scene, [f, 0.0]) - np.array([f, 0.0])
        gradient = np.array([-self.M, 1.0])
        cosine = abs(g @ gradient) / (np.linalg.norm(g) * np.linalg.norm(gradient))
        self.assertGreater(cosine, 1 - 1e-6, f"g = {g}")

    def _load_free(self):
        sapien = self.sapien
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        scene.set_timestep(0.001)
        loader = scene.create_urdf_loader()
        loader.fix_root_link = True
        builder = loader.load_file_as_articulation_builder(str(self.urdf))
        builder.mimic_joint_records.clear()
        art = builder.build(fix_root_link=True)
        for joint in art.get_active_joints():
            joint.set_drive_properties(0.0, 0.0)
            joint.set_friction(0.0)
        return scene, art


@unittest.skipUnless(util.find_spec("sapien"), "SAPIEN is not installed")
class RealSceneFlagWarningTest(unittest.TestCase):
    def setUp(self):
        from xbox_gamepad_physics.errors import ResourceNotFoundError
        from xbox_gamepad_physics.resources import resource_path
        try:
            resource_path("robotwin", "full_controls", "mobility.urdf", prepare=False)
        except ResourceNotFoundError as error:
            self.skipTest(f"built full_controls resources are unavailable: {error}")
        import sapien
        self.sapien = sapien
        self.addCleanup(sapien.physx.set_scene_config)

    def _load(self, **scene_config):
        from xbox_gamepad_physics.robotwin import SceneFlagWarning, load_into_scene
        sapien = self.sapien
        sapien.physx.set_scene_config(**scene_config)
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        scene.set_timestep(0.001)
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            pad = load_into_scene(scene, sapien.Pose(), True, collision="coacd", attach_visual=False)
        return pad, [str(w.message) for w in caught if issubclass(w.category, SceneFlagWarning)]

    def test_loader_reads_back_the_created_scene(self):
        has_readback = hasattr(self.sapien.physx.PhysxSystem, "get_enable_external_forces_every_iteration")
        if not has_readback:
            pad, caught = self._load()
            self.assertEqual(len(caught), 1)
            self.assertIn("cannot be confirmed", caught[0])
            self.assertIsNone(pad.scene_flags.enable_external_forces_every_iteration)
            self.assertEqual(pad.scene_flags.source, "unavailable")
            return
        pad, caught = self._load(enable_external_forces_every_iteration=True)
        self.assertEqual(caught, [])
        self.assertIs(pad.scene_flags.enable_external_forces_every_iteration, True)
        pad, caught = self._load()
        self.assertEqual(len(caught), 1)
        self.assertIn("is False in this scene", caught[0])
        self.assertIs(pad.scene_flags.enable_external_forces_every_iteration, False)
        self.assertEqual(pad.scene_flags.sapien_version, INSTALLED)


if __name__ == "__main__":
    unittest.main(verbosity=2)
