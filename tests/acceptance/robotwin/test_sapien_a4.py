"""SAPIEN a4 scene-option binding and loader warning against an installed wheel.

CPU PhysX only; no renderer and no CUDA device lookup. The binding checks run
only with the a4 wheel. The loader check runs with any SAPIEN that can load the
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
try:
    INSTALLED = metadata.version("sapien")
except metadata.PackageNotFoundError:
    INSTALLED = None


@unittest.skipUnless(INSTALLED == A4_VERSION, "requires the SAPIEN a4 wheel")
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
