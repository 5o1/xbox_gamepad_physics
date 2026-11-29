"""Registered RoboTwin acceptance run configurations and the scenes cpu_scene creates under them."""
import importlib.util
import json
from pathlib import Path
import unittest
from unittest import mock

REGISTRY = Path(__file__).with_name("data") / "scene_configurations.json"


def _binds_external_forces():
    if importlib.util.find_spec("sapien") is None:
        return False
    import sapien
    return hasattr(sapien.physx.PhysxSceneConfig, "enable_external_forces_every_iteration")


class SceneConfigurationRegistryTest(unittest.TestCase):
    def test_production_is_the_registered_default(self):
        record = json.loads(REGISTRY.read_text())
        self.assertEqual(record["default"], "production")
        self.assertEqual(set(record["configurations"]), {"production", "physx_default"})
        self.assertEqual(record["configurations"]["production"]["settings"],
                         {"enable_tgs": True, "enable_external_forces_every_iteration": True})
        self.assertIs(record["configurations"]["physx_default"]["settings"]
                      ["enable_external_forces_every_iteration"], False)


@unittest.skipUnless(_binds_external_forces(), "requires a SAPIEN build that binds the external-forces option (a4+)")
class CpuSceneTest(unittest.TestCase):
    def setUp(self):
        import sapien
        from tests.acceptance.robotwin import run_suite
        self.sapien, self.run_suite = sapien, run_suite
        self.saved = run_suite.scene_config
        self.addCleanup(setattr, run_suite, "scene_config", self.saved)
        self.recommended = mock.Mock(return_value={"enable_tgs": True, "enable_external_forces_every_iteration": True})
        patcher = mock.patch("xbox_gamepad_physics.robotwin.recommended_scene_config", self.recommended)
        patcher.start(); self.addCleanup(patcher.stop)

    def _create(self, name):
        self.run_suite.scene_config = name
        before = self.sapien.physx.get_scene_config().enable_external_forces_every_iteration
        scene = self.run_suite.cpu_scene(timestep=.004)
        after = self.sapien.physx.get_scene_config().enable_external_forces_every_iteration
        return scene, before, after

    def test_production_sets_the_option_for_creation_only(self):
        scene, before, after = self._create("production")
        self.recommended.assert_called_once_with(.004)
        self.assertEqual(self.run_suite.scene_readback(scene),
                         {"scene_config": "production", "enable_tgs": True,
                          "enable_external_forces_every_iteration": True})
        self.assertEqual(before, after)  # the global config is restored
        self.assertAlmostEqual(scene.get_timestep(), .004)

    def test_physx_default_reproduces_the_historical_scene(self):
        scene, before, after = self._create("physx_default")
        self.recommended.assert_not_called()
        self.assertIs(self.run_suite.scene_readback(scene)["enable_external_forces_every_iteration"], False)
        self.assertEqual(before, after)

    def test_unregistered_configuration_is_rejected(self):
        self.run_suite.scene_config = "tuned"
        with self.assertRaisesRegex(ValueError, "unregistered scene configuration"):
            self.run_suite.cpu_scene(timestep=.004)


if __name__ == "__main__":
    unittest.main()
