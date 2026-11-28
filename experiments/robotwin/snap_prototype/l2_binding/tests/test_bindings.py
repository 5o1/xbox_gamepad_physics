"""Wheel-level checks (a)-(d). Run outside the SAPIEN source directory."""
import math
import pickle
import unittest

import numpy as np
import sapien
from sapien import physx


class Bindings(unittest.TestCase):
    def tearDown(self):
        physx.set_scene_config()

    def test_a_defaults(self):
        c = physx.PhysxSceneConfig()
        self.assertFalse(c.enable_external_forces_every_iteration)
        self.assertTrue(c.enable_tgs)
        np.testing.assert_array_equal(c.gravity, [0, 0, np.float32(-9.81)])
        self.assertTrue(c.enable_pcm)
        self.assertFalse(c.enable_ccd)
        self.assertFalse(c.enable_enhanced_determinism)
        self.assertTrue(c.enable_friction_every_iteration)
        self.assertEqual(c.bounce_threshold, 2.0)
        physx.set_scene_config()
        system = physx.PhysxCpuSystem()
        self.assertFalse(system.get_enable_external_forces_every_iteration())
        root = physx.PhysxArticulationLinkComponent()
        child = physx.PhysxArticulationLinkComponent(root)
        for link in (root, child):
            self.assertAlmostEqual(link.cfm_scale, 0.025, places=7)
            self.assertAlmostEqual(link.get_cfm_scale(), 0.025, places=7)

    def test_b_tgs_readback_and_kwargs(self):
        physx.set_scene_config(enable_external_forces_every_iteration=True)
        self.assertTrue(physx.get_scene_config().enable_external_forces_every_iteration)
        system = physx.PhysxCpuSystem()
        self.assertTrue(system.get_enable_external_forces_every_iteration())
        # Read back the actual scene, not the mutable global defaults/config.
        physx.set_scene_config()
        self.assertTrue(system.get_enable_external_forces_every_iteration())
        self.assertFalse(physx.PhysxCpuSystem().get_enable_external_forces_every_iteration())
        # Existing positional call remains valid; appended keyword defaults False.
        physx.set_scene_config([0, 0, 0], 2.0, True, True, False, False, True, 0)
        self.assertFalse(physx.get_scene_config().enable_external_forces_every_iteration)
        c = physx.PhysxSceneConfig()
        c.enable_external_forces_every_iteration = True
        physx.set_scene_config(c)
        self.assertTrue(physx.PhysxCpuSystem().get_enable_external_forces_every_iteration())

    def test_b_pgs_rejected_before_scene_creation(self):
        physx.set_scene_config(enable_tgs=False, enable_external_forces_every_iteration=True)
        with self.assertRaisesRegex(ValueError, 'requires enable_tgs=True'):
            physx.PhysxCpuSystem()
        # The explicit-device overload enters the constructor without a CUDA lookup.
        # Its base validation must reject before enable_gpu/device selection.
        with self.assertRaisesRegex(ValueError, 'requires enable_tgs=True'):
            physx.PhysxGpuSystem(None)
        physx.set_scene_config(enable_tgs=False)
        self.assertFalse(physx.PhysxCpuSystem().get_enable_external_forces_every_iteration())

    def test_c_pickle_roundtrip_and_old_seven_tuple(self):
        for enabled in (False, True):
            c = physx.PhysxSceneConfig()
            c.enable_external_forces_every_iteration = enabled
            c.gravity = [1, 2, 3]
            c.bounce_threshold = 0.5
            c.enable_ccd = True
            c.enable_pcm = False
            c.enable_enhanced_determinism = True
            c.enable_friction_every_iteration = False
            state = c.__getstate__()
            self.assertEqual(len(state), 8)
            loaded = pickle.loads(pickle.dumps(c))
            self.assertEqual(loaded.enable_external_forces_every_iteration, enabled)
            for field in ('enable_tgs', 'enable_ccd', 'enable_pcm', 'enable_enhanced_determinism', 'enable_friction_every_iteration', 'bounce_threshold'):
                self.assertEqual(getattr(loaded, field), getattr(c, field))
            np.testing.assert_array_equal(loaded.gravity, c.gravity)
            old = physx.PhysxSceneConfig.__new__(physx.PhysxSceneConfig)
            old.__setstate__(state[:7])
            self.assertFalse(old.enable_external_forces_every_iteration)
            self.assertEqual(len(old.__getstate__()), 8)
            np.testing.assert_array_equal(old.gravity, c.gravity)
            self.assertEqual(old.bounce_threshold, c.bounce_threshold)
        bad = physx.PhysxSceneConfig.__new__(physx.PhysxSceneConfig)
        with self.assertRaisesRegex(RuntimeError, 'Invalid state'):
            bad.__setstate__((False,) * 6)

    def test_d_cfm_validation_reparent_and_clone(self):
        root = physx.PhysxArticulationLinkComponent()
        root.name = 'root'
        child = physx.PhysxArticulationLinkComponent(root)
        child.name = 'child'
        leaf = physx.PhysxArticulationLinkComponent(child)
        leaf.name = 'leaf'
        other = physx.PhysxArticulationLinkComponent()
        other.name = 'other'
        for link, value in ((root, .1), (child, .2), (leaf, .3), (other, .4)):
            link.cfm_scale = value
            self.assertAlmostEqual(link.get_cfm_scale(), value, places=6)
        for value in (0.0, 1.0, .125):
            child.set_cfm_scale(value)
            self.assertAlmostEqual(child.cfm_scale, value, places=7)
        for invalid in (-.1, 1.1, math.nan, math.inf, -math.inf):
            with self.subTest(value=invalid):
                with self.assertRaisesRegex(ValueError, 'finite and in'):
                    child.set_cfm_scale(invalid)
                with self.assertRaisesRegex(ValueError, 'finite and in'):
                    child.cfm_scale = invalid
                self.assertAlmostEqual(child.cfm_scale, .125, places=7)
        child.cfm_scale = .2
        child.set_parent(other)
        self.assertIs(child.parent, other)
        self.assertAlmostEqual(child.cfm_scale, .2, places=6)
        self.assertAlmostEqual(leaf.cfm_scale, .3, places=6)
        child.set_parent(None)
        self.assertTrue(child.is_root)
        self.assertAlmostEqual(child.cfm_scale, .2, places=6)
        self.assertAlmostEqual(leaf.cfm_scale, .3, places=6)
        child.set_parent(other)
        cloned = other.articulation.clone_links()
        self.assertEqual({link.name for link in cloned}, {'other', 'child', 'leaf'})
        for link in cloned:
            self.assertAlmostEqual(link.cfm_scale, {'other': .4, 'child': .2, 'leaf': .3}[link.name], places=6)
        self.assertAlmostEqual(root.cfm_scale, .1, places=6)


if __name__ == '__main__':
    unittest.main(verbosity=2)
