"""ruling20 v2 probe construction on SAPIEN: registered drives, no explicit force."""
import importlib.util
import unittest

import numpy as np

HAS_SAPIEN = importlib.util.find_spec('sapien') is not None


@unittest.skipUnless(HAS_SAPIEN, 'requires SAPIEN')
class ProbeDriveConstruction(unittest.TestCase):
    def setUp(self):
        import sapien
        from tests.acceptance import load_suite
        from tests.acceptance.cases import V2_PATH
        from tests.acceptance.robotwin.executor import RobotwinPressExecutor
        self.sapien = sapien
        self.suite = load_suite(V2_PATH)
        self.case = self.suite.case('LT')  # oblique press direction
        self.e = RobotwinPressExecutor()
        self.e.scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        self.e.scene.set_timestep(.004)
        self.e.add_probe_drive(self.suite, self.case)

    def test_registered_structure_and_drives(self):
        e, spec = self.e, self.suite.probe_actuation
        joints = e.probe_art.get_active_joints()
        self.assertEqual([j.type for j in joints], ['prismatic']*3+['revolute']*3)
        for joint in joints[:3]:
            self.assertEqual((joint.stiffness, joint.damping, joint.force_limit, joint.get_drive_mode()),
                             (3000., 12., 16., 'force'))
            self.assertEqual(float(joint.get_drive_velocity_target()[0]), 0.)
        for joint in joints[3:]:
            self.assertEqual((joint.stiffness, joint.damping), (0., 0.))
        for joint in joints:
            self.assertTrue(np.all(np.isinf(joint.get_limits())))
        links = e.probe_art.get_links()
        self.assertEqual(links[-1].entity.name, 'test_ball')
        self.assertAlmostEqual(links[-1].mass, .05, places=7)
        requested = np.full(3, 2*.05*.004**2/5)
        # SAPIEN PR #308 adds a per-axis floor to the rigid-body inertia setter.
        # https://github.com/haosulab/SAPIEN/pull/308
        # Read back an independent body with components on both sides of the floor.
        floor = 1e-6
        probe = self.sapien.physx.PhysxRigidDynamicComponent()
        probe_inertia = np.array([5e-7, 8e-7, 1.2e-6], dtype=np.float32)
        probe.inertia = probe_inertia
        clamped_probe = np.maximum(probe_inertia, np.float32(floor))
        has_floor = np.array_equal(probe.inertia, clamped_probe)
        expected = np.maximum(requested, floor) if has_floor else requested
        np.testing.assert_allclose(links[-1].inertia, expected, rtol=1e-6)
        for link in links[1:-1]:
            self.assertAlmostEqual(link.mass, spec['carrier_links']['mass_kg'], places=10)
            self.assertEqual(len(link.get_collision_shapes()), 0)
        for link in links:
            self.assertTrue(link.disable_gravity)
            self.assertEqual(link.linear_damping, 0.)
        self.assertEqual([e.probe_art.get_solver_position_iterations(), e.probe_art.get_solver_velocity_iterations()], [10, 1])
        shape = links[-1].get_collision_shapes()[0]
        self.assertAlmostEqual(shape.get_contact_offset(), .0002, places=9)
        e.scene.step()  # link entity poses are published by the first step
        np.testing.assert_allclose(links[-1].entity.pose.p, e.drive.anchor, atol=1e-7)

    def test_follows_a_target_with_no_force_written(self):
        e = self.e
        target = [a+.002*d for a, d in zip(e.drive.anchor, e.drive.frame[2])]
        e.command_probe_target(target)
        for _ in range(500):
            e.scene.step()
        np.testing.assert_allclose(e.ball_state()['position_m'], target, atol=2e-6)
        np.testing.assert_allclose(e.probe_art.get_qf(), 0., atol=0.)


if __name__ == '__main__':
    unittest.main()
