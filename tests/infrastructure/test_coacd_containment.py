"""A-6 H1 definitions and actual stored-byte containment boundaries; CPU only."""
from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import unittest

MISSING = [name for name in ('numpy', 'scipy', 'trimesh', 'rtree')
           if importlib.util.find_spec(name) is None]


@unittest.skipIf(bool(MISSING), 'H1 needs: ' + ', '.join(MISSING))
class CoacdContainmentTest(unittest.TestCase):
    @staticmethod
    def cube(name='cube', center=None):
        import numpy as np
        import trimesh
        from xbox_gamepad_physics.builders.coacd_containment.core import Hull
        mesh = trimesh.creation.box(extents=[2., 2., 2.])
        vertices = mesh.vertices + (np.zeros(3) if center is None else np.asarray(center))
        return Hull(vertices, mesh.faces, name)

    def test_synthetic_vertex_repair_preserves_count_and_certifies_shipped_bytes(self):
        import numpy as np
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        from xbox_gamepad_physics.builders.coacd_containment.core import gate, obj_bytes, read_hulls
        hull = self.cube()
        vertices = np.vstack([hull.v, [2., 0., 0.]])
        original = obj_bytes([hull])
        first, report = repair_obj(vertices, original)
        second, repeated = repair_obj(vertices, original)
        self.assertEqual(first, second)
        self.assertEqual(report, repeated)
        self.assertFalse(report['baseline']['containment_pass'])
        self.assertTrue(report['stored_output']['containment_pass'])
        self.assertTrue(report['stored_output']['convexity_pass'])
        self.assertEqual(report['changed_hull_ids'], [0])
        self.assertEqual(report['hull_count_change'], 0)
        self.assertEqual(report['repair']['iterations'], 1)
        self.assertAlmostEqual(report['per_hull'][0]['new_volume_m3'], 28. / 3.)
        self.assertAlmostEqual(report['per_hull'][0]['max_outward_growth_m'], 1.)
        self.assertTrue(gate(vertices, read_hulls(first))['containment_pass'])

    def test_passing_input_returns_original_whole_file_bytes(self):
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        from xbox_gamepad_physics.builders.coacd_containment.core import obj_bytes
        hull = self.cube()
        payload = (b'# Preserve this noncanonical comment and CRLF spacing.\r\n' +
                   obj_bytes([hull]).replace(b'v ', b'v  ').replace(b'\n', b'\r\n'))
        output, report = repair_obj(hull.v, payload)
        self.assertIs(output, payload)
        self.assertTrue(report['no_op'])
        self.assertTrue(report['byte_identical_to_input'])
        self.assertEqual(report['changed_hull_ids'], [])
        self.assertEqual(report['total_volume_increase_m3'], 0.)
        self.assertEqual(report['max_surface_displacement_m'], 0.)

    def test_euclidean_assignment_differs_from_smallest_plane_residual(self):
        import numpy as np
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        from xbox_gamepad_physics.builders.coacd_containment.core import obj_bytes
        first, second = self.cube('corner'), self.cube('face', [4.2, 2., 0.])
        vertices = np.vstack([first.v, second.v, [2., 2., 0.]])
        _, report = repair_obj(vertices, obj_bytes([first, second]))
        self.assertEqual(report['baseline']['nearest_hulls_by_plane_rule'], [0])
        self.assertEqual(report['changed_hull_ids'], [1])
        assignment = report['repair']['events'][0]['assignments'][0]
        self.assertAlmostEqual(assignment['euclidean_assignment_distance_m'], 1.2)

    def test_exact_distance_tie_uses_lowest_hull_ordinal(self):
        import numpy as np
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        from xbox_gamepad_physics.builders.coacd_containment.core import obj_bytes
        first, second = self.cube('first'), self.cube('second')
        _, report = repair_obj(np.vstack([first.v, [2., 0., 0.]]), obj_bytes([first, second]))
        self.assertEqual(report['changed_hull_ids'], [0])

    def test_tolerant_plane_gate_is_not_replaced_by_euclidean_coverage(self):
        import numpy as np
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        from xbox_gamepad_physics.builders.coacd_containment.core import TOLERANCE_M, obj_bytes
        hull = self.cube()
        point = np.array([1. + .75 * TOLERANCE_M, 1. + .75 * TOLERANCE_M, 0.])
        self.assertGreater(hull.distances(point)[0], TOLERANCE_M)
        original = obj_bytes([hull])
        output, report = repair_obj(np.vstack([hull.v, point]), original)
        self.assertIs(output, original)
        self.assertTrue(report['stored_output']['containment_pass'])

    def test_invalid_stored_winding_is_rejected_before_publication(self):
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        from xbox_gamepad_physics.builders.coacd_containment.core import Hull, obj_bytes
        hull = self.cube()
        reversed_hull = Hull(hull.v, hull.f[:, [0, 2, 1]], 'reversed')
        with self.assertRaisesRegex(ValueError, 'convexity/signed-volume identity'):
            repair_obj(hull.v, obj_bytes([reversed_hull]))


@unittest.skipIf(bool(MISSING), 'H1 needs: ' + ', '.join(MISSING))
class CoacdContainmentArchiveTest(unittest.TestCase):
    @unittest.skipUnless(os.environ.get('XGP_COACD_CONTAINMENT_ARCHIVE'),
                         'set XGP_COACD_CONTAINMENT_ARCHIVE to the node-only archived vertex-506 case')
    def test_archived_miss_is_repaired_deterministically_with_only_hull_46_grown(self):
        from xbox_gamepad_physics.builders.common_collision import read_obj
        from xbox_gamepad_physics.builders.coacd_containment import repair_obj
        archive = Path(os.environ['XGP_COACD_CONTAINMENT_ARCHIVE'])
        vertices, _ = read_obj(archive / 'meshbase/shell.obj')
        payload = (archive / 'coacd/shell.obj').read_bytes()
        first, report = repair_obj(vertices, payload)
        second, repeated = repair_obj(vertices, payload)
        self.assertEqual(first, second)
        self.assertEqual(report, repeated)
        self.assertEqual(report['baseline']['outside_vertex_ids'], [506])
        self.assertEqual(report['changed_hull_ids'], [46])
        self.assertEqual(report['hull_count_change'], 0)
        self.assertEqual(report['stored_output']['outside_count'], 0)
        self.assertTrue(report['stored_output']['convexity_pass'])
        self.assertAlmostEqual(report['max_surface_displacement_m'], 0.0004017324266365, places=15)


if __name__ == '__main__':
    unittest.main()
