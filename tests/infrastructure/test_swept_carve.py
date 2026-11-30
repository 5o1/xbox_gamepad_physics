"""Definition-level checks for the Guide swept carve on a synthetic shell (CPU node only)."""
from __future__ import annotations

import importlib.util
import unittest


MISSING = [name for name in ('numpy', 'trimesh', 'manifold3d')
           if importlib.util.find_spec(name) is None]


@unittest.skipIf(bool(MISSING), 'swept-carve checks need: ' + ', '.join(MISSING))
class SweptCarveTest(unittest.TestCase):
    """A 2 mm cap pressed 1 mm into a subdivided 20 x 20 x 4 mm plate."""

    def setUp(self):
        import numpy as np
        import trimesh

        plate = trimesh.creation.box(extents=(0.02, 0.02, 0.004))
        plate.apply_translation((0.0, 0.0, -0.002))
        vertices, faces = trimesh.remesh.subdivide(plate.vertices, plate.faces)
        vertices, faces = trimesh.remesh.subdivide(vertices, faces)
        self.plate = trimesh.Trimesh(np.round(vertices, 9), faces, process=False)
        cap = trimesh.creation.box(extents=(0.002, 0.002, 0.001))
        cap.apply_translation((0.0013, -0.0007, 0.0004))  # overlaps the plate top by 0.1 mm at rest
        self.cap = trimesh.Trimesh(np.round(cap.vertices, 9), cap.faces, process=False)
        self.axis = np.array([0.0, 0.0, -1.0])

    def carve(self):
        from xbox_gamepad_physics.builders.collision_meshbase_auto import swept

        volume, info = swept.sweep(self.cap, self.axis, 0.0, 0.001)
        carved, provenance = swept.carve(self.plate, volume)
        return swept, volume, info, carved, provenance

    def test_carved_plate_is_closed_and_clears_the_whole_travel(self):
        swept, _, info, carved, provenance = self.carve()
        self.assertTrue(carved.is_watertight)
        self.assertEqual(info['copies'], 41)
        gate = swept.completeness(carved, self.cap, self.axis, 0.0, 0.001)
        self.assertLessEqual(gate['max_overlap_volume_m3'], gate['tolerance_m3'])
        # Removed: 2 x 2 mm footprint from the plate top down to 1.1 mm below it.
        self.assertAlmostEqual(provenance['removed_volume_m3'], 0.002 * 0.002 * 0.0011, places=15)

    def test_faces_away_from_the_sweep_survive_byte_identically(self):
        swept, volume, _, carved, _ = self.carve()
        gate = swept.untouched_identity(self.plate, carved, volume)
        self.assertGreater(gate['faces_away_from_sweep'], 0)
        self.assertEqual(gate['unchanged'], gate['faces_away_from_sweep'])

    def test_every_face_records_its_source(self):
        import numpy as np

        _, _, _, carved, provenance = self.carve()
        source = np.asarray(provenance['source_face'])
        kinds = np.asarray(provenance['kind'])
        self.assertEqual(len(source), len(carved.faces))
        self.assertEqual(set(kinds), {'input', 'input_clipped', 'carve_closure'})
        np.testing.assert_array_equal(source < 0, kinds == 'carve_closure')
        gate = provenance['gate_provenance']
        self.assertEqual(gate['input_faces_matching_source'], int((kinds == 'input').sum()))
        self.assertLessEqual(gate['clipped_max_source_plane_distance_m'], gate['plane_tolerance_m'])
        for index in np.nonzero(kinds == 'input')[0]:
            self.assertEqual(sorted(map(tuple, carved.vertices[carved.faces[index]])),
                             sorted(map(tuple, self.plate.vertices[self.plate.faces[source[index]]])))

    def test_a_sweep_that_misses_the_shell_changes_nothing(self):
        from xbox_gamepad_physics.builders.collision_meshbase_auto import swept

        volume, _ = swept.sweep(self.cap, -self.axis, 0.002, 0.001)
        self.assertEqual(swept.carve(self.plate, volume), (None, None))

    def test_concave_button_is_rejected(self):
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto import swept

        left = trimesh.creation.box(extents=(0.002, 0.0005, 0.001))
        right = trimesh.creation.box(extents=(0.0005, 0.002, 0.001))
        ell = trimesh.boolean.union([left, right], engine='manifold')
        with self.assertRaises(ValueError):
            swept.sweep(ell, self.axis, 0.0, 0.001)


if __name__ == '__main__':
    unittest.main()
