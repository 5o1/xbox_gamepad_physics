"""A-4/A-5 definition-level checks for the MIT P1e repair (CPU node only)."""
from __future__ import annotations

import importlib.util
import unittest


MISSING = [name for name in ('numpy', 'trimesh', 'scipy')
           if importlib.util.find_spec(name) is None]


@unittest.skipIf(bool(MISSING), 'P1e checks need: ' + ', '.join(MISSING))
class MinimumAreaFixtureTest(unittest.TestCase):
    """The six fixed controls recorded in A's synthetic_checks.json."""

    def square(self):
        import numpy as np
        return np.array([[0., 0., 0.], [1., 0., 0.],
                         [1., 1., 0.], [0., 1., 0.]])

    def test_square_minimum_area_and_lowest_split_exact_tie(self):
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto.repair import minimum_area_triangulation

        faces, info = minimum_area_triangulation(self.square(), [0, 1, 2, 3], set())
        np.testing.assert_array_equal(faces, [[0, 1, 3], [1, 2, 3]])
        self.assertEqual(info['minimum_area_m2'], 1.)

    def test_existing_diagonal_forces_the_other_square_triangulation(self):
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto.repair import minimum_area_triangulation

        faces, info = minimum_area_triangulation(self.square(), [0, 1, 2, 3], {(1, 3)})
        np.testing.assert_array_equal(faces, [[0, 2, 3], [0, 1, 2]])
        self.assertEqual(info['minimum_area_m2'], 1.)

    def test_both_existing_diagonals_are_infeasible_without_fallback(self):
        from xbox_gamepad_physics.builders.collision_meshbase_auto.repair import minimum_area_triangulation

        faces, info = minimum_area_triangulation(self.square(), [0, 1, 2, 3], {(0, 2), (1, 3)})
        self.assertIsNone(faces)
        self.assertIsNone(info['minimum_area_m2'])
        self.assertTrue(info['failure'])

    def test_nonplanar_quad_matches_exhaustive_two_diagonal_minimum(self):
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto.repair import minimum_area_triangulation

        vertices = self.square()
        vertices[2, 2] = 1.
        faces, info = minimum_area_triangulation(vertices, [0, 1, 2, 3], set())

        def area(triangles):
            points = vertices[np.asarray(triangles)]
            return float((np.linalg.norm(np.cross(points[:, 1] - points[:, 0],
                                                   points[:, 2] - points[:, 0]), axis=1) * .5).sum())

        exhaustive = min(area([[0, 1, 3], [1, 2, 3]]), area([[0, 1, 2], [0, 2, 3]]))
        # This is an arithmetic comparison on a unit fixture, not a mesh tolerance.
        arithmetic_bound = 64 * np.finfo(np.float64).eps * max(exhaustive, 1.)
        self.assertLessEqual(abs(area(faces) - exhaustive), arithmetic_bound)
        self.assertLessEqual(abs(info['minimum_area_m2'] - exhaustive), arithmetic_bound)

    def test_exact_duplicate_coordinate_triangle_is_inadmissible(self):
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto.repair import minimum_area_triangulation

        vertices = np.array([[0., 0., 0.], [1., 0., 0.], [0., 0., 0.]])
        faces, info = minimum_area_triangulation(vertices, [0, 1, 2], set())
        self.assertIsNone(faces)
        self.assertTrue(info['failure'])

    def test_missing_face_tetra_closes_with_opposite_winding_and_repeat_bytes(self):
        import numpy as np
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import obj_bytes
        from xbox_gamepad_physics.builders.collision_meshbase_auto.repair import repair
        from xbox_gamepad_physics.builders.collision_meshbase_auto.validity import validate_component

        vertices = np.array([[0., 0., 0.], [1., 0., 0.],
                             [0., 1., 0.], [0., 0., 1.]])
        # The retained directed boundary is 0 -> 2 -> 3 -> 0. Its patch must reverse it.
        faces = np.array([[0, 2, 1], [0, 1, 3], [1, 2, 3]])
        mesh = trimesh.Trimesh(vertices, faces, process=False)
        first, first_info = repair(mesh)
        second, _ = repair(mesh)
        metric = validate_component('tetra-fixture', first)
        self.assertEqual((len(first.vertices), len(first.faces)), (4, 4))
        self.assertTrue(first.is_watertight and first.is_winding_consistent)
        self.assertAlmostEqual(first.volume, 1 / 6, places=15)
        self.assertEqual(metric['self_intersections'], 0)
        self.assertEqual(obj_bytes(first), obj_bytes(second))
        self.assertEqual({tuple(point) for point in first.vertices},
                         {tuple(point) for point in vertices})
        if 'final_face_input_source' in first_info:
            source = np.asarray(first_info['final_face_input_source'])
            patches = np.asarray(first_info['final_face_patch_id'])
            self.assertTrue(np.all((source >= 0) ^ (patches >= 0)))
            self.assertEqual(int(np.count_nonzero(source >= 0)), 3)
            self.assertEqual(int(np.count_nonzero(patches >= 0)), 1)


@unittest.skipIf(bool(MISSING), 'P1e checks need: ' + ', '.join(MISSING))
class P1eSerializedGateTest(unittest.TestCase):
    def test_scalar_quantization_and_obj_float64_bytes_are_idempotent(self):
        import numpy as np
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import obj_bytes, quantize

        vertices = np.array([[-.0000000004, .1234567895, -.2345678915],
                             [1.0000000005, -.0000000005, 0.],
                             [.0000000005, .9999999995, -.0000000000]])
        mesh = trimesh.Trimesh(vertices, [[0, 1, 2]], process=False)
        first, second = quantize(mesh), quantize(quantize(mesh))
        expected = np.array([[round(float(value), 9) for value in row] for row in vertices], dtype=np.float64)
        self.assertEqual(first.vertices.tobytes(), expected.tobytes())
        self.assertEqual(first.vertices.tobytes(), second.vertices.tobytes())
        self.assertEqual(first.faces.tobytes(), second.faces.tobytes())
        payload = obj_bytes(first)
        parsed = np.asarray([[float(token) for token in line.split()[1:4]]
                             for line in payload.decode('ascii').splitlines() if line.startswith('v ')])
        self.assertEqual(first.vertices.tobytes(), parsed.tobytes())
        reparsed = trimesh.Trimesh(parsed, first.faces.copy(), process=False)
        self.assertEqual(obj_bytes(reparsed), payload)
        self.assertTrue(np.signbit(parsed[0, 0]), 'signed zero must survive the shipped-byte gate')

    def test_sat_matches_frozen_crossing_coplanar_and_shared_id_semantics(self):
        from tests.infrastructure.checkout import require_checkout

        require_checkout("assets/xbox_one_s/resource_versions.json")
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto.validity import self_crossings
        from tests.infrastructure.test_collision_meshbase_asset import _self_crossings

        vertices = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.],
                             [.25, .25, -1.], [.25, .25, 1.], [.75, .25, 0.],
                             [1., 0., 0.], [2., 0., 0.], [1., 1., 0.],
                             [5., 5., 0.], [6., 5., 0.], [5., 6., 0.]])
        faces = np.array([[0, 1, 2], [3, 4, 5], [6, 7, 8], [9, 10, 11], [0, 3, 4]])
        expected = _self_crossings(vertices, faces)
        self.assertIn((0, 1), expected)
        self.assertIn((0, 2), expected)
        self.assertNotIn((0, 4), expected, 'shared vertex IDs are exempt in the frozen SAT')
        self.assertEqual(self_crossings(vertices, faces), expected)

    def test_invalid_meshes_are_rejected(self):
        import numpy as np
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto.validity import validate_component

        vertices = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        faces = np.array([[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]])
        validate_component('closed-control', trimesh.Trimesh(vertices, faces, process=False))
        nonfinite = vertices.copy()
        nonfinite[0, 0] = np.nan
        pinched_vertices = np.vstack((vertices, -vertices[1:]))
        opposite = np.where(faces == 0, 0, faces + 3)[:, ::-1]
        cases = {
            'empty': trimesh.Trimesh(vertices, np.empty((0, 3), dtype=int), process=False),
            'open': trimesh.Trimesh(vertices, faces[:-1], process=False),
            'inward': trimesh.Trimesh(vertices, faces[:, ::-1], process=False),
            'nonfinite': trimesh.Trimesh(nonfinite, faces, process=False),
            'pinched-vertex': trimesh.Trimesh(pinched_vertices, np.vstack((faces, opposite)), process=False),
        }
        for name, mesh in cases.items():
            with self.subTest(mesh=name), self.assertRaises(RuntimeError):
                validate_component(name, mesh)


if __name__ == '__main__':
    unittest.main()
