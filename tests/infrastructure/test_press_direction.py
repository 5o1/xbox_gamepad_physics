"""Geometric press-sign rule on synthetic geometry (no asset files)."""
import unittest

try:
    import numpy as np
except ModuleNotFoundError:  # optional build dependency
    np = None


def box(lo, hi):
    """Closed axis-aligned box as (vertices, triangles)."""
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], float)
    f = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                  [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]], int)
    return v, f


@unittest.skipIf(np is None, "numpy is an optional build dependency")
class PressDirectionTest(unittest.TestCase):
    def setUp(self):
        from xbox_gamepad_physics.builders import press_direction
        self.module = press_direction
        self.shell = box((-10., -10., -10.), (10., 10., 0.))
        self.button = box((-1., -1., .1), (1., 1., 1.))

    def test_press_side_meets_shell_and_exposed_side_is_open(self):
        down = self.module.press_sign(*self.button, *self.shell, [0., 0., -1.])
        self.assertEqual(down["sign"], 1)
        self.assertEqual(down["shell_hit_fraction"], {"plus_axis": 1.0, "minus_axis": 0.0})
        up = self.module.press_sign(*self.button, *self.shell, [0., 0., 1.])
        self.assertEqual(up["sign"], -1)

    def test_enclosed_control_is_ambiguous(self):
        enclosed = box((-1., -1., -5.), (1., 1., -4.))
        with self.assertRaises(self.module.AmbiguousPressDirection):
            self.module.press_sign(*enclosed, *self.shell, [0., 0., -1.])

    def test_open_on_both_sides_is_ambiguous(self):
        far = box((30., 30., 30.), (31., 31., 31.))
        with self.assertRaises(self.module.AmbiguousPressDirection):
            self.module.press_sign(*far, *self.shell, [0., 0., -1.])


if __name__ == "__main__":
    unittest.main()
