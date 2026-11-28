"""Behavioral checks for the opt-in triangle normal method."""
import tempfile
from pathlib import Path
import unittest

try:
    import numpy as np
except ImportError:
    np = None

try:
    from .test_shell_correction_numpy import _fold, _write_glb
except ImportError:
    from test_shell_correction_numpy import _fold, _write_glb


@unittest.skipUnless(np is not None, "NumPy is required for N2t")
class ShellCorrectionN2tTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from xbox_gamepad_physics.builders.shell_correction import normals_numpy
        from xbox_gamepad_physics.builders.shell_correction import glb
        cls.builder, cls.glb = normals_numpy, glb

    def test_triangle_angles_and_exact_position_fans(self):
        upstream = _fold(60)
        points, _, triangles = _fold(30)
        field, report = self.builder.compute_corner_normals(*upstream, points, triangles, method="N2t")
        expected = [0, np.sin(np.radians(15)), np.cos(np.radians(15))]
        np.testing.assert_allclose(field[0, 0], expected, atol=1e-7)
        np.testing.assert_array_equal(field[0, 0], field[1, 1])
        np.testing.assert_array_equal(field[0, 1], field[1, 0])
        self.assertEqual(report["sharp_edges"], 0)
        points, _, triangles = _fold(80)
        field, report = self.builder.compute_corner_normals(*upstream, points, triangles, method="N2t")
        self.assertEqual(report["sharp_edges"], 1)
        np.testing.assert_allclose(field[0], np.tile([0, 0, 1], (3, 1)), atol=1e-7)
        np.testing.assert_allclose(field[1], np.tile([0, np.sin(np.radians(80)), np.cos(np.radians(80))], (3, 1)), atol=1e-7)

    def test_equality_is_sharp_and_orientation_adds_no_sharp_rule(self):
        upstream_points, upstream_normals, upstream_triangles = _fold(60)
        upstream_normals[3:] = [0, 1, 0]
        points, _, triangles = _fold(0)
        _, report = self.builder.compute_corner_normals(upstream_points, upstream_normals, upstream_triangles,
                                                        points, triangles, method="N2t")
        self.assertEqual(report["angle_evidence"]["angle_radians"], 0)
        self.assertEqual(report["sharp_edges"], 1)  # dihedral zero equals fitted theta zero.
        upstream = _fold(60)
        same_direction_points = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0],
                                          [0, 0, 0], [1, 0, 0], [0, 2, 0]], dtype=np.float32)
        triangles = np.arange(6, dtype=np.uint32).reshape(2, 3)
        _, report = self.builder.compute_corner_normals(*upstream, same_direction_points, triangles, method="N2t")
        self.assertEqual(report["orientation_conflicting_interior_edges"], 1)
        self.assertEqual(report["sharp_edges"], 0)

    def test_n2t_ignores_sidecar_and_explicit_n2w_comparison_is_available(self):
        upstream = _fold(60)
        points, _, triangles = _fold(30)
        explicit, report = self.builder.compute_corner_normals(*upstream, points, triangles, method="N2w")
        self.assertEqual(report["normal_method"], "N2w")
        np.testing.assert_allclose(explicit[0, 0], [0, np.sin(np.radians(15)), np.cos(np.radians(15))], atol=2e-6)
        ignored, report = self.builder.compute_corner_normals(*upstream, points, triangles,
                                                             polygon_provenance={"invalid": None}, method="N2t")
        plain, _ = self.builder.compute_corner_normals(*upstream, points, triangles, method="N2t")
        self.assertEqual(ignored.tobytes(), plain.tobytes())
        self.assertEqual(report["polygon_provenance_policy"], "ignored by N2t")
        default, default_report = self.builder.compute_corner_normals(
            *upstream, points, triangles, polygon_provenance={"invalid": None})
        self.assertEqual(default_report["normal_method"], "N2t")
        self.assertEqual(default.tobytes(), plain.tobytes())

    def test_writer_ignores_nonexistent_sidecar_and_preserves_geometry(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, upstream = root/"source.glb", root/"upstream.glb"
            first, second = root/"first.glb", root/"second.glb"
            _write_glb(upstream, *_fold(60))
            _write_glb(source, *_fold(80, duplicate=False), marker=True)
            missing_sidecar = root/"does-not-exist.npz"
            report = self.builder.export_normals(source, upstream, first,
                                                  polygon_provenance=missing_sidecar, method="N2t")
            self.builder.export_normals(source, upstream, second, method="N2t")
            self.assertEqual(first.read_bytes(), second.read_bytes())
            self.assertFalse(missing_sidecar.exists())
            self.assertEqual(report["normal_method"], "N2t")
            before, b0 = self.glb.read(source)
            after, b1 = self.glb.read(first)
            self.assertEqual(b1[:len(b0)], b0)
            self.assertEqual(before["meshes"][1], after["meshes"][1])
            a0, i0 = self.glb.primitive_arrays(before, b0, before["meshes"][0]["primitives"][0])
            a1, i1 = self.glb.primitive_arrays(after, b1, after["meshes"][0]["primitives"][0])
            for key in ("POSITION", "TEXCOORD_0"):
                self.assertEqual(a0[key][i0].tobytes(), a1[key][i1].tobytes())
            self.assertEqual(a0["TANGENT"][i0, 3].tobytes(), a1["TANGENT"][i1, 3].tobytes())


if __name__ == "__main__":
    unittest.main()
