"""Fixture-frame tests and opt-in node comparisons against historical STLs.

Run with XGP_FIXTURE_ROOT pointing to the node fixture directory containing
upstream/, corrected/ and reference/. Set PYTHONPATH to include checkout src
and the read-only scipy installation. Integration skips are explicit.
"""
import itertools
import json
import os
from pathlib import Path
import unittest

import numpy as np

from xbox_gamepad_physics.builders.fixture_stl import geometry_report, transform_to_table


def triangle_match(actual, reference):
    """Match triangle centroids, then minimize over all corner permutations."""
    from scipy.spatial import cKDTree
    distances, indices = cKDTree(reference.mean(axis=1)).query(actual.mean(axis=1))
    errors = np.stack([
        np.linalg.norm(actual - reference[indices][:, permutation, :], axis=2).max(axis=1)
        for permutation in itertools.permutations(range(3))]).min(axis=0)
    return {"triangles_actual": len(actual), "triangles_reference": len(reference),
            "unique_matches": len(np.unique(indices)),
            "maximum_centroid_distance_mm": float(distances.max()),
            "maximum_vertex_distance_mm": float(errors.max()),
            "mean_triangle_maximum_vertex_distance_mm": float(errors.mean()),
            "triangles_over_1e_4_mm": int((errors > 1e-4).sum())}, indices


def _surface_distances(points, target):
    """Exact nearest-triangle distances, chunked to limit node memory use."""
    import trimesh
    # closest_point_naive needs no optional rtree dependency. This only runs
    # in the opt-in comparison on the compute node, never in the STL builder.
    return np.concatenate([trimesh.proximity.closest_point_naive(target, chunk)[1]
                           for chunk in np.array_split(points, max(1, (len(points) + 63) // 64))])


def compare_fixture_gate_results(root):
    """Return G2 and symmetric vertex-to-surface G3 evidence in both pad regions."""
    import trimesh
    from scipy.spatial import cKDTree
    root = Path(root)
    upstream = trimesh.load(root / "upstream/controller_assembly.stl", process=False)
    shell_upstream = trimesh.load(root / "upstream/controller_shell.stl", process=False)
    reference = trimesh.load(root / "reference/controller_v0_original.stl", process=False)
    g2, _ = triangle_match(upstream.triangles, reference.triangles)
    # v10b is move-only with v0's triangle order. Identify the shell's original
    # face set geometrically from the separately exported upstream shell.
    _, shell_indices = cKDTree(reference.triangles_center).query(shell_upstream.triangles_center)
    if len(np.unique(shell_indices)) != len(shell_upstream.faces):
        raise ValueError("Reference v0 shell triangle correspondence is not one-to-one")
    v10b = trimesh.load(root / "reference/controller_v10b_shellonly.stl", process=False)
    reference_shell = trimesh.Trimesh(v10b.vertices, v10b.faces[shell_indices], process=False)
    corrected = trimesh.load(root / "corrected/controller_shell.stl", process=False)
    table = np.asarray(json.loads((root / "corrected/report.json").read_text())["table_from_pad_mm"])
    result = {"G2": g2, "G3": {"definition": "symmetric unique-vertex to nearest triangle-surface distance; table vertices classified by pad y < -12 mm, no rigid alignment"}}
    for label, source_mesh, target_mesh in (("corrected_to_v10b", corrected, reference_shell),
                                            ("v10b_to_corrected", reference_shell, corrected)):
        points = np.unique(source_mesh.triangles.reshape(-1, 3), axis=0)
        pad = (points - table[:3, 3]) @ table[:3, :3]
        distances = _surface_distances(points, target_mesh)
        result["G3"][label] = {}
        for region, select in (("bottom_end_pad_y_lt_minus12", pad[:, 1] < -12),
                               ("outside_bottom_end_pad_y_ge_minus12", pad[:, 1] >= -12)):
            values = distances[select]
            result["G3"][label][region] = {"vertices": int(select.sum()),
                "max_mm": float(values.max()), "mean_mm": float(values.mean()),
                "rms_mm": float(np.sqrt(np.mean(values ** 2))),
                "p95_mm": float(np.quantile(values, 0.95))}
    return result


class FixtureFrameTests(unittest.TestCase):
    def test_scale_then_rigid_table_transform_in_mm(self):
        angle = np.pi / 4
        c, s = np.cos(angle), np.sin(angle)
        table = np.array([[1, 0, 0, 0], [0, c, -s, -53.43777728385044],
                          [0, s, c, 220.66086534926922], [0, 0, 0, 1]])
        points = np.array([[0., 0., 0.], [1., 2., 3.]])
        actual = transform_to_table(points, .056, table)
        expected = np.array([[0, -53.43777728385044, 220.66086534926922],
                             [56, (112 - 168) / np.sqrt(2) - 53.43777728385044,
                              (112 + 168) / np.sqrt(2) + 220.66086534926922]])
        np.testing.assert_allclose(actual, expected, atol=1e-12)
        recovered_pad_mm = (actual - table[:3, 3]) @ table[:3, :3]
        np.testing.assert_allclose(recovered_pad_mm, points * 56, atol=1e-12)

    def test_topology_report_welds_uv_seams_without_repair(self):
        # A tetrahedron represented as disconnected triangle corners remains
        # geometrically watertight once exact-position UV duplicates are welded.
        vertices = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        faces = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])
        corners = vertices[faces].reshape(-1, 3)
        report = geometry_report(corners, np.arange(12).reshape(-1, 3))
        self.assertTrue(report["watertight"])
        self.assertEqual(report["open_edge_count"], 0)
        report = geometry_report(corners[:9], np.arange(9).reshape(-1, 3))
        self.assertFalse(report["watertight"])
        self.assertEqual(report["open_edge_count"], 3)

    @unittest.skipUnless(os.environ.get("XGP_FIXTURE_ROOT"), "set XGP_FIXTURE_ROOT for historical node STL comparison")
    def test_upstream_reproduces_v0_triangle_vertices(self):
        import trimesh
        root = Path(os.environ["XGP_FIXTURE_ROOT"])
        actual = trimesh.load(root / "upstream/controller_assembly.stl", process=False)
        expected = trimesh.load(root / "reference/controller_v0_original.stl", process=False)
        report, _ = triangle_match(actual.triangles, expected.triangles)
        self.assertEqual(report["triangles_actual"], report["triangles_reference"])
        self.assertEqual(report["unique_matches"], report["triangles_actual"])
        self.assertLessEqual(report["maximum_vertex_distance_mm"], 1e-4)


if __name__ == "__main__":
    if "--gate-report" in os.sys.argv:
        position = os.sys.argv.index("--gate-report")
        root, destination = map(Path, os.sys.argv[position + 1:])
        destination.write_text(json.dumps(compare_fixture_gate_results(root), indent=2) + "\n")
    else:
        unittest.main()
