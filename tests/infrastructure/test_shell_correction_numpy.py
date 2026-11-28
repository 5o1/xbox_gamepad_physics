"""Behavioral checks for the pure NumPy shell normal/record boundary."""
import copy
import json
import struct
import tempfile
from pathlib import Path
import unittest

try:
    import numpy as np
except ImportError:
    np = None


def _fold(degrees, duplicate=True):
    angle = np.radians(degrees)
    points = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0],
                       [0, -np.cos(angle), np.sin(angle)]], dtype=np.float32)
    indices = np.array([[0, 1, 2], [1, 0, 3]], dtype=np.uint32)
    if duplicate:
        points = points[indices].reshape(-1, 3)
        indices = np.arange(6, dtype=np.uint32).reshape(2, 3)
    normals = np.tile(np.array([0, 0, 1], dtype=np.float32), (len(points), 1))
    return points, normals, indices


def _write_glb(path, points, normals, indices, *, marker=False):
    document = {"asset": {"version": "2.0"}, "buffers": [{"byteLength": 0}],
                "bufferViews": [], "accessors": [], "meshes": [],
                "nodes": [{"mesh": 0}], "scenes": [{"nodes": [0]}], "scene": 0,
                "materials": [{"name": "unchanged paint"}], "extras": {"untouched": "metadata"}}
    binary = bytearray()

    def accessor(values, kind, component):
        values = np.ascontiguousarray(values)
        binary.extend(b"\0"*((-len(binary)) % 4))
        offset = len(binary)
        binary.extend(values.tobytes())
        document["bufferViews"].append({"buffer": 0, "byteOffset": offset,
                                       "byteLength": values.nbytes})
        document["accessors"].append({"bufferView": len(document["bufferViews"])-1,
                                      "componentType": component, "count": len(values), "type": kind})
        return len(document["accessors"])-1

    tangent = np.tile(np.array([0, 1, 1, 1], dtype=np.float32), (len(points), 1))
    tangent[0] = [0, 0, 0, -1]
    attributes = {"POSITION": accessor(points, "VEC3", 5126),
                  "NORMAL": accessor(normals, "VEC3", 5126),
                  "TANGENT": accessor(tangent, "VEC4", 5126),
                  "TEXCOORD_0": accessor(np.zeros((len(points), 2), dtype=np.float32), "VEC2", 5126)}
    index = accessor(indices.reshape(-1, 1), "SCALAR", 5125)
    document["accessors"][index].update(min=[int(indices.min())], max=[int(indices.max())])
    document["meshes"].append({"name": "Controller Body", "primitives": [
        {"attributes": attributes, "indices": index, "material": 0}]})
    if marker:
        marker_points = np.array([[10, 0, 0], [11, 0, 0], [10, 1, 0]], dtype=np.float32)
        document["meshes"].append({"name": "Other part", "primitives": [{
            "attributes": {"POSITION": accessor(marker_points, "VEC3", 5126)},
            "indices": accessor(np.array([[0], [1], [2]], dtype=np.uint32), "SCALAR", 5125)}]})
        document["nodes"].append({"mesh": 1})
        document["scenes"][0]["nodes"].append(1)
    binary.extend(b"protected source bytes")
    binary.extend(b"\0"*((-len(binary)) % 4))
    document["buffers"][0]["byteLength"] = len(binary)
    encoded = json.dumps(document, separators=(",", ":")).encode()
    encoded += b" "*((-len(encoded)) % 4)
    path.write_bytes(struct.pack("<III", 0x46546C67, 2, 28+len(encoded)+len(binary))
                     +struct.pack("<II", len(encoded), 0x4E4F534A)+encoded
                     +struct.pack("<II", len(binary), 0x004E4942)+binary)


@unittest.skipUnless(np is not None, "NumPy is required for shell normal builders")
class ShellCorrectionNumpyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from xbox_gamepad_physics.builders.shell_correction import normals_numpy
        from xbox_gamepad_physics.builders.shell_correction import glb
        cls.builder, cls.glb = normals_numpy, glb

    def test_angle_is_fitted_from_upstream_and_duplicate_seam_is_smooth(self):
        angles = []
        for degrees in (20, 60):
            p, n, i = _fold(degrees)
            angle, _ = self.builder.derive_smoothing_angle(p, n, i)
            self.assertAlmostEqual(np.degrees(angle), degrees, delta=2e-4)
            angles.append(angle)
        self.assertGreater(angles[1], angles[0])
        upstream = _fold(60)
        p, _, i = _fold(30)
        original_points, original_indices = p.copy(), i.copy()
        field, report = self.builder.compute_corner_normals(*upstream, p, i, method="N2w")
        np.testing.assert_array_equal(field[0, 0], field[1, 1])
        np.testing.assert_array_equal(field[0, 1], field[1, 0])
        np.testing.assert_allclose(field[0, 0], [0, np.sin(np.radians(15)), np.cos(np.radians(15))], atol=2e-6)
        np.testing.assert_array_equal(p, original_points)
        np.testing.assert_array_equal(i, original_indices)
        self.assertEqual(report["interior_edges"], 1)
        shifted = p.copy()
        shifted[3:5, 0] += np.float32(1e-6)
        distinct, report = self.builder.compute_corner_normals(*upstream, shifted, i, method="N2w")
        self.assertEqual(report["interior_edges"], 0)
        self.assertGreater(float(np.linalg.norm(distinct[0, 0]-distinct[1, 1])), 0.1)

    def test_nonplanar_polygon_provenance_and_exact_binding(self):
        upstream = _fold(60)
        p = np.array([[0, 0, 0], [1, 0, 0], [1, 1, .25], [0, 1, 0]], dtype=np.float32)
        i = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.uint32)
        provenance = {"polygon_corner_positions": p.copy(), "polygon_offsets": np.array([0, 4]),
                      "triangle_corner_to_polygon_corner": i.copy()}
        polygon, _ = self.builder.compute_corner_normals(*upstream, p, i, polygon_provenance=provenance, method="N2w")
        np.testing.assert_allclose(polygon.reshape(-1, 3), np.tile(polygon[0, 0], (6, 1)), atol=1e-7)
        triangle, _ = self.builder.compute_corner_normals(*upstream, p, i, method="N2w")
        self.assertGreater(float(np.max(np.linalg.norm(polygon-triangle, axis=2))), .01)
        bad = {key: value.copy() for key, value in provenance.items()}
        bad["polygon_corner_positions"][0, 0] = np.float32(1e-8)
        with self.assertRaisesRegex(ValueError, "positions exactly"):
            self.builder.compute_corner_normals(*upstream, p, i, polygon_provenance=bad, method="N2w")

    def test_writer_splits_records_and_preserves_protected_source_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            upstream, source = root/"upstream.glb", root/"source.glb"
            first, second = root/"first.glb", root/"second.glb"
            _write_glb(upstream, *_fold(60))
            _write_glb(source, *_fold(80, duplicate=False), marker=True)
            before_file = source.read_bytes()
            report = self.builder.export_normals(source, upstream, first, method="N2w")
            self.builder.export_normals(source, upstream, second, method="N2w")
            self.assertEqual(first.read_bytes(), second.read_bytes())
            self.assertEqual(source.read_bytes(), before_file)
            self.assertGreater(report["added_vertex_records"], 0)
            j0, b0 = self.glb.read(source)
            j1, b1 = self.glb.read(first)
            self.assertEqual(b1[:len(b0)], b0)
            self.assertEqual(j1["meshes"][1], j0["meshes"][1])
            a0, i0 = self.glb.primitive_arrays(j0, b0, j0["meshes"][0]["primitives"][0])
            a1, i1 = self.glb.primitive_arrays(j1, b1, j1["meshes"][0]["primitives"][0])
            for key in ("POSITION", "TEXCOORD_0"):
                self.assertEqual(a0[key][i0].tobytes(), a1[key][i1].tobytes())
            self.assertEqual(a0["TANGENT"][i0, 3].tobytes(), a1["TANGENT"][i1, 3].tobytes())
            n = a1["NORMAL"][i1].reshape(-1, 3).astype(float)
            t = a1["TANGENT"][i1, :3].reshape(-1, 3).astype(float)
            self.assertLess(float(np.max(np.abs(np.sum(n*t, axis=1)))), 1e-6)
            np.testing.assert_allclose(np.linalg.norm(t, axis=1), 1, atol=1e-6)
            self.assertGreater(report["tangent_compatibility"]["fallback_corner_count"], 0)
            restored = copy.deepcopy(j1)
            restored["meshes"][0]["primitives"][0] = copy.deepcopy(j0["meshes"][0]["primitives"][0])
            restored["bufferViews"] = restored["bufferViews"][:len(j0["bufferViews"])]
            restored["accessors"] = restored["accessors"][:len(j0["accessors"])]
            restored["buffers"] = copy.deepcopy(j0["buffers"])
            self.assertEqual(restored, j0)


if __name__ == "__main__":
    unittest.main()
