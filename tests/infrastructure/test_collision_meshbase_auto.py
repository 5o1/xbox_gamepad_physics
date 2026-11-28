"""Boundary checks for direct-input collision generation (run on the CPU node)."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest


MISSING = [name for name in ("numpy", "trimesh", "scipy")
           if importlib.util.find_spec(name) is None]


@unittest.skipIf(bool(MISSING), "automatic meshbase checks need: " + ", ".join(MISSING))
class AutomaticMeshbaseTest(unittest.TestCase):
    def test_preprocessing_uses_transitive_weld_and_removes_exact_duplicate_faces(self):
        import numpy as np
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto import preprocess

        triangle = np.array([[0, 0, 0], [.01, 0, 0], [0, .01, 0]])
        # Endpoints exceed 1 um, but their two 0.75 um links form one weld set.
        vertices = np.vstack([triangle + [shift, 0, 0] for shift in (0, .75e-6, 1.5e-6)])
        mesh = trimesh.Trimesh(vertices, np.arange(9).reshape(-1, 3), process=False)
        first, second = preprocess(mesh), preprocess(mesh)
        np.testing.assert_array_equal(first.vertices, triangle)
        np.testing.assert_array_equal(first.faces, [[0, 1, 2]])
        self.assertEqual(first.vertices.tobytes(), second.vertices.tobytes())
        self.assertEqual(first.faces.tobytes(), second.faces.tobytes())

    def test_keycap_selection_uses_capped_volume_rather_than_surface_area(self):
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto import select_components

        keycap = trimesh.creation.box(extents=(.01, .01, .01))
        decoration = trimesh.creation.box(extents=(.1, .1, 1e-5))
        decoration.apply_translation([1, 0, 0])
        self.assertGreater(decoration.area, keycap.area)
        self.assertGreater(keycap.volume, decoration.volume)
        selected, _ = select_components({"a": trimesh.util.concatenate([decoration, keycap])})
        self.assertAlmostEqual(selected["a"][0].volume, keycap.volume)
        self.assertLess(abs(float(selected["a"][0].centroid[0])), .02)

    def test_loader_reads_all_strided_primitives_in_document_order(self):
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto import load_part

        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            vertices = [(1, 2, 3), (4, 5, 6), (7, 8, 9),
                        (11, 12, 13), (14, 15, 16), (17, 18, 19)]
            raw = b"HEAD" + b"".join(struct.pack("<ffff", *v, -999) for v in vertices)
            raw += struct.pack("<HHH", 0, 1, 2)
            (root / "part.bin").write_bytes(raw)
            document = {
                "nodes": [{"mesh": 0, "name": "part"}],
                "buffers": [{"uri": "part.bin", "byteLength": len(raw)}],
                "bufferViews": [
                    {"buffer": 0, "byteOffset": 4, "byteLength": 96, "byteStride": 16},
                    {"buffer": 0, "byteOffset": 100, "byteLength": 6}],
                "accessors": [
                    {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                    {"bufferView": 0, "byteOffset": 48, "componentType": 5126,
                     "count": 3, "type": "VEC3"},
                    {"bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR"}],
                "meshes": [{"primitives": [
                    {"attributes": {"POSITION": 0}, "indices": 2},
                    {"attributes": {"POSITION": 1}, "indices": 2, "mode": 4}]}],
            }
            (root / "part.gltf").write_text(json.dumps(document))
            mesh = load_part(root, {"file": "part.gltf", "name": "part"}, .002)
            expected = np.array([(x, -z, y) for x, y, z in vertices]) * .002
            np.testing.assert_array_equal(mesh.vertices, expected)
            np.testing.assert_array_equal(mesh.faces, [[0, 1, 2], [3, 4, 5]])
            document["meshes"][0]["primitives"][1]["mode"] = 1
            (root / "part.gltf").write_text(json.dumps(document))
            with self.assertRaises((ValueError, RuntimeError)):
                load_part(root, {"file": "part.gltf", "name": "part"}, .002)

    def test_validity_rejects_open_inward_and_pinched_vertex(self):
        import numpy as np
        import trimesh
        from xbox_gamepad_physics.builders.collision_meshbase_auto import validate_component

        tetrahedron = trimesh.Trimesh(
            [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]],
            [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]], process=False)
        validate_component("fixture", tetrahedron)
        with self.assertRaises(RuntimeError):
            validate_component("open", trimesh.Trimesh(tetrahedron.vertices,
                               tetrahedron.faces[:-1], process=False))
        with self.assertRaises(RuntimeError):
            validate_component("inward", trimesh.Trimesh(tetrahedron.vertices,
                               tetrahedron.faces[:, ::-1], process=False))
        # Two closed fans meet at one vertex: edge incidence alone cannot reject it.
        vertices = np.vstack((tetrahedron.vertices, -tetrahedron.vertices[1:]))
        second_faces = np.where(tetrahedron.faces == 0, 0, tetrahedron.faces + 3)[:, ::-1]
        pinched = trimesh.Trimesh(vertices, np.vstack((tetrahedron.faces, second_faces)), process=False)
        with self.assertRaises(RuntimeError):
            validate_component("pinched", pinched)

    def test_sat_matches_frozen_semantics_for_crossing_and_coplanar_touch(self):
        import numpy as np
        from xbox_gamepad_physics.builders.collision_meshbase_auto.validity import self_crossings
        from tests.infrastructure.test_collision_meshbase_asset import _self_crossings

        vertices = np.array([
            [0, 0, 0], [1, 0, 0], [0, 1, 0],
            [.25, .25, -1], [.25, .25, 1], [.75, .25, 0],
            [1, 0, 0], [2, 0, 0], [1, 1, 0],
            [5, 5, 0], [6, 5, 0], [5, 6, 0]], dtype=float)
        faces = np.arange(12).reshape(-1, 3)
        expected = _self_crossings(vertices, faces)
        self.assertIn((0, 1), expected)
        self.assertIn((0, 2), expected)
        self.assertEqual(self_crossings(vertices, faces), expected)


if __name__ == "__main__":
    unittest.main()
