"""Topology acceptance and the original MIT P1 route; execute on the node only.

The CLI creates a sim_visual-equivalent body from frame-zero evaluated geometry,
loads it with Session A's unchanged all-primitives loader and runs its P1 route.
It never copies Session A's implementation or supplies source face labels.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import traceback
import unittest

import numpy as np
import trimesh
from scipy.spatial import cKDTree


def minimum_triangle_heights(vertices, faces):
    triangles = np.asarray(vertices)[np.asarray(faces)]
    sides = np.linalg.norm(np.roll(triangles, -1, axis=1) - triangles, axis=2)
    area2 = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                    triangles[:, 2] - triangles[:, 0]), axis=1)
    return np.divide(area2, sides.max(axis=1), out=np.zeros(len(triangles)),
                     where=sides.max(axis=1) > 0)


def welded_geometry(vertices, faces, tolerance_mm, return_mapping=False):
    """Exact equality or A's transitive Euclidean weld, lowest-index representative."""
    vertices = np.asarray(vertices, dtype=np.float64)
    parent = np.arange(len(vertices))

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return int(index)

    if tolerance_mm == 0:
        _, first, inverse = np.unique(vertices, axis=0, return_index=True, return_inverse=True)
        representatives = first[inverse]
    else:
        for a, b in sorted(cKDTree(vertices).query_pairs(tolerance_mm)):
            a, b = root(a), root(b)
            parent[max(a, b)] = min(a, b)
        representatives = np.array([root(index) for index in range(len(vertices))])
    used, inverse = np.unique(representatives, return_inverse=True)
    result = vertices[used], inverse[np.asarray(faces)]
    return (*result, inverse) if return_mapping else result


def boundary_measurement(vertices, faces, weld_mm=0, filter_height_mm=None):
    """Measure raw and optionally P1-style filtered boundary graphs, in pad mm."""
    vertices, faces = welded_geometry(vertices, faces, weld_mm)
    mesh = trimesh.Trimesh(vertices, faces, process=False)
    before_faces = len(faces)
    removed = []
    if filter_height_mm is not None:
        keep = mesh.nondegenerate_faces(height=filter_height_mm)
        removed = np.flatnonzero(~keep).tolist()
        mesh.update_faces(keep)
        mesh.update_faces(mesh.unique_faces())
        vertices, faces = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    edges = np.sort(np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]])), axis=1)
    unique, counts = np.unique(edges, axis=0, return_counts=True)
    boundary = unique[counts == 1]
    boundary_vertices, degrees = np.unique(boundary, return_counts=True)
    branch = boundary_vertices[degrees > 2]
    return {"weld_mm": weld_mm, "filter_height_mm": filter_height_mm,
            "triangles_before_filter": before_faces, "triangles": len(faces),
            "removed_degenerate_face_indices": removed,
            "boundary_edges": len(boundary), "nonmanifold_edges": int((counts > 2).sum()),
            "boundary_degree_histogram": {str(int(k)): int(v) for k, v in zip(*np.unique(degrees, return_counts=True))},
            "branched_boundary_vertices": len(branch),
            "branched_coordinates_mm": vertices[branch].tolist(),
            "boundary_edge_coordinates_mm": vertices[boundary].tolist()}


def audit_body_geometry(mesh):
    """Use both exact/1um welds before and after the original 10nm height filter."""
    vertices = np.asarray(mesh.vertices) * 1000.0
    faces = np.asarray(mesh.faces)
    result = {}
    for label, tolerance in (("exact", 0), ("1um", .001)):
        result[label] = boundary_measurement(vertices, faces, tolerance)
        result[label + "_p1_height_filter"] = boundary_measurement(vertices, faces, tolerance, 1e-5)
    heights = minimum_triangle_heights(vertices, faces)
    result["minimum_height_mm"] = float(heights.min())
    result["triangles_below_cleanup_height"] = int((heights < 1e-5).sum())
    exact_vertices, exact_faces, exact_map = welded_geometry(vertices, faces, 0, True)
    near_vertices, near_faces, near_map = welded_geometry(vertices, faces, .001, True)

    def open_edges(face_array):
        edges = np.sort(np.concatenate((face_array[:, [0, 1]], face_array[:, [1, 2]],
                                         face_array[:, [2, 0]])), axis=1)
        unique, counts = np.unique(edges, axis=0, return_counts=True)
        return unique[counts == 1]

    exact_to_near = np.empty(len(exact_vertices), dtype=np.int64)
    exact_to_near[exact_map] = near_map
    near_boundary = {tuple(edge) for edge in open_edges(near_faces)}
    cancelled = []
    for edge in open_edges(exact_faces):
        mapped = tuple(sorted(exact_to_near[edge]))
        if mapped not in near_boundary:
            cancelled.append({"exact_edge_coordinates_mm": exact_vertices[edge].tolist(),
                              "mapped_1um_edge_coordinates_mm": near_vertices[list(mapped)].tolist(),
                              "mapped_to_single_vertex": bool(mapped[0] == mapped[1])})
    result["exact_boundary_edges_absent_after_1um_weld"] = cancelled
    return result


def create_sim_visual_equivalent(source, kinematics, blender, output):
    """Evaluate with the existing fixture worker, emit its body in native glTF Y-up."""
    from xbox_gamepad_physics.builders import fixture_stl
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix=".equivalent-", dir=output) as scratch:
        scratch = Path(scratch)
        command = [str(blender), "-b", "--python-exit-code", "1", "--python", fixture_stl.__file__,
                   "--", "--worker", str(Path(source).resolve()), str(scratch)]
        with (output / "blender.log").open("w") as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
        records = json.loads((scratch / "parts.json").read_text())
        part = next(part for part in records["parts"] if part["name"] == "Controller Body")
        with np.load(scratch / "parts.npz") as arrays:
            vertices = arrays[f"vertices_{part['array_index']}"]
            faces = arrays[f"faces_{part['array_index']}"]
        # The fixture worker returns Blender world pad Z-up, before metric scale.
        positions = np.column_stack((vertices[:, 0], vertices[:, 2], -vertices[:, 1])).astype("<f4")
        indices = faces.astype("<u4")
        data = positions.tobytes() + indices.tobytes()
        (output / "shell.bin").write_bytes(data)
        name = "Controller Body_topology_equivalent"
        document = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
                    "nodes": [{"mesh": 0, "name": name}],
                    "meshes": [{"name": name, "primitives": [{"attributes": {"POSITION": 0}, "indices": 1, "mode": 4}]}],
                    "buffers": [{"uri": "shell.bin", "byteLength": len(data)}],
                    "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": positions.nbytes},
                                    {"buffer": 0, "byteOffset": positions.nbytes, "byteLength": indices.nbytes}],
                    "accessors": [{"bufferView": 0, "componentType": 5126, "count": len(positions), "type": "VEC3",
                                   "min": positions.min(axis=0).astype(float).tolist(), "max": positions.max(axis=0).astype(float).tolist()},
                                  {"bufferView": 1, "componentType": 5125, "count": indices.size, "type": "SCALAR"}]}
        (output / "shell.gltf").write_text(json.dumps(document, indent=2) + "\n")
    scale = json.loads(Path(kinematics).read_text())["visual"]["meters_per_native_unit"]
    part = {"file": "shell.gltf", "name": name}
    (output / "input.json").write_text(json.dumps({"source": str(Path(source).resolve()),
        "source_sha256": hashlib.sha256(Path(source).read_bytes()).hexdigest(),
        "kinematics": str(Path(kinematics).resolve()), "meters_per_native_unit": scale,
        "part": part, "operation": "frame-zero Blender world evaluation; Z-up to Y-up; float32 storage; no repair"}, indent=2) + "\n")
    return part, scale


def run_original_p1(visual, part, scale, autorepair_root, output, baseline=None):
    """Call A's unchanged loader, 1um weld/component selection, P1 and metrics."""
    sys.path.insert(0, str(autorepair_root))
    common = importlib.import_module("common")
    current = importlib.import_module("a2_common")
    runner = importlib.import_module("run_candidate")
    mesh = current.load_part(Path(visual), part, scale)
    geometry = audit_body_geometry(mesh)
    result = {"loader": str(Path(autorepair_root) / "a2_common.py") + ":load_part",
              "repair": str(Path(autorepair_root) / "run_candidate.py") + ":p1",
              "weld_m": common.WELD, "input_body_triangles": len(mesh.faces),
              "topology": geometry}
    if baseline is not None:
        baseline = Path(baseline)
        previous_input = json.loads((baseline / "input.json").read_text())
        previous = current.load_part(baseline, previous_input["part"], previous_input["meters_per_native_unit"])
        previous_points, current_points = np.asarray(previous.vertices) * 1000, np.asarray(mesh.vertices) * 1000
        old_to_new = cKDTree(current_points).query(previous_points)[0]
        new_to_old = cKDTree(previous_points).query(current_points)[0]
        result["nearest_vertex_displacement"] = {
            "baseline": str(baseline), "unit": "mm",
            "definition": "bidirectional nearest-vertex distances; supplementary, not original-vertex lineage",
            "old_to_new_max_mm": float(old_to_new.max()), "old_to_new_mean_mm": float(old_to_new.mean()),
            "new_to_old_max_mm": float(new_to_old.max()), "new_to_old_mean_mm": float(new_to_old.mean()),
            "old_to_new_vertices_over_1e4_mm": int((old_to_new > 1e-4).sum()),
            "new_to_old_vertices_over_1e4_mm": int((new_to_old > 1e-4).sum())}
    try:
        components, selection = current.components({"shell": mesh})
        shell = components["shell"][0]
        result["selection"] = selection
        result["selected_shell_triangles"] = len(shell.faces)
        result["selected_shell_topology"] = audit_body_geometry(shell)
        repaired, metadata = runner.p1(shell)
        result["p1_metadata"] = metadata
        result["p1_metrics"] = common.metric(repaired)
        metrics = result["p1_metrics"]
        result["p1_passed"] = bool(metrics["closed"] and metrics["manifold"] and metrics["winding"]
                                    and metrics["outward"] and metrics["self_intersections"] == 0)
        (Path(output) / "p1_shell.obj").write_bytes(common.obj_bytes(common.rounded(repaired)))
    except Exception as exc:
        result.update(p1_passed=False, p1_error=str(exc), p1_traceback=traceback.format_exc())
    (Path(output) / "topology-p1.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


class TopologyBoundaryTests(unittest.TestCase):
    def test_touching_loops_are_branched_under_both_welds(self):
        vertices = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.],
                             [0., 0., 0.], [-1., 0., 0.], [0., -1., 0.]])
        faces = np.array([[0, 1, 2], [3, 4, 5]])
        for weld in (0, .001):
            result = boundary_measurement(vertices, faces, weld)
            self.assertEqual(result["branched_boundary_vertices"], 1)
            self.assertEqual(result["boundary_degree_histogram"], {"2": 4, "4": 1})

    def test_minimum_height_and_positive_height_filter(self):
        vertices = np.array([[0., 0., 0.], [2., 0., 0.], [1., 1e-6, 0.]])
        faces = np.array([[0, 1, 2]])
        self.assertAlmostEqual(minimum_triangle_heights(vertices, faces)[0], 1e-6)
        result = boundary_measurement(vertices, faces, 0, 1e-5)
        self.assertEqual(result["triangles"], 0)
        self.assertEqual(result["removed_degenerate_face_indices"], [0])


@unittest.skipUnless(os.environ.get("XGP_TOPOLOGY_OUTPUT"), "XGP_TOPOLOGY_OUTPUT not set; new node topology output required")
class CorrectedTopologyAcceptance(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("XGP_TOPOLOGY_OFF_STAGE"), "XGP_TOPOLOGY_OFF_STAGE not set; explicit switch-off stage required")
    def test_topology_cleanup_is_the_final_switchable_step(self):
        off = json.loads(Path(os.environ["XGP_TOPOLOGY_OFF_STAGE"]).read_text())
        self.assertNotIn("topology_cleanup", off["steps"])
        self.assertEqual((off["matched"], off["moved"], off["faces_corrected"]), (3332, 1018, 4588))
        output = Path(os.environ["XGP_SHELL_OUTPUT"])
        if output.suffix == ".glb":
            output = output.parent
        on = json.loads((output / "stats.json").read_text())["stage"]
        self.assertEqual(list(on["steps"])[-1], "topology_cleanup")

    def test_no_branches_in_exact_and_1um_controls(self):
        output = Path(os.environ["XGP_TOPOLOGY_OUTPUT"])
        result = json.loads((output / "topology-p1.json").read_text())
        for label in ("exact", "1um", "exact_p1_height_filter", "1um_p1_height_filter"):
            with self.subTest(control=label):
                self.assertEqual(result["topology"][label]["branched_boundary_vertices"], 0)
        self.assertEqual(result["topology"]["triangles_below_cleanup_height"], 0)

    def test_open_edges_do_not_exceed_upstream(self):
        output = Path(os.environ["XGP_TOPOLOGY_OUTPUT"])
        result = json.loads((output / "topology-p1.json").read_text())
        # Task C2 fixes the measured upstream reference at160 geometric edges.
        for label in ("exact", "1um"):
            with self.subTest(control=label):
                self.assertLessEqual(result["topology"][label]["boundary_edges"], 160)

    @unittest.skipUnless(os.environ.get("XGP_SHELL_OUTPUT"), "XGP_SHELL_OUTPUT not set; cleanup stats required")
    def test_cleanup_movements_and_piece_local_operations(self):
        output = Path(os.environ["XGP_SHELL_OUTPUT"])
        if output.suffix == ".glb":
            output = output.parent
        cleanup = json.loads((output / "stats.json").read_text())["stage"]["steps"]["topology_cleanup"]
        self.assertEqual(cleanup["settings"]["minimum_triangle_height_mm"], 1e-5)
        self.assertEqual(cleanup["settings"]["maximum_vertex_move_mm"], 1e-4)
        self.assertLessEqual(cleanup["max_original_vertex_displacement_mm"], 1e-4)
        self.assertLessEqual(cleanup["max_inserted_point_displacement_mm"], 1e-4)
        self.assertEqual(cleanup["original_piece_count"], cleanup["remaining_piece_count"])
        source_ids = []
        for moved in cleanup["moved_original_vertices"]:
            source_ids.append(moved["source_vertex"])
            measured = float(np.linalg.norm(np.array(moved["after_pad_mm"]) - moved["before_pad_mm"]))
            self.assertLessEqual(measured, 1e-4)
            self.assertAlmostEqual(measured, moved["distance_mm"], delta=1e-10)
        self.assertEqual(len(source_ids), len(set(source_ids)))
        for event in cleanup["events"]:
            if event["operation"] == "edge_collapse":
                self.assertEqual(event["source_piece"], event["target_piece"])
            elif event["operation"] == "edge_split":
                self.assertLessEqual(event["inserted_point_displacement_mm"], 1e-4)
                a, b = np.asarray(event["edge_pad_mm"])
                point = np.asarray(event["inserted_pad_mm"])
                direction = b - a
                fraction = np.clip(np.dot(point - a, direction) / np.dot(direction, direction), 0, 1)
                self.assertLessEqual(float(np.linalg.norm(point - (a + fraction * direction))), 1e-4)
        for key in ("removed_faces", "split_faces"):
            self.assertGreater(len(cleanup[key]), 0)
            for record in cleanup[key]:
                self.assertIsInstance(record["source_polygon"], int)
                self.assertGreaterEqual(record["source_polygon"], 0)
                self.assertLess(record["source_polygon"], cleanup["faces_before"])
                self.assertGreaterEqual(record["piece"], 0)
                self.assertLess(record["piece"], cleanup["original_piece_count"])
                points = np.asarray(record["pad_mm"])
                center = np.asarray(record["center_pad_mm"])
                self.assertEqual(points.shape[1], 3)
                self.assertEqual(center.shape, (3,))
                self.assertTrue(np.isfinite(points).all())
                self.assertTrue(np.isfinite(center).all())
                np.testing.assert_allclose(center, points.mean(axis=0), atol=1e-5)


if __name__ == "__main__":
    if "--audit" in sys.argv:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--audit", type=Path, required=True, help="new corrected source GLB")
        parser.add_argument("--kinematics", type=Path, required=True)
        parser.add_argument("--blender", type=Path, required=True)
        parser.add_argument("--autorepair-root", type=Path, required=True)
        parser.add_argument("--output", type=Path, required=True)
        parser.add_argument("--baseline", type=Path, help="existing equivalent directory for independent displacement observations")
        args = parser.parse_args()
        part, scale = create_sim_visual_equivalent(args.audit, args.kinematics, args.blender, args.output)
        result = run_original_p1(args.output, part, scale, args.autorepair_root, args.output, args.baseline)
        print(json.dumps({"input_body_triangles": result["input_body_triangles"], "p1_passed": result["p1_passed"],
                          "p1_error": result.get("p1_error"), "p1_metrics": result.get("p1_metrics")}))
    else:
        unittest.main()
