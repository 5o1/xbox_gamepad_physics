"""Shell geometry and final normal-stage acceptance; execute on the node."""
import json
import math
import os
from pathlib import Path
import unittest


@unittest.skipUnless(os.environ.get("XGP_SHELL_OUTPUT"), "XGP_SHELL_OUTPUT is not set")
class ShellStageAcceptance(unittest.TestCase):
    def test_reviewed_recipe_statistics_and_blender_verification(self):
        output = Path(os.environ["XGP_SHELL_OUTPUT"])
        if output.suffix == ".glb":
            output = output.parent
        stats = json.loads((output / "stats.json").read_text())
        stage = stats["stage"]
        self.assertEqual((stage["matched"], stage["moved"]), (3332, 1018))
        cleanup = stage["steps"].get("topology_cleanup")
        if cleanup:
            self.assertEqual(cleanup["faces_before"], 4588)
            self.assertEqual(stage["faces_corrected"], cleanup["faces_after"])
            self.assertLessEqual(cleanup["max_original_vertex_displacement_mm"], 1e-4)
        else:
            self.assertEqual(stage["faces_corrected"], 4588)
            self.assertEqual(stats["transplant"]["corrected_triangles"], 4858)
        self.assertTrue(stage["same_world_matrix"])
        expected_steps = ["narrow_face_uv", "latch_uv", "bend_v2", "jack_ring_uv",
            "parting_line_uv", "port_frame_uv", "band_flatten_uv", "repair_tjunctions"]
        adopted = isinstance(stage["steps"]["shading_normals"], dict) and stage["steps"]["shading_normals"].get("method") == "N2w"
        if not adopted:
            expected_steps.append("shading_normals")
        if cleanup:
            expected_steps.append("topology_cleanup")
        if adopted:
            expected_steps.append("shading_normals")
            evidence = stage["steps"]["shading_normals"]
            self.assertEqual(evidence["angle_radians"], evidence["angle_evidence"]["angle_radians"])
            self.assertAlmostEqual(evidence["angle_degrees"], math.degrees(evidence["angle_radians"]))
        self.assertEqual(list(stage["steps"]), expected_steps)
        # C3-final-2 keeps historical geometry-stage normal placeholders for
        # layout compatibility, then unconditionally replaces the final field
        # in a separate NumPy postprocess. Do not mistake the placeholder for
        # the published normal method or assert a frozen angle value.
        if "shading_normals" in stats:
            evidence = stats["shading_normals"]
            self.assertEqual(evidence["method"], "numpy_exact_position_proxy_angle_weighted_normals")
            if evidence.get("normal_method", "N2w") == "N2t":
                self.assertEqual(evidence["polygon_domain"], "exported_triangles")
            else:
                self.assertEqual(evidence["polygon_domain"], "producer_original_polygons")
            self.assertEqual(evidence["output_triangle_count"], stats["transplant"]["corrected_triangles"])
            self.assertEqual(evidence["exact_position_proxy_vertices"], 2509)
            self.assertEqual(evidence["open_edges"], 160)
            self.assertEqual(evidence["nonmanifold_edges"], 0)
            angle = evidence["angle_evidence"]
            self.assertGreater(angle["upstream_interior_edges"], 0)
            self.assertEqual(angle["continuity_tolerance_degrees"], .01)
            self.assertAlmostEqual(angle["angle_degrees"], math.degrees(angle["angle_radians"]))
            self.assertIn("pre_normal_sha256", stats)
        verification = stats["verification"]
        self.assertTrue(verification["objects_same_names"])
        self.assertEqual(verification["n_objects"], [39, 39])
        self.assertEqual(verification["mismatching_objects"], [])

    def test_fixed_resource_manifest_schema(self):
        output = Path(os.environ["XGP_SHELL_OUTPUT"])
        if output.suffix == ".glb":
            output = output.parent
        manifest = json.loads((output / "version.json").read_text())
        self.assertEqual(set(manifest), {"schema_version", "resource", "version", "created",
            "generator", "tools", "upstream", "files", "notes"})
        self.assertEqual(manifest["version"], output.name)
        stats = json.loads((output / "stats.json").read_text())
        if "topology_cleanup" in stats["stage"]["steps"]:
            self.assertEqual(manifest["upstream"]["source"], "upstream")
            self.assertRegex(manifest["upstream"]["shell_correction_data"], r"^\d{4}-\d{2}-\d{2}-[0-9a-f]{8}$")
        else:
            self.assertEqual(manifest["upstream"], {"source": "upstream",
                "shell_correction_data": "v10c-2026-11-28"})
        tools = {"blender": "4.5.9 LTS", "gltf_addon": "4.5.51"}
        if "shading_normals" in stats:
            tools["numpy"] = "2.2.6"
        self.assertEqual(manifest["tools"], tools)


@unittest.skipUnless(os.environ.get("XGP_SHELL_DRYRUN"), "XGP_SHELL_DRYRUN is not set")
class HistoricalAlgorithmTests(unittest.TestCase):
    def test_functions_preserve_original_ast_after_parameter_binding(self):
        import ast
        from xbox_gamepad_physics.builders.shell_correction import algorithms
        historical = Path(os.environ["XGP_SHELL_DRYRUN"]) / "apply_round_in_approved_blend.py"
        root = Path(__file__).resolve().parents[2]
        parameters = json.loads((root / "assets/xbox_one_s/shell_correction_data/v10c-2026-11-28/parameters.json").read_text())["parameters"]

        class Expand(ast.NodeTransformer):
            def visit_For(self, node):
                if (isinstance(node.iter, ast.Call) and isinstance(node.iter.func, ast.Name)
                        and node.iter.func.id == "_ordered_bmesh"):
                    node.iter = node.iter.args[1]
                return self.generic_visit(node)

            def visit_Call(self, node):
                if isinstance(node.func, ast.Name) and node.func.id == "_ordered_bmesh":
                    node = ast.Call(func=ast.Name(id="list", ctx=ast.Load()), args=[node.args[1]], keywords=[])
                return self.generic_visit(node)

            def visit_Subscript(self, node):
                if (isinstance(node.value, ast.Name) and node.value.id == "values"
                        and isinstance(node.slice, ast.Constant)):
                    return ast.parse(repr(parameters[node.slice.value]["value"]), mode="eval").body
                return self.generic_visit(node)

        class RemoveDocstrings(ast.NodeTransformer):
            def visit_FunctionDef(self, node):
                if node.body and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant) and isinstance(node.body[0].value.value, str):
                    node.body.pop(0)
                return self.generic_visit(node)

        originals = {node.name: node for node in ast.parse(historical.read_text()).body
                     if isinstance(node, ast.FunctionDef) and node.name != "L"}
        factory = next(node for node in ast.parse(Path(algorithms.__file__).read_text()).body
                       if isinstance(node, ast.FunctionDef) and node.name == "algorithms")
        ported = {node.name: Expand().visit(node) for node in factory.body if isinstance(node, ast.FunctionDef)}
        self.assertEqual(set(originals), set(ported))
        for name, original in originals.items():
            with self.subTest(function=name):
                self.assertEqual(ast.dump(RemoveDocstrings().visit(original), include_attributes=False),
                                 ast.dump(RemoveDocstrings().visit(ported[name]), include_attributes=False))
