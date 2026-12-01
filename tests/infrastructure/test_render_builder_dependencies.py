"""Shared and collision generators must be independent of render-only code."""
import ast
import sys
import unittest

from tests.infrastructure.checkout import ROOT, require_checkout, source_checkout_test
from xbox_gamepad_physics.builders.shell_correction.versioning import generator_identity


require_checkout("scripts/regenerate_assets.py")
sys.path.insert(0, str(ROOT / "scripts"))
import regenerate_assets

RENDER_MODULES = {"build_visual_meshbase", "export_sim_visual_assets", "appearance"}
RENDER_FILES = {
    "scripts/build_visual_meshbase.py",
    "src/xbox_gamepad_physics/builders/export_sim_visual_assets.py",
    "src/xbox_gamepad_physics/backends/common/appearance.py",
}
STAGES = ("corrected_source", "shell_textures", "static_visual", "collision_meshbase", "collision_coacd")


def source_inventory(stage):
    if stage == "corrected_source":
        return set(generator_identity(ROOT)[0])
    return set(regenerate_assets.generator_blobs(stage))


def render_references(path):
    for node in ast.walk(ast.parse(path.read_text(), filename=str(path))):
        names = []
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            names = [alias.name for alias in node.names]
            if isinstance(node, ast.ImportFrom) and node.module:
                names.append(node.module)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            literal = node.value
            if any(literal.endswith(f"/{name}.py") or literal == f"{name}.py"
                   for name in RENDER_MODULES):
                yield node.lineno, literal
            names.append(literal)
        for name in names:
            if name.rsplit(".", 1)[-1] in RENDER_MODULES:
                yield node.lineno, name


class RenderBuilderDependenciesTest(unittest.TestCase):
    @source_checkout_test("scripts/build_shell_correction.py")
    def test_stage_sources_exclude_render_builders(self):
        for stage in STAGES:
            inventory = source_inventory(stage)
            with self.subTest(stage=stage, check="fingerprints"):
                self.assertFalse(inventory & RENDER_FILES, sorted(inventory & RENDER_FILES))
            with self.subTest(stage=stage, check="imports"):
                references = [(name, line, target)
                              for name in sorted(inventory - RENDER_FILES) if name.endswith(".py")
                              for line, target in render_references(ROOT / name)]
                self.assertEqual(references, [])


if __name__ == "__main__":
    unittest.main()
