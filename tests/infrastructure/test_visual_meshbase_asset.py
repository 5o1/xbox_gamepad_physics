"""Structure checks for the selected visual meshbase version, and provenance checks
for the reviewed 2026-10-16 snapshot that the asset store keeps."""
from __future__ import annotations

import json
from pathlib import Path
import struct
import unittest
from xbox_gamepad_physics.asset_versions import resolve_asset


from tests.infrastructure.checkout import ROOT, require_checkout
ASSET_ROOT = ROOT / "assets/xbox_one_s"
SNAPSHOT = ASSET_ROOT / "visual_meshbase/2026-10-16"
ABXY = {
    "00_A_Button_VISUAL_UNCALIBRATED", "01_B_Button_VISUAL_UNCALIBRATED",
    "13_X_Button_VISUAL_UNCALIBRATED", "15_Y_Button_VISUAL_UNCALIBRATED",
}
TRANSLUCENT_FACES = 256


def load_version(asset: Path):
    raw = (asset / "visual_meshbase.glb").read_bytes()
    magic, version, size = struct.unpack_from("<III", raw)
    if (magic, version, size) != (0x46546C67, 2, len(raw)):
        raise ValueError(f"invalid visual meshbase GLB header: {asset}")
    length, kind = struct.unpack_from("<II", raw, 12)
    if kind != 0x4E4F534A:
        raise ValueError(f"missing GLB JSON chunk: {asset}")
    document = json.loads(raw[20:20 + length])
    materials = json.loads((asset / "materials.json").read_text())
    manifest = json.loads((asset / "manifest.json").read_text())
    return document, materials, manifest


class VisualMeshbaseAssetTest(unittest.TestCase):
    """Applies to whichever version the asset config selects."""

    @classmethod
    def setUpClass(cls):
        require_checkout('assets/xbox_one_s/resource_versions.json')
        cls.asset = resolve_asset(ASSET_ROOT, 'visual_meshbase')
        inventory = json.loads((resolve_asset(ASSET_ROOT, 'static_visual') / 'inventory.json').read_text())
        cls.expected_triangles = sum(part['triangles'] for part in inventory['objects'])
        cls.document, cls.materials, cls.manifest = load_version(cls.asset)

    def test_alpha_groups_per_source_material(self):
        document = self.document
        modes = [m["alphaMode"] for m in document["materials"]]
        # Each source material is split into one opaque and one constant-coverage group.
        self.assertTrue(modes)
        self.assertEqual(modes, ["OPAQUE", "BLEND"] * (len(modes) // 2))
        self.assertEqual(self.materials["materials"], document["materials"])
        counts = {"OPAQUE": 0, "BLEND": 0}
        for mesh in document["meshes"]:
            for primitive in mesh["primitives"]:
                self.assertEqual(primitive.get("mode", 4), 4)
                count = document["accessors"][primitive["indices"]]["count"]
                self.assertEqual(count % 3, 0)
                counts[document["materials"][primitive["material"]]["alphaMode"]] += count // 3
        self.assertEqual(counts, {"OPAQUE": self.expected_triangles - TRANSLUCENT_FACES,
                                  "BLEND": TRANSLUCENT_FACES})

    def test_translucent_faces_only_in_abxy(self):
        document = self.document
        translucent = {}
        for node in document["nodes"]:
            for primitive in document["meshes"][node["mesh"]]["primitives"]:
                if document["materials"][primitive["material"]]["alphaMode"] == "BLEND":
                    count = document["accessors"][primitive["indices"]]["count"] // 3
                    translucent[node["name"]] = translucent.get(node["name"], 0) + count
        self.assertEqual(translucent, dict.fromkeys(ABXY, 64))

    def test_constant_opacity_and_source(self):
        opacity = self.materials["constant_opacity"]
        self.assertEqual(opacity["material"], "BLEND")
        self.assertEqual(opacity["value"], 64 / 255)
        self.assertEqual((opacity["numerator"], opacity["denominator"]), (64, 255))
        self.assertTrue(opacity["source"]["description"])
        coverage = opacity["source"]["statistics"]
        self.assertEqual((coverage["faces"], coverage["exact_alpha_min"], coverage["exact_alpha_max"]),
                         (TRANSLUCENT_FACES, 64, 64))
        for key in ("usage", "sapien", "sapien_source", "shader_evidence", "mujoco", "gltf"):
            self.assertTrue(opacity[key])
        self.assertIn("specularColorTexture", self.materials["specular_note"])
        self.assertIn("specularTexture", self.materials["specular_note"])

    def test_manifest_required_fields_and_checks(self):
        manifest = self.manifest
        self.assertTrue({"asset_id", "stage", "author", "license", "source_url", "derived_from",
                         "alpha_rule", "statistics", "parts", "seam_gate", "checks", "evidence",
                         "files"} <= manifest.keys())
        self.assertEqual(manifest["license"], "CC-BY-4.0")
        # derived_from paths are provenance records and may predate the versioned
        # store layout; the live dependency is the upstream version in version.json.
        for name in ("source", "inventory"):
            self.assertTrue(manifest["derived_from"][name], name)
        upstream = json.loads((self.asset / "version.json").read_text())["upstream"]
        for resource, version in upstream.items():
            self.assertTrue((ASSET_ROOT / resource / version / "version.json").is_file(), resource)
        self.assertEqual((manifest["alpha_rule"]["exact_below"], manifest["alpha_rule"]["halo_below"],
                          manifest["alpha_rule"]["halo_texels"]), (255, 250, 1))
        self.assertEqual((manifest["statistics"]["opaque"], manifest["statistics"]["blend"]),
                         (self.expected_triangles - TRANSLUCENT_FACES, TRANSLUCENT_FACES))
        self.assertTrue(manifest["seam_gate"]["passed"])
        self.assertTrue(manifest["seam_gate"]["required_for_every_future_split"])
        self.assertEqual(manifest["seam_gate"]["unsafe_edges"], [])
        self.assertEqual(manifest["seam_gate"]["shared_vertices_cut"], [])
        recorded = {name: check for name, check in manifest["checks"].items() if isinstance(check, dict)}
        self.assertTrue({"seam_gate", "k1"} <= recorded.keys())
        for name, check in recorded.items():
            self.assertTrue(check["passed"], name)
        for name in manifest["files"]:
            self.assertTrue((self.asset / name).is_file(), name)


class ReviewedSnapshotProvenanceTest(unittest.TestCase):
    """The owner-reviewed 2026-10-16 snapshot stays in the store with its review records."""

    @classmethod
    def setUpClass(cls):
        require_checkout(SNAPSHOT.relative_to(ROOT) / 'visual_meshbase.glb')
        cls.document, cls.materials, cls.manifest = load_version(SNAPSHOT)

    def test_review_checks_and_evidence_are_recorded(self):
        manifest = self.manifest
        self.assertTrue(manifest["approval"])
        for name in ("seam_gate", "k1", "k1b", "k2_cycles", "sapien_raster", "mujoco_classic"):
            self.assertTrue(manifest["checks"][name]["passed"], name)
            self.assertTrue(manifest["checks"][name]["evidence"], name)
        self.assertTrue(self.materials["constant_opacity"]["source"]["evidence"])
        for name in manifest["files"]:
            self.assertTrue((SNAPSHOT / name).is_file(), name)


if __name__ == "__main__":
    unittest.main()
