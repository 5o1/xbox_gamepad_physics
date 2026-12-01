"""Asset-store input availability, independent of provenance hashes or approval."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

from xbox_gamepad_physics.asset_versions import AssetVersions
from xbox_gamepad_physics.errors import ResourceError


ROOT = Path(__file__).resolve().parents[2]


def validate_asset_store(asset_root: Path, *, resolve_default: bool = True) -> dict:
    """Check recorded upstream inputs for every version, including unselected ones.

    The helper is test-side only and can inspect a node scratch or combined store.
    It reads version references, never compares recorded content hashes or status.
    """
    asset_root = Path(asset_root)
    records = sorted(asset_root.glob("*/*/version.json"))
    if not records:
        raise ResourceError(f"missing input: no version.json records in {asset_root}")
    references, disabled = [], []
    for path in records:
        try:
            metadata = json.loads(path.read_text())
            upstream = metadata["upstream"]
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise ResourceError(f"invalid input {path}: {error}") from error
        if not isinstance(upstream, dict):
            raise ResourceError(f"invalid input {path}: upstream must be an object")
        for resource, version in upstream.items():
            reference = {"required_by": path.relative_to(asset_root).as_posix(),
                         "resource": resource, "version": version}
            if resource in ("corrected_source", "shell_textures") and version == "none":
                disabled.append(reference)
                continue
            target = asset_root / resource / str(version) / "version.json"
            if not target.is_file():
                raise ResourceError(
                    f"missing input {resource}/{version}: {target}; required by {path}")
            references.append(reference)
    resolved = {}
    if resolve_default:
        try:
            resolved = {name: str(path) if path is not None else None
                        for name, path in AssetVersions(asset_root).resolve_all().items()}
        except ResourceError as error:
            raise ResourceError(f"asset-store default has missing or invalid input: {error}") from error
    return {"asset_root": str(asset_root), "versions_checked": len(records),
            "upstream_references": references, "disabled_references": disabled,
            "default_resolved": resolved}


class AssetStoreValidityTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def version(self, resource, version, upstream):
        directory = self.root / resource / version
        directory.mkdir(parents=True)
        (directory / "version.json").write_text(json.dumps({
            "schema_version": 1, "resource": resource, "version": version,
            "created": "2026-11-28", "upstream": upstream,
            "files": {"fixture.glb": "historical-unverified-hash"},
        }))
        return directory

    def test_missing_upstream_is_a_missing_input_error(self):
        self.version("collision_meshbase", "candidate", {"visual_meshbase": "missing"})
        with self.assertRaises(ResourceError) as caught:
            validate_asset_store(self.root, resolve_default=False)
        message = str(caught.exception)
        self.assertIn("missing input visual_meshbase/missing", message)
        self.assertIn("collision_meshbase/candidate/version.json", message)

    def test_optional_source_resources_none_are_disabled(self):
        self.version("static_visual", "uncorrected", {"corrected_source": "none"})
        self.version("static_visual", "untextured", {"shell_textures": "none"})
        report = validate_asset_store(self.root, resolve_default=False)
        self.assertEqual({r["resource"] for r in report["disabled_references"]},
                         {"corrected_source", "shell_textures"})
        self.version("visual_meshbase", "candidate", {"static_visual": "none"})
        with self.assertRaisesRegex(ResourceError, "missing input static_visual/none"):
            validate_asset_store(self.root, resolve_default=False)

    def test_source_resolution_and_input_availability_ignore_provenance_hashes(self):
        source = self.version("source", "upstream", {})
        (self.root / "resource_versions.json").write_text(json.dumps({
            "schema_version": 1,
            "resources": {"source": {"version": "upstream"},
                          "corrected_source": {"version": "none"}},
        }))
        # Resolve this minimal source fixture explicitly: the full checkout DAG
        # intentionally requires other resources when resolve_all is requested.
        self.assertEqual(AssetVersions(self.root).resolve("source"), source)
        self.assertEqual(validate_asset_store(self.root, resolve_default=False)["versions_checked"], 1)

    def test_checkout_store_has_all_upstream_inputs_and_resolves_default(self):
        from tests.infrastructure.checkout import require_checkout

        require_checkout("assets/xbox_one_s/resource_versions.json")
        report = validate_asset_store(ROOT / "assets/xbox_one_s")
        self.assertTrue(report["default_resolved"]["collision_meshbase"])
        self.assertTrue(report["default_resolved"]["collision_coacd"])

    def test_every_file_a_version_lists_is_in_the_checkout(self):
        from tests.infrastructure.checkout import require_checkout

        require_checkout("assets/xbox_one_s/resource_versions.json")
        # Repository-wide ignores (e.g. *.obj) can silently drop a new version's
        # payload from a commit; a checkout must carry every listed file.
        missing = []
        for record in sorted((ROOT / "assets/xbox_one_s").glob("*/*/version.json")):
            for name in json.loads(record.read_text()).get("files", {}):
                if not (record.parent / name).is_file():
                    missing.append(f"{record.parent.relative_to(ROOT)}/{name}")
        self.assertEqual(missing, [])


if __name__ == "__main__":
    unittest.main()
