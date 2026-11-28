"""Committed asset and evidence records must not name one machine's absolute paths.

Versioned resources and provenance are distributed as they are written, so a
host path in a log or evidence field publishes the maintainer's environment.
"""
from __future__ import annotations

from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[2]
SCANNED = ("assets", "references", "specs", "src/xbox_gamepad_physics/build_data")
TEXT_SUFFIXES = {".json", ".md", ".log", ".txt", ".toml", ".yaml", ".yml", ".csv"}
HOST_PATH = re.compile(r"(?<![\w./-])/(?:mnt|pfs|home|data|Users|root|tmp)/[^\s\"'`)]*"
                       r"|\b[A-Za-z]:\\\\?Users\\")


def host_paths(root: Path) -> dict[str, list[str]]:
    found = {}
    for top in SCANNED:
        for path in sorted((root / top).rglob("*")):
            if path.suffix.lower() not in TEXT_SUFFIXES or not path.is_file():
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            matches = sorted({match.group() for match in HOST_PATH.finditer(text)})
            if matches:
                found[path.relative_to(root).as_posix()] = matches
    return found


class AssetTextPortabilityTest(unittest.TestCase):
    def test_no_host_absolute_paths_in_asset_records(self):
        found = host_paths(ROOT)
        self.assertEqual(found, {}, "replace host paths with repository-relative paths or placeholders")

    def test_detector_finds_host_paths(self):
        for text in ("use library at /pfs/x/blender/4.5/scripts",
                     '"changelog": "/mnt/c/Users/u/Downloads/CHANGELOG.txt"',
                     "C:\\Users\\u\\file", "/home/u/repo"):
            with self.subTest(text=text):
                self.assertTrue(HOST_PATH.search(text))
        for text in ("tests/acceptance/data/x.json", "build/experiments/v5/", "<blender-root>/4.5"):
            with self.subTest(text=text):
                self.assertIsNone(HOST_PATH.search(text))


if __name__ == "__main__":
    unittest.main()
