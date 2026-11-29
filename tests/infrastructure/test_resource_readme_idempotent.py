"""Preparing an up-to-date resource root must not rewrite its guidance README."""
from __future__ import annotations

import os
from pathlib import Path
import tempfile
import unittest

from xbox_gamepad_physics.builders.usage import write_resource_readme


class ResourceReadmeIdempotentTest(unittest.TestCase):
    def test_unchanged_readme_is_not_rewritten(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write_resource_readme(root)
            readme = root / "README.md"
            os.utime(readme, ns=(1_000_000_000, 1_000_000_000))
            write_resource_readme(root)
            self.assertEqual(readme.stat().st_mtime_ns, 1_000_000_000)

    def test_changed_readme_is_restored(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write_resource_readme(root)
            expected = (root / "README.md").read_text(encoding="utf-8")
            (root / "README.md").write_text("edited\n", encoding="utf-8")
            write_resource_readme(root)
            self.assertEqual((root / "README.md").read_text(encoding="utf-8"), expected)


if __name__ == "__main__":
    unittest.main()
