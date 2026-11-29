"""Committed asset and evidence records must not name one machine's absolute paths.

Versioned resources and provenance are distributed as they are written, so a
host path in a log or evidence field publishes the maintainer's environment.
"""
from __future__ import annotations

from pathlib import Path
import re
import struct
import unittest
import zlib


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


def png_text(data: bytes) -> list[str]:
    """Keyword and text of every PNG tEXt, zTXt and iTXt chunk."""
    texts, offset = [], 8
    while offset + 8 <= len(data):
        length, kind = struct.unpack(">I4s", data[offset:offset + 8])
        body = data[offset + 8:offset + 8 + length]
        offset += 12 + length
        if kind not in (b"tEXt", b"zTXt", b"iTXt"):
            continue
        keyword, _, rest = body.partition(b"\0")
        if kind == b"zTXt":
            rest = zlib.decompress(rest[1:])
        elif kind == b"iTXt":
            compressed, rest = rest[0], rest[2:].split(b"\0", 2)[-1]
            rest = zlib.decompress(rest) if compressed else rest
        texts.append(keyword.decode("latin-1") + " " + rest.decode("utf-8", errors="replace"))
    return texts


def png_host_paths(root: Path) -> dict[str, list[str]]:
    found = {}
    for top in SCANNED:
        for path in sorted((root / top).rglob("*.png")):
            matches = sorted({match.group() for text in png_text(path.read_bytes())
                              for match in HOST_PATH.finditer(text)})
            if matches:
                found[path.relative_to(root).as_posix()] = matches
    return found


class AssetTextPortabilityTest(unittest.TestCase):
    def test_no_host_absolute_paths_in_asset_records(self):
        found = host_paths(ROOT)
        self.assertEqual(found, {}, "replace host paths with repository-relative paths or placeholders")

    def test_no_host_absolute_paths_in_png_text_metadata(self):
        # Blender writes the .blend path into a rendered PNG's File text chunk.
        self.assertEqual(png_host_paths(ROOT), {}, "remove host-path PNG text chunks; keep the pixels")

    def test_png_text_reader_finds_text_chunks(self):
        def chunk(kind, body):
            return struct.pack(">I4s", len(body), kind) + body + b"\0\0\0\0"
        data = (b"\x89PNG\r\n\x1a\n" + chunk(b"tEXt", b"File\0/pfs/x/scene.blend")
                + chunk(b"zTXt", b"Note\0\0" + zlib.compress(b"/home/u/a")) + chunk(b"IEND", b""))
        self.assertEqual(png_text(data), ["File /pfs/x/scene.blend", "Note /home/u/a"])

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
