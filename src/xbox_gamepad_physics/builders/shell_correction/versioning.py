"""Small provenance-only version writer for the shared resource interface."""
from datetime import date
import hashlib
import json
from pathlib import Path
import subprocess


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode()


def generator_identity(root):
    root = Path(root)
    paths = sorted((root / "src/xbox_gamepad_physics/builders/shell_correction").glob("*.py"))
    paths.append(root / "scripts/build_shell_correction.py")
    blobs = {}
    for path in paths:
        # Git blob ids include the blob header; hash-object does not write objects.
        blobs[path.relative_to(root).as_posix()] = subprocess.check_output(
            ["git", "hash-object", str(path)], cwd=root, text=True).strip()
    probe = subprocess.run(["git", "rev-parse", "HEAD"], cwd=root, text=True, capture_output=True)
    commit = probe.stdout.strip() if probe.returncode == 0 else None
    for path in paths:
        if commit is None:
            break
        relative = path.relative_to(root).as_posix()
        probe = subprocess.run(["git", "rev-parse", f"HEAD:{relative}"], cwd=root,
                               text=True, capture_output=True)
        if probe.returncode or probe.stdout.strip() != blobs[relative]:
            commit = None
            break
    return blobs, commit


def version_id(generator_path, blobs, tools, parameters, upstream, created=None):
    payload = {"generator path": generator_path, "generator git blob ids": blobs,
               "tool versions": tools, "parameters": parameters, "upstream versions": upstream}
    digest = hashlib.sha256(canonical(payload)).hexdigest()[:8]
    return f"{created or date.today().isoformat()}-{digest}", payload


def write_version(directory, resource, version, generator, git_commit, tools, upstream, notes, created=None):
    directory = Path(directory)
    files = {path.relative_to(directory).as_posix(): sha256(path)
             for path in sorted(directory.rglob("*")) if path.is_file() and path.name != "version.json"}
    document = {"schema_version": 1, "resource": resource, "version": version,
                "created": created or date.today().isoformat(),
                "generator": {"path": generator, "git_commit": git_commit}, "tools": tools,
                "upstream": upstream, "files": files, "notes": notes}
    (directory / "version.json").write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    return document
