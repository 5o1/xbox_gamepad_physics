"""Derive the a4 flag-only SAPIEN patch from the l2dev1 binding patch.

a4 = a3 + the creation-time `enable_external_forces_every_iteration` scene
option and its readback (default False). The l2dev1 patch also carries the
per-link CFM scale binding and the CPU step-in-progress marker that exists only
for the CFM setter's idle check; both are removed here. The version string is
set to a4. Every kept hunk is otherwise byte-identical to l2dev1.

Run on the build host, outside any upstream checkout:

    python3 make_a4_patch.py --l2-patch L2.patch --seed SAPIEN_SEED_DIR --output OUT

`SAPIEN_SEED_DIR` is the a3-reconstructed SAPIEN tree (a3 SAPIEN.patch already
applied). The script copies only the touched files into a scratch git tree,
applies the filtered patch with `git apply`, and writes the canonical
`git diff` as `OUT/sapien-a4-flag.patch` plus a JSON record of what it dropped.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess

DROP_FILES = {
    "include/sapien/physx/articulation_link_component.h",
    "src/physx/articulation_link_component.cpp",
}
DROP_LINES = {"+  bool internalIsSimulating() const { return mStepInProgress; }"}
L2_VERSION = '+version = "3.0.3+concon.physx5.6.1.a3.l2dev1"'
A4_VERSION = '+version = "3.0.3+concon.physx5.6.1.a4"'
HUNK = re.compile(r"^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@(.*)$")


def split_files(text):
    files, current = [], None
    for line in text.splitlines():
        if line.startswith("diff --git "):
            current = {"header": [line], "hunks": []}
            files.append(current)
        elif current["hunks"] or line.startswith("@@"):
            if line.startswith("@@"):
                current["hunks"].append([line])
            else:
                current["hunks"][-1].append(line)
        else:
            current["header"].append(line)
    return files


def path_of(entry):
    return entry["header"][0].split(" b/", 1)[1]


def rebuild(hunks):
    """Recount every kept hunk; shift new-file starts by earlier kept deltas."""
    out, shift = [], 0
    for hunk in hunks:
        match = HUNK.match(hunk[0])
        body = hunk[1:]
        old_start = int(match.group(1))
        old_count = sum(1 for line in body if line[:1] in (" ", "-") or line == "")
        new_count = sum(1 for line in body if line[:1] in (" ", "+") or line == "")
        out.append([f"@@ -{old_start},{old_count} +{old_start + shift},{new_count} @@{match.group(5)}", *body])
        shift += new_count - old_count
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--l2-patch", type=Path, required=True)
    parser.add_argument("--seed", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    dropped = {"files": [], "hunks": [], "lines": []}
    kept_files = []
    for entry in split_files(args.l2_patch.read_text()):
        path = path_of(entry)
        if path in DROP_FILES:
            dropped["files"].append(path)
            continue
        hunks = []
        for hunk in entry["hunks"]:
            joined = "\n".join(hunk)
            if "cfm_scale" in joined.lower() or "mStepInProgress = " in joined or (
                "mStepInProgress{false}" in joined
            ):
                dropped["hunks"].append({"file": path, "header": hunk[0]})
                continue
            body = []
            for line in hunk:
                if line in DROP_LINES:
                    dropped["lines"].append({"file": path, "line": line})
                    continue
                body.append(A4_VERSION if line == L2_VERSION else line)
            hunks.append(body)
        if hunks:
            # Index lines name l2dev1 blobs; the canonical diff below regenerates them.
            header = [line for line in entry["header"] if not line.startswith("index ")]
            kept_files.append((path, header, rebuild(hunks)))
    draft = "\n".join(line for _, header, hunks in kept_files for line in (*header, *(x for h in hunks for x in h))) + "\n"
    (args.output / "draft.patch").write_text(draft)

    tree = args.output / "scratch"
    for path, _, _ in kept_files:
        (tree / path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(args.seed / path, tree / path)
    git = ["git", "-C", str(tree), "-c", "user.name=a4", "-c", "user.email=a4@localhost"]
    subprocess.run([*git, "init", "-q"], check=True)
    subprocess.run([*git, "add", "-A"], check=True)
    subprocess.run([*git, "commit", "-qm", "a3 seed files"], check=True)
    subprocess.run([*git, "apply", "--check", str(args.output / "draft.patch")], check=True)
    subprocess.run([*git, "apply", str(args.output / "draft.patch")], check=True)
    subprocess.run([*git, "diff", "--check"], check=True)
    canonical = subprocess.check_output([*git, "diff", "--no-color", "--full-index"])
    assert b"cfm" not in canonical.lower(), "a4 patch must not contain CFM"
    assert b"internalIsSimulating" not in canonical and b"mStepInProgress" not in canonical
    assert canonical.count(b"a4") >= 1 and b"l2dev1" not in canonical
    (args.output / "sapien-a4-flag.patch").write_bytes(canonical)
    record = {
        "l2_patch_sha256": hashlib.sha256(args.l2_patch.read_bytes()).hexdigest(),
        "a4_patch_sha256": hashlib.sha256(canonical).hexdigest(),
        "kept_files": [path for path, _, _ in kept_files],
        "dropped": dropped,
    }
    (args.output / "derivation.json").write_text(json.dumps(record, indent=2) + "\n")
    print(json.dumps(record, indent=2))


if __name__ == "__main__":
    main()
