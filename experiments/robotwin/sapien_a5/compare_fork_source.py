"""Byte-level comparison of the fork branch tree with the prepared a5 SAPIEN source.

    python compare_fork_source.py --fork FORK_TREE --reference REF_SAPIEN \
        --submodule 3rd_party/sapien-vulkan-2=EXPORT_DIR --submodule 3rd_party/simsense=EXPORT_DIR \
        [--build BUILD_SAPIEN] [--exclude concon/] --output OUT.json

FORK_TREE    `git archive` of the fork branch head (submodules are gitlinks, so absent).
REF_SAPIEN   a reference source tree prepared as prepare_a4.py does: a3-reconstructed SAPIEN,
             the a3 bundle's licenses/ and THIRD_PARTY_NOTICES.md under python/py_package, then
             the a4 flag, a5 hook and a5 mimic patches.
--submodule  PATH=DIR: `git archive` of the submodule at the commit the fork pins (or that a
             submodule pins, for nested ones); compared with REF_SAPIEN/PATH. Nested submodules
             given separately are excluded from their parent's comparison.
--build      the SAPIEN tree the rev3 wheel was built from: every reference file must be there
             unchanged (the build adds generated files, which are only counted).
Exit 0 only when the fork tree, minus --exclude prefixes, equals the reference outside the
submodules and every submodule export equals the reference's copy.
"""
import argparse
import json
import os
from pathlib import Path


def files(root, skip=()):
    out = {}
    for base, dirs, names in os.walk(root):
        rel_base = os.path.relpath(base, root)
        rel_base = "" if rel_base == "." else rel_base + "/"
        dirs[:] = [d for d in dirs if not any((rel_base + d + "/").startswith(s) for s in skip)]
        for name in names + [d for d in dirs if os.path.islink(os.path.join(base, d))]:
            rel = rel_base + name
            if any(rel.startswith(s) for s in skip):
                continue
            out[rel] = os.path.join(base, name)
    return out


def content(path):
    return ("link", os.readlink(path)) if os.path.islink(path) else ("file", Path(path).read_bytes())


def diff(left, right):
    only_left = sorted(set(left) - set(right))
    only_right = sorted(set(right) - set(left))
    changed = sorted(p for p in set(left) & set(right) if content(left[p]) != content(right[p]))
    return dict(files_left=len(left), files_right=len(right), only_in_first=only_left,
                only_in_second=only_right, differing=changed,
                identical=not (only_left or only_right or changed))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--fork", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--submodule", action="append", default=[])
    parser.add_argument("--build", type=Path)
    parser.add_argument("--exclude", action="append", default=[])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    submodules = dict(item.split("=", 1) for item in args.submodule)
    skip = tuple(path.rstrip("/") + "/" for path in submodules)
    fork = files(args.fork, skip=tuple(args.exclude) + skip)
    reference = files(args.reference, skip=skip)
    result = {"fork_vs_reference": diff(fork, reference), "submodules": {}}
    for path, export in submodules.items():
        # Nested submodules listed separately are compared on their own.
        nested = tuple(other[len(path) + 1:].rstrip("/") + "/" for other in submodules
                       if other.startswith(path + "/"))
        result["submodules"][path] = diff(files(export, skip=nested), files(args.reference / path, skip=nested))
    if args.build:
        build = files(args.build)
        missing = sorted(p for p in reference if p not in build)
        changed = sorted(p for p in reference if p in build and content(reference[p]) != content(build[p]))
        result["reference_in_build_tree"] = dict(reference_files=len(reference), missing=missing, differing=changed,
                                                 build_only_files=len(set(build) - set(reference)),
                                                 identical=not (missing or changed))
    result["passed"] = result["fork_vs_reference"]["identical"] and all(
        s["identical"] for s in result["submodules"].values())
    args.output.write_text(json.dumps(result, indent=1) + "\n")
    summary = {k: (v if not isinstance(v, dict) else {kk: (vv if not isinstance(vv, list) else len(vv)) for kk, vv in v.items()})
               for k, v in result.items() if k != "submodules"}
    summary["submodules"] = {k: {kk: (vv if not isinstance(vv, list) else vv[:5]) for kk, vv in v.items()}
                             for k, v in result["submodules"].items()}
    print(json.dumps(summary, indent=1))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    main()
