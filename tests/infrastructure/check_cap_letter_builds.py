"""Check two clean cap-letter builds against each other and the main resource payload."""

import argparse
from hashlib import sha256
import json
from pathlib import Path

CAP_LETTERS = Path("robotwin/xbox_one_s/cap_letters")
RECEIPTS = Path(".stamps")


def digests(root):
    return {path.relative_to(root): sha256(path.read_bytes()).hexdigest()
            for path in sorted(root.rglob("*")) if path.is_file()}


def check(baseline, first, second):
    original, a, b = (digests(root) for root in (baseline, first, second))
    built = {path: digest for path, digest in a.items() if path.is_relative_to(CAP_LETTERS)}
    payload = {path: digest for path, digest in original.items()
               if not path.is_relative_to(RECEIPTS) and not path.is_relative_to(CAP_LETTERS)}
    prior_changes = [path.as_posix() for path, digest in payload.items() if a.get(path) != digest]
    nondeterminism = [path.as_posix() for path in sorted(a.keys() | b.keys()) if a.get(path) != b.get(path)]
    unexpected = [path.as_posix() for path in sorted(a.keys() - original.keys())
                  if not path.is_relative_to(CAP_LETTERS) and path != RECEIPTS / "robotwin_cap_letters.json"]
    return {
        "previous_payload_files": len(payload),
        "previous_payload_changes": prior_changes,
        "previous_receipt_changes": [path.as_posix() for path, digest in original.items()
                                     if path.is_relative_to(RECEIPTS) and a.get(path) != digest],
        "new_node_files": len(built),
        "new_node_sha256": {path.as_posix(): digest for path, digest in built.items()},
        "unexpected_new_files": unexpected,
        "nondeterministic_files": nondeterminism,
        "accepted": bool(built) and not (prior_changes or unexpected or nondeterminism),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("first", type=Path)
    parser.add_argument("second", type=Path)
    args = parser.parse_args()
    report = check(args.baseline, args.first, args.second)
    print(json.dumps(report, indent=2))
    raise SystemExit(not report["accepted"])
