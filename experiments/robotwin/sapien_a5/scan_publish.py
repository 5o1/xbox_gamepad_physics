"""Private-string scan of everything an engine publication pushes or uploads.

    python scan_publish.py --files DIR [--files DIR ...] [--git-log LOG.txt] \
        --token STRING [--token ...] --allowed-email ADDRESS --output OUT.json

--files      directories whose files are uploaded or pushed (release assets, the branch tree);
             every byte is scanned, archives included as raw bytes.
--git-log    `git log --format='%H%n%an <%ae>%n%cn <%ce>%n%B%n----' BASE..HEAD` of the pushed
             commits: messages and identities.
--token      a private string (host name, user root, user name); repeatable.
Token hits are the gate (exit 1). Generic patterns are heuristics listed for human review,
not failures: IPv4-shaped strings (version numbers match too), absolute paths under the home,
mnt, data or pfs roots, email addresses other than --allowed-email, and a Claude-Session
trailer. Binary
files (containing NUL bytes) are checked for tokens only. Generic findings that already occur
in the same file of --upstream-files are counted as the upstream baseline.
"""
import argparse
import json
import os
from pathlib import Path
import re

IPV4 = re.compile(rb"(?<![\d.])(?:(?:25[0-5]|2[0-4]\d|1?\d?\d)\.){3}(?:25[0-5]|2[0-4]\d|1?\d?\d)(?![\d.])")
PATHS = re.compile(rb"/(?:home|mnt|data|pfs)/[A-Za-z0-9_.-]+")
EMAIL = re.compile(rb"[A-Za-z0-9_.+-]+@[A-Za-z0-9-]+\.[A-Za-z0-9.-]+")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--files", action="append", type=Path, default=[])
    parser.add_argument("--upstream-files", type=Path, help="the upstream tree at the base tag, for the baseline")
    parser.add_argument("--git-log", type=Path)
    parser.add_argument("--token", action="append", default=[])
    parser.add_argument("--allowed-email", action="append", default=[])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    tokens = [t.encode() for t in args.token]
    allowed = {e.encode() for e in args.allowed_email}
    upstream = {}
    if args.upstream_files:
        for base, _, names in os.walk(args.upstream_files):
            for name in names:
                path = Path(base) / name
                upstream[str(path.relative_to(args.upstream_files))] = path.read_bytes()
    token_hits, review, baseline, scanned = [], [], [], 0

    def check(label, rel, data):
        nonlocal scanned
        scanned += 1
        for token in tokens:
            if token in data:
                token_hits.append({"where": label, "token": token.decode()})
        if b"\0" in data:
            return
        generic = []
        generic += [("ipv4", m.decode()) for m in set(IPV4.findall(data))]
        generic += [("path", m.decode()) for m in set(PATHS.findall(data))]
        generic += [("email", m.decode()) for m in set(EMAIL.findall(data)) if m not in allowed]
        if b"Claude-Session" in data:
            generic.append(("trailer", "Claude-Session"))
        if not generic:
            return
        old = upstream.get(rel)
        new_items = [g for g in generic if old is None or g[1].encode() not in old]
        (review if new_items else baseline).append({"where": label, "findings": sorted(set(new_items or generic))})

    for root in args.files:
        for base, _, names in os.walk(root):
            for name in names:
                path = Path(base) / name
                rel = str(path.relative_to(root))
                check(f"{root.name}/{rel}", rel, path.read_bytes())
    if args.git_log:
        check("git-log", None, args.git_log.read_bytes())
    result = {"scanned": scanned, "tokens": len(tokens), "token_hits": token_hits,
              "generic_findings_for_review": review,
              "upstream_baseline_files": len(baseline), "upstream_baseline": baseline[:50],
              "passed": not token_hits}
    args.output.write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps({k: (v if k != "upstream_baseline" else f"{len(baseline)} files") for k, v in result.items()}, indent=1)[:4000])
    raise SystemExit(0 if not token_hits else 1)


if __name__ == "__main__":
    main()
