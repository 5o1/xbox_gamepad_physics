"""Value-by-value comparison of two run labels (same conditions, different code).

For every condition present under both output/<old>/ and output/<new>/:
- result.json: every leaf is classified as added (new only), removed (old only),
  changed or equal. Strings that are paths inside the run root are compared after
  replacing the label and code directory names, and are reported as 'path'.
- trace.jsonl: same row count, then every common leaf of every row is compared;
  keys present only in the new rows are listed once as added.
Writes compare.json and compare.txt under --out. No scoring is recomputed.
"""
import argparse
import json
import re
from pathlib import Path


def leaves(value, prefix=''):
    if isinstance(value, dict):
        for k, v in value.items():
            yield from leaves(v, f'{prefix}/{k}')
    elif isinstance(value, list):
        for i, v in enumerate(value):
            yield from leaves(v, f'{prefix}[{i}]')
    else:
        yield prefix, value


def pattern(path):
    return re.sub(r'\[\d+\]', '[*]', path)


def diff(old, new, normalize):
    a, b = dict(leaves(old)), dict(leaves(new))
    out = {'added': sorted(set(b) - set(a)), 'removed': sorted(set(a) - set(b)), 'changed': [], 'path': []}
    for key in sorted(set(a) & set(b)):
        x, y = a[key], b[key]
        if x == y or (isinstance(x, float) and isinstance(y, float) and x != x and y != y):
            continue
        if isinstance(x, str) and isinstance(y, str) and normalize(x) == normalize(y):
            out['path'].append(key)
            continue
        out['changed'].append((key, x, y))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--old', required=True)
    p.add_argument('--new', required=True)
    p.add_argument('--old-code', default='code')
    p.add_argument('--new-code', required=True)
    p.add_argument('--only', default='T1,T2,T3P,T4')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    root = a.root.resolve()

    def normalize(text):
        return (text.replace(f'/output/{a.new}/', f'/output/{a.old}/').replace(f'/resources/{a.new}', f'/resources/{a.old}')
                .replace(f'/{a.new_code}/', f'/{a.old_code}/'))

    prefixes = a.only.split(',')
    names = sorted(d.name for d in (root / 'output' / a.new).iterdir()
                   if any(d.name.startswith(x) for x in prefixes) and (root / 'output' / a.old / d.name / 'result.json').exists())
    report = {'old': a.old, 'new': a.new, 'conditions': {}}
    lines = [f'old={a.old} ({a.old_code}) new={a.new} ({a.new_code}); {len(names)} conditions', '']
    for name in names:
        old = json.loads((root / 'output' / a.old / name / 'result.json').read_text())
        new = json.loads((root / 'output' / a.new / name / 'result.json').read_text())
        r = diff(old, new, normalize)
        entry = {'result_added': r['added'], 'result_removed': r['removed'], 'result_path_only': r['path'],
                 'result_changed': [[k, x, y] for k, x, y in r['changed']]}
        to, tn = root / 'output' / a.old / name / 'trace.jsonl', root / 'output' / a.new / name / 'trace.jsonl'
        if to.exists() and tn.exists():
            ro, rn = to.read_text().splitlines(), tn.read_text().splitlines()
            entry['trace_rows'] = [len(ro), len(rn)]
            added, removed, changed = set(), set(), {}
            for i, (x, y) in enumerate(zip(ro, rn)):
                d = diff(json.loads(x), json.loads(y), normalize)
                added.update(pattern(k) for k in d['added'])
                removed.update(pattern(k) for k in d['removed'])
                for k, u, v in d['changed']:
                    c = changed.setdefault(pattern(k), {'rows': 0, 'first_row': i, 'first_old': u, 'first_new': v, 'max_abs': 0.})
                    c['rows'] += 1
                    if isinstance(u, (int, float)) and isinstance(v, (int, float)) and not isinstance(u, bool):
                        c['max_abs'] = max(c['max_abs'], abs(u - v))
            entry['trace_added_patterns'] = sorted(added)
            entry['trace_removed_patterns'] = sorted(removed)
            entry['trace_changed_patterns'] = changed
        report['conditions'][name] = entry
        lines.append(f'## {name}: passed {old.get("passed")} -> {new.get("passed")}; status {old.get("status")} -> {new.get("status")}')
        lines.append(f'  result: added {len(r["added"])}, removed {len(r["removed"])}, path-only {len(r["path"])}, changed {len(r["changed"])}')
        for k, x, y in r['changed']:
            lines.append(f'    CHANGED {k}: {str(x)[:120]} -> {str(y)[:120]}')
        if r['added']:
            lines.append('    added: ' + ', '.join(sorted({pattern(k) for k in r['added']}))[:1500])
        if r['removed']:
            lines.append('    removed: ' + ', '.join(sorted({pattern(k) for k in r['removed']}))[:1500])
        if 'trace_rows' in entry:
            lines.append(f'  trace rows {entry["trace_rows"]}; added {entry["trace_added_patterns"][:40]}; removed {entry["trace_removed_patterns"]}')
            for k, c in entry['trace_changed_patterns'].items():
                lines.append(f'    TRACE CHANGED {k}: rows {c["rows"]}, first row {c["first_row"]} {str(c["first_old"])[:60]} -> {str(c["first_new"])[:60]}, max_abs {c["max_abs"]:.3g}')
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'compare.json').write_text(json.dumps(report, indent=1, default=str) + '\n')
    (a.out / 'compare.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
