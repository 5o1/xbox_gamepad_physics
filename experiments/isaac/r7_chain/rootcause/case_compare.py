"""Per-case comparison of frozen-suite run dirs (results.json): base vs branch pairs."""
import json
import sys
from pathlib import Path


def load(run):
    path = Path(run)
    if (path / 'results.json').exists():
        return {r['case']: (r['status'], r.get('target_min')) for r in json.loads((path / 'results.json').read_text())['results']}
    out = {}
    for d in sorted(path.glob('T4_*')):
        r = json.loads((d / 'result.json').read_text())
        out[d.name[3:]] = (r.get('status'), (r.get('score') or {}).get('target_min'))
    return out


for pair in sys.argv[1:]:
    label, base, branch = pair.split(',')
    a, b = load(base), load(branch)
    passed = lambda m: sum(1 for s, _ in m.values() if s == 'passed')
    diffs = {c: (a.get(c), b.get(c)) for c in sorted(set(a) | set(b)) if a.get(c) != b.get(c)}
    print(f'{label}: base {passed(a)}/{len(a)} branch {passed(b)}/{len(b)}; differing cases {len(diffs)}')
    for c, (x, y) in diffs.items():
        f = lambda v: 'None' if v is None else f"{v[0]} {('%.4f' % v[1]) if isinstance(v[1], float) else v[1]}"
        print(f'   {c}: {f(x)} -> {f(y)}')
