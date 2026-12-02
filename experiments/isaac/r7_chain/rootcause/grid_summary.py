"""Print one line per grid run dir: flag readback, gamepad iterations, pass count, failures, key target_min."""
import json
import sys
from pathlib import Path

CASES = ('L3', 'R3', 'View', 'Menu', 'Guide', 'A', 'Pair')
for d in sorted(Path(p) for p in sys.argv[1:]):
    if not (d / 'diagnostic_variant.json').exists():
        continue
    res = json.loads((d / 'results.json').read_text())
    var = json.loads((d / 'diagnostic_variant.json').read_text())
    rows = {x['case']: x for x in res['results']}
    fail = [c for c, x in rows.items() if x['status'] != 'passed']
    def tm(c):
        v = rows.get(c, {}).get('target_min')
        return 'None' if v is None else '%.3f' % v
    rb = var['readback']
    print('%-24s ext=%s it=%s pass=%2d/%d fail=%s %s' % (
        d.name, rb.get('external_forces_every_iteration'), rb['left_stick_click']['gamepad_iterations'],
        res['summary']['counts']['passed'], len(rows), fail, ' '.join('%s=%s' % (c, tm(c)) for c in CASES if c in rows)))
