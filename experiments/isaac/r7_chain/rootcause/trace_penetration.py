"""Ball-key penetration, key travel and shell load along a T4 trace (one line per sampled step).

Usage: python trace_penetration.py TRACE.jsonl JOINT KEY_LINK [--every N]
"""
import argparse
import json

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('trace')
p.add_argument('joint')
p.add_argument('key_link')
p.add_argument('--every', type=int, default=20)
p.add_argument('--dt', type=float, default=.004)
a = p.parse_args()
rows = [json.loads(line) for line in open(a.trace)]
first = next((r['step'] for r in rows if r['contacts']), None)
print('rows', len(rows), 'first contact step', first)
for r in rows:
    if first is None or r['step'] < first or (r['step'] - first) % a.every:
        continue
    key = shell = None
    for c in r['contacts']:
        other = [b for b in c['bodies'] if b != 'test_ball']
        if not other:
            continue
        sep = min(pt['separation_m'] for pt in c['points'])
        force = sum(sum(x*x for x in pt['impulse_ns'])**.5 for pt in c['points']) / a.dt
        if other[0] == a.key_link:
            key = (sep, force)
        elif other[0] == 'controller_body':
            shell = (sep, force)
    fmt = lambda v: 'none' if v is None else 'sep %+.4f mm F %.3f N' % (v[0]*1e3, v[1])
    print('+%4d %-9s q %.4f mm | key %s | shell %s' % (r['step'] - first, r['probe']['phase'], r['joints'][a.joint]*1e3, fmt(key), fmt(shell)))
    if r['probe']['phase'] in ('withdraw', 'observe', 'done'):
        break
