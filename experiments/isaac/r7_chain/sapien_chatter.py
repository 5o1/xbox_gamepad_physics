"""Read-only chatter metrics from existing RoboTwin/SAPIEN T4 traces (no simulation).

Usage: python3 -I sapien_chatter.py MERGED_OUT_DIR [--with-series]
Reads <dir>/rt.004/T4/{L3,R3}/trace.jsonl and rt.001 likewise, and the per-run summary
timestep. Writes {"report": metrics, "series": hold-window series or null} JSON to stdout.
The chatter_common module is inlined by the caller (piped) or importable from this dir.
"""
import json
import sys
from pathlib import Path

try:
    from chatter_common import metrics
except ImportError:  # piped execution: caller defines `metrics` first
    pass


def analyse(path, side, dt):
    rows = [json.loads(x) for x in Path(path).read_text().splitlines()]
    joint = side + '_stick_click'
    hold = [r for r in rows if r['probe']['phase'] == 'hold']
    upper = 0.00039999998989515007
    direction = -1.  # press along world -Z (plan direction); depth = -z
    t = [r['step'] * dt for r in hold]
    q = [r['joints'][joint] for r in hold]
    depth = [direction * r['probe']['pose'][2] for r in hold]
    contact = []
    for r in hold:
        total = [0., 0., 0.]
        for c in r['contacts']:
            if side + '_stick' in c['bodies']:
                for p in c['points']:
                    total = [a + b for a, b in zip(total, p['impulse_ns'])]
        contact.append(sum(v * v for v in total) ** .5 / dt)
    command = [direction * r['probe']['force_n'][2] for r in hold]
    out = metrics(t, q, upper, depth, contact, command)
    out['termination'] = hold[0]['probe']['termination'] if hold else None
    series = {'t_s': t, 'q_m': q, 'probe_depth_m': depth, 'contact_n': contact, 'command_n': command}
    return out, series


def main():
    root = Path(sys.argv[1])
    with_series = '--with-series' in sys.argv
    report, series = {}, {}
    for run in ('rt.004', 'rt.001'):
        dt = json.loads((root / run / 'summary.json').read_text())['timestep_s']
        for case, side in (('L3', 'left'), ('R3', 'right')):
            m, s = analyse(root / run / 'T4' / case / 'trace.jsonl', side, dt)
            report[f'{run}/{case}'] = m
            series[f'{run}/{case}'] = s
    print(json.dumps({'report': report, 'series': series if with_series else None}))


if __name__ == '__main__':
    main()
