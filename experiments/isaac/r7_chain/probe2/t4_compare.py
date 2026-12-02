"""Per-case T4 comparison (v1 vs v2) and hold-window chatter, any backend (pure Python).

Usage: python3 -I t4_compare.py --suite-dir DIR --pair LABEL V1_DIR V2_DIR [--pair ...] --out OUT.json
A result dir is either a RoboTwin/MuJoCo suite dir (results.json + <case>/trace.jsonl) or an
Isaac campaign dir (T4_<case>/result.json + T4_<case>/trace.jsonl). Chatter = max - min of the
case's own joint (plan 'joint') over the rows whose probe phase is 'hold'; prismatic joints in mm,
revolute joints in degrees.
"""
import argparse
import json
import math
from pathlib import Path

CHATTER_CASES = ('L3', 'R3', 'Dpad_up', 'Dpad_down', 'Dpad_left', 'Dpad_right')


def load_case_results(path):
    path = Path(path)
    if (path / 'results.json').exists():
        rows = json.loads((path / 'results.json').read_text())['results']
        return {r['case']: {'status': r['status'], 'passed': r.get('physics_passed'),
                            'target_min': r.get('target_min'), 'termination': (r.get('termination') or {}).get('reason')}
                for r in rows}, lambda case: path / case / 'trace.jsonl'
    out = {}
    for d in sorted(path.glob('T4_*')):
        r = json.loads((d / 'result.json').read_text())
        s = r.get('score') or {}
        out[d.name[3:]] = {'status': r.get('status'), 'passed': r.get('passed'), 'target_min': s.get('target_min'),
                           'termination': (s.get('termination') or {}).get('reason')}
    return out, lambda case: path / ('T4_' + case) / 'trace.jsonl'


def chatter(trace, joint, prismatic):
    if not Path(trace).exists():
        return None
    values = []
    for line in Path(trace).read_text().splitlines():
        row = json.loads(line)
        if row.get('probe', {}).get('phase') != 'hold':
            continue
        joints = row.get('joints') or row.get('joint_positions')
        values.append(joints[joint])
    if not values:
        return None
    span = max(values) - min(values)
    return {'hold_rows': len(values), 'peak_to_peak': span * (1e3 if prismatic else 180 / math.pi),
            'unit': 'mm' if prismatic else 'deg', 'min': min(values), 'max': max(values)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--suite-file', required=True, help='ruling20_sdf303_v1.json (case plans)')
    p.add_argument('--pair', nargs=3, action='append', metavar=('LABEL', 'V1', 'V2'), required=True)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    plans = {c['case_id']: c['plan'] for c in json.loads(Path(a.suite_file).read_text())['cases']}
    report = {}
    for label, v1_dir, v2_dir in a.pair:
        entry = {'v1_dir': v1_dir, 'v2_dir': v2_dir, 'cases': {}}
        loaded = {}
        for version, d in (('v1', v1_dir), ('v2', v2_dir)):
            loaded[version] = load_case_results(d) if d != '-' else ({}, None)
        for case in plans:
            row = {}
            for version in ('v1', 'v2'):
                results, trace_of = loaded[version]
                row[version] = results.get(case)
                if case in CHATTER_CASES and trace_of and results.get(case):
                    joint = plans[case]['joint']
                    row[version + '_chatter'] = chatter(trace_of(case), joint, 'click' in joint or 'press' in joint)
            v1p = (row['v1'] or {}).get('passed')
            v2p = (row['v2'] or {}).get('passed')
            row['change'] = None if v1p is None or v2p is None else ('same' if v1p == v2p else ('fixed' if v2p else 'regressed'))
            entry['cases'][case] = row
        entry['counts'] = {v: sum(1 for c in entry['cases'].values() if (c[v] or {}).get('passed')) for v in ('v1', 'v2')}
        entry['completed'] = {v: sum(1 for c in entry['cases'].values() if c[v] and c[v]['status'] in ('passed', 'failed', 'failed_physics')) for v in ('v1', 'v2')}
        report[label] = entry
    Path(a.out).write_text(json.dumps(report, indent=1) + '\n')
    for label, entry in report.items():
        print('==', label, 'passed v1/v2', entry['counts'], 'completed', entry['completed'])
        for case, row in entry['cases'].items():
            if row['change'] != 'same' or case in CHATTER_CASES:
                fmt = lambda x: 'None' if not x else '%s %.4f' % (x['status'], x['target_min'] if x['target_min'] is not None else float('nan'))
                ch = ' '.join('%s pp %.4f %s' % (v, row[v + '_chatter']['peak_to_peak'], row[v + '_chatter']['unit'])
                              for v in ('v1', 'v2') if row.get(v + '_chatter'))
                print('  %-12s v1 %-28s v2 %-28s %-9s %s' % (case, fmt(row['v1']), fmt(row['v2']), row['change'], ch))


if __name__ == '__main__':
    main()
