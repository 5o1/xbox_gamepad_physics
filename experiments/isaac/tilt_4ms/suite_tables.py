"""Per-case full-suite matrix for the Isaac 4 ms tilt diagnosis.

python3 suite_tables.py OUTPUT_ROOT [--tsv FILE] [--json FILE] VARIANT=LABEL ...
Reads <OUTPUT_ROOT>/<VARIANT>/T4_<case>/result.json for the 26 frozen v1 case ids.
"""
import json
import sys
from pathlib import Path

CASES = ['A', 'B', 'X', 'Y', 'LB', 'RB', 'View', 'Menu', 'Guide', 'Pair', 'L3', 'R3', 'Dpad_up', 'Dpad_down', 'Dpad_left',
         'Dpad_right', 'left_x_pos', 'left_x_neg', 'left_y_pos', 'left_y_neg', 'right_x_pos', 'right_x_neg', 'right_y_pos',
         'right_y_neg', 'LT', 'RT']


def main():
    args = sys.argv[1:]
    options = {}
    for key in ('--tsv', '--json'):
        if key in args:
            i = args.index(key); options[key] = args[i + 1]; del args[i:i + 2]
    root = Path(args[0])
    columns = [a.split('=', 1) for a in args[1:]]
    table = {}
    summary = []
    for variant, label in columns:
        executed = passed = 0
        meta = None
        for case in CASES:
            path = root / variant / f'T4_{case}' / 'result.json'
            if not path.exists():
                table.setdefault(case, {})[label] = None
                continue
            r = json.loads(path.read_text())
            score = r.get('score') or {}
            table.setdefault(case, {})[label] = {'status': r['status'], 'target_min': score.get('target_min')}
            if r['status'] in ('passed', 'failed_physics'):
                executed += 1
                passed += r['status'] == 'passed'
            if meta is None:
                meta = {'dt_s': r.get('dt_s'), 'scene_config': r.get('scene_config'),
                        'external_forces_every_iteration': (r.get('physx_configuration') or {}).get('enable_external_forces_every_iteration'),
                        'iterations': r.get('articulation_solver_iterations'), 'suite_id': r.get('suite_id', 'ruling20_sdf303_v1 (default)'),
                        'probe': 'v2 implicit drive rig' if 'probe_rig' in r else 'v1 free sphere, explicit force'}
        summary.append({'variant': variant, 'label': label, 'executed': executed, 'passed': passed, **(meta or {})})
    width = max(len(l) for _, l in columns)
    print('summary:')
    for s in summary:
        print(f"  {s['label']:{width}s} executed {s['executed']:2d}/26 passed {s['passed']:2d}  {json.dumps({k: s[k] for k in s if k not in ('variant', 'label', 'executed', 'passed')})}")
    head = 'case'.ljust(12) + ''.join(l[:16].rjust(17) for _, l in columns)
    print(head)
    lines = ['case\t' + '\t'.join(l for _, l in columns)]
    for case in CASES:
        cells = []
        for _, label in columns:
            v = table[case].get(label)
            if v is None:
                cells.append('-')
            else:
                mark = 'P' if v['status'] == 'passed' else ('F' if v['status'] == 'failed_physics' else 'E')
                cells.append(f"{mark} {v['target_min']:+.4f}" if isinstance(v['target_min'], float) else mark)
        print(case.ljust(12) + ''.join(c.rjust(17) for c in cells))
        lines.append(case + '\t' + '\t'.join(cells))
    if '--tsv' in options:
        Path(options['--tsv']).write_text('\n'.join(lines) + '\n')
    if '--json' in options:
        Path(options['--json']).write_text(json.dumps({'summary': summary, 'cases': table}, indent=1))


if __name__ == '__main__':
    main()
