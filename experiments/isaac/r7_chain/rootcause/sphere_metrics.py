"""Per-case metrics for the smaller-sphere diagnostic retry (RoboTwin T4 run dirs from rt_diag.py).

For each case: status, target_min, termination (reason, stroke), first real probe-shell contact
(ball-controller_body contact with min separation <= 0 or nonzero impulse): step, phase and key travel;
hold-phase mean probe penetration into the key and mean shell load.
Usage: python sphere_metrics.py --suite-file ruling20_sdf303_v1.json --clearance clearance.json --run LABEL DIR [--run ...] --out out.json
"""
import argparse
import json
from pathlib import Path

import numpy as np


def case_metrics(run, case_id, plan, travel, dt):
    res = {r['case']: r for r in json.loads((run / 'results.json').read_text())['results']}
    r = res.get(case_id)
    if r is None or not (run / case_id / 'trace.jsonl').exists():
        return None
    rows = [json.loads(line) for line in (run / case_id / 'trace.jsonl').read_text().splitlines()]
    link, joint = plan['link'], plan['joint']
    first_shell, hold_pen, hold_shell = None, [], []
    for row in rows:
        key_sep, shell_force, shell_touch = None, 0., False
        for c in row['contacts']:
            other = [b for b in c['bodies'] if b != 'test_ball']
            if len(other) != 1 or 'test_ball' not in c['bodies']:
                continue
            sep = min(p['separation_m'] for p in c['points'])
            force = sum(float(np.linalg.norm(p['impulse_ns'])) for p in c['points']) / dt
            if other[0] == link:
                key_sep = sep if key_sep is None else min(key_sep, sep)
            elif other[0] == 'controller_body':
                shell_force += force
                shell_touch = shell_touch or sep <= 0. or force > 0.
        if shell_touch and first_shell is None:
            q = row['joints'][joint]
            first_shell = {'step': row['step'], 'phase': row['probe']['phase'], 'key_travel_mm': q*1e3,
                           'key_travel_fraction': q/travel, 'probe_key_separation_mm': None if key_sep is None else key_sep*1e3}
        if row['probe']['phase'] == 'hold':
            if key_sep is not None:
                hold_pen.append(-key_sep)
            hold_shell.append(shell_force)
    term = r.get('termination') or {}
    return {'status': r['status'], 'target_min': r.get('target_min'), 'termination': term.get('reason'),
            'stroke_mm': None if term.get('stroke_m') is None else term['stroke_m']*1e3,
            'actual_progress_mm': None if term.get('actual_progress_m') is None else term['actual_progress_m']*1e3,
            'first_shell_contact': first_shell,
            'hold_penetration_mm_mean': float(np.mean(hold_pen))*1e3 if hold_pen else None,
            'hold_shell_force_n_mean': float(np.mean(hold_shell)) if hold_shell else None}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--suite-file', type=Path, required=True)
    p.add_argument('--run', nargs=2, action='append', metavar=('LABEL', 'DIR'), required=True)
    p.add_argument('--cases', nargs='+', default=['Guide', 'View', 'Menu', 'A'])
    p.add_argument('--clearance', type=Path, required=True, help='clearance.py output (current key travel)')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    suite = {c['case_id']: c for c in json.loads(a.suite_file.read_text())['cases']}
    travels = {k: v['travel_mm'] / 1e3 for k, v in json.loads(a.clearance.read_text())['cases'].items()}
    out = {}
    for label, run in a.run:
        run = Path(run)
        var = json.loads((run / 'diagnostic_variant.json').read_text())
        dt = var['readback']['left_stick_click']['scene_timestep']
        out[label] = {'variant': {k: var.get(k) for k in ('gamepad_iterations', 'external_forces_every_iteration', 'probe_radius_m')},
                      'readback_iterations': var['readback']['left_stick_click']['gamepad_iterations'],
                      'readback_flag': var['readback'].get('external_forces_every_iteration'), 'cases': {}}
        for case_id in a.cases:
            plan = suite[case_id]['plan']
            m = case_metrics(run, case_id, plan, travels[case_id], dt)
            if m is not None:
                out[label]['cases'][case_id] = m
                fs = m['first_shell_contact']
                print('%-22s %-6s %-14s tmin=%s term=%-11s stroke=%7.3f pen=%s shell=%s' % (
                    label, case_id, m['status'], None if m['target_min'] is None else round(m['target_min'], 4), m['termination'],
                    m['stroke_mm'] or float('nan'), None if m['hold_penetration_mm_mean'] is None else round(m['hold_penetration_mm_mean'], 4),
                    'none' if fs is None else 'step %d %s q=%.4f mm (%.0f%%)' % (fs['step'], fs['phase'], fs['key_travel_mm'], 100*fs['key_travel_fraction'])))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
