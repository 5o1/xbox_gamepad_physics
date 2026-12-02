"""Per-case baseline vs candidate tables from campaign result.json files.

Reads output/<label>/<condition>/result.json only; no scoring is recomputed.
Writes summary.json and tables.md under --out. A case "differs" when its
pass/fail or status differs, or when any listed key value differs by more than
--rtol relative (default 0: any change in the recorded float).
"""
import argparse
import json
import math
from pathlib import Path

KEYS = {
    'readback': ['automatic_preload_preserved', 'root_fixed', 'root_delta_m', 'bound_click_effort_n'],
    'T1': ['trigger_force_n', 'predicted_force_n', 'transition_window_n', 'low_force_max_signal_or_fraction',
           'max_angle_error_deg', 'final_travel', 'final_raw_fraction'],
    'T2': ['stable_min', 'stable_max', 'stable_middle_time_fraction', 'middle_time_fraction'],
    'T3P': ['fixture_valid', 'hold_tilt_min_deg', 'hold_signal_max', 'positive_tail_signal_min',
            'unloaded_signal_max', 'final_signal', 'cap_radius_m', 'point_local_m'],
    'T4': ['target_min', 'target_max', 'target_threshold', 'signal_passed', 'no_misfires', 'misfires',
           'return_time_after_withdraw_s', 'return_passed', 'internal_pairs', 'contact_observed',
           'joint_limit_excess', 'termination'],
}


def extract(result, test):
    out = {'status': result.get('status'), 'passed': result.get('passed'), 'error': result.get('error')}
    source = result.get('score', result) if test == 'T4' else result
    for key in KEYS[test]:
        if key in ('final_travel', 'final_raw_fraction'):
            final = result.get('final') or {}
            out[key] = final.get(key.split('_', 1)[1])
        else:
            out[key] = source.get(key)
    if test != 'T4':
        out['raw_q_range_m'] = result.get('raw_q_range_m')
    return out


def differs(a, b, rtol):
    if isinstance(a, dict) and isinstance(b, dict):
        return set(a) != set(b) or any(differs(a[k], b[k], rtol) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) != len(b) or any(differs(x, y, rtol) for x, y in zip(a, b))
    if isinstance(a, bool) or isinstance(b, bool) or not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
        return a != b
    if math.isclose(a, b, rel_tol=rtol, abs_tol=0.):
        return False
    return True


def fmt(v):
    if isinstance(v, float):
        return f'{v:.6g}'
    if isinstance(v, list):
        return '[' + ', '.join(fmt(x) for x in v) + ']'
    if isinstance(v, dict):
        return '{' + ', '.join(f'{k}: {fmt(x)}' for k, x in v.items()) + '}' if v else '{}'
    return str(v)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--labels', default='baseline,r7')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--rtol', type=float, default=0.)
    a = p.parse_args()
    base, cand = a.labels.split(',')
    names = sorted({d.name for label in (base, cand) for d in (a.root / 'output' / label).iterdir()
                    if (d / 'result.json').exists() and not d.name.startswith('pre_wrapper')})
    order = ['readback', 'T1', 'T2', 'T3P', 'T4']
    rows = []
    for name in names:
        test = name.split('_', 1)[0]
        if test not in KEYS:
            continue
        values = {}
        for label in (base, cand):
            path = a.root / 'output' / label / name / 'result.json'
            values[label] = extract(json.loads(path.read_text()), test) if path.exists() else None
        changed = None
        if values[base] and values[cand]:
            changed = [k for k in values[base] if differs(values[base][k], values[cand][k], a.rtol)]
        rows.append({'id': name, 'test': test, base: values[base], cand: values[cand], 'changed_keys': changed})
    rows.sort(key=lambda r: (order.index(r['test']), r['id']))
    a.out.mkdir(parents=True, exist_ok=True)
    counts = {}
    for r in rows:
        c = counts.setdefault(r['test'], {base: 0, cand: 0, 'total': 0})
        c['total'] += 1
        for label in (base, cand):
            c[label] += bool(r[label] and r[label]['passed'])
    (a.out / 'summary.json').write_text(json.dumps({'labels': [base, cand], 'rtol': a.rtol, 'pass_counts': counts,
                                                    'rows': rows}, indent=2) + '\n')
    lines = [f'Pass counts ({base} / {cand} / total):', '']
    lines += [f'- {t}: {c[base]} / {c[cand]} / {c["total"]}' for t, c in counts.items()]
    for test in order:
        group = [r for r in rows if r['test'] == test]
        if not group:
            continue
        keys = ['status', 'passed'] + KEYS[test] + (['raw_q_range_m'] if test != 'T4' else [])
        lines += ['', f'### {test}', '', '| case | key | ' + base + ' | ' + cand + ' | differs |', '|---|---|---|---|---|']
        for r in group:
            for k in keys:
                b = r[base].get(k) if r[base] else None
                c = r[cand].get(k) if r[cand] else None
                mark = 'yes' if r['changed_keys'] and k in r['changed_keys'] else ''
                lines.append(f'| {r["id"]} | {k} | {fmt(b)} | {fmt(c)} | {mark} |')
    lines += ['', '### Cases with any difference', '']
    for r in rows:
        if r['changed_keys']:
            lines.append(f'- {r["id"]}: ' + ', '.join(f'{k} {fmt(r[base][k])} -> {fmt(r[cand][k])}' for k in r['changed_keys']))
    (a.out / 'tables.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines[:8]))


if __name__ == '__main__':
    main()
