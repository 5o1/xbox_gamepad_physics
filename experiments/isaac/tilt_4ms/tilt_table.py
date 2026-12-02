"""Per-run table for stick-tilt cases from tilt_diag outputs.

Usage: tilt_table.py OUTPUT_ROOT VARIANT [VARIANT ...] [--json FILE]
For each <OUTPUT_ROOT>/<VARIANT>/T4_<case> with diag.jsonl(.gz) and result.json:
  plateau: the press steps after the pushed hinge first stops advancing (|dq| < 2e-4 rad/step for 5 steps)
  cone_plateau_rad: median shaft angle over the first 25 plateau steps
  gap_to_native_cone_rad: 0.998 * max_angle - cone_plateau_rad (native cone stop; 0.998 is the builder's scale)
  outward_qd_median: median reported velocity of the pushed hinge (signed outward) over those steps
  qd_flip_rate: fraction of plateau steps where the pushed hinge velocity changes sign
  press: termination reason, step, force; peak stick contact (sum of point forces) and deepest separation in press
"""
import gzip
import json
import statistics
import sys
from pathlib import Path

NATIVE_SCALE = .998


def rows(run):
    path = run / 'diag.jsonl'
    stream = path.open() if path.exists() else gzip.open(str(path) + '.gz', 'rt')
    diag = [json.loads(line) for line in stream]
    return diag[0].get('variant'), {r['step']: r for r in diag[1:]}


def table(root, variant):
    out = []
    for run in sorted((root / variant).glob('T4_*')):
        case = run.name[3:]
        if not (case.startswith('left_') or case.startswith('right_')):
            continue
        result = json.loads((run / 'result.json').read_text())
        score = result.get('score') or {}
        try:
            meta, diag = rows(run)
        except FileNotFoundError:
            out.append({'variant': variant, 'case': case, 'status': result['status'], 'target_min': score.get('target_min'), 'diag': False})
            continue
        trace = [json.loads(line) for line in (run / 'trace.jsonl').open()]
        side = case.split('_')[0]; axis = case.split('_')[1]; sign = 1 if case.endswith('pos') else -1
        k = 0 if axis == 'x' else 1
        cone_index = 0 if side == 'left' else 1
        press = [(t, diag[t['step']]) for t in trace if t['probe']['phase'] == 'press' and t['step'] in diag]
        loaded = [(t, diag[t['step']]) for t in trace if t['probe']['phase'] in ('press', 'hold') and t['step'] in diag]
        q = [d['q'][k] * sign for _, d in loaded]
        start = None
        for i in range(len(q) - 6):
            if q[i] > .3 and all(abs(q[i + j + 1] - q[i + j]) < 2e-4 for j in range(5)):
                start = i
                break
        record = {'variant': variant, 'case': case, 'status': result['status'], 'target_min': score.get('target_min'),
                  'termination': {k2: (score.get('termination') or {}).get(k2) for k2 in ('reason', 'step', 'force_norm_n', 'signal')},
                  'iterations': result.get('articulation_solver_iterations'), 'device': None,
                  'external_forces_every_iteration': (result.get('physx_configuration') or {}).get('enable_external_forces_every_iteration'),
                  'dt_s': result.get('dt_s'), 'diag_variant': meta}
        contact = [sum(c['force_n'] for c in d['contacts'].get(f'{side}_stick', [])) for _, d in press]
        seps = [c['separation'] for _, d in press for c in d['contacts'].get(f'{side}_stick', [])]
        record['press_peak_contact_n'] = max(contact) if contact else None
        record['press_min_separation_mm'] = min(seps) * 1e3 if seps else None
        if start is not None:
            window = loaded[start:start + 25]
            cone = [d['cone_angle_rad'][cone_index] for _, d in window]
            qd = [d['qd'][k] * sign for _, d in window]
            native = NATIVE_SCALE * window[0][1]['cone_max_rad'][cone_index]
            record.update(plateau_step=window[0][0]['step'], cone_plateau_rad=statistics.median(cone),
                          gap_to_native_cone_rad=native - statistics.median(cone),
                          outward_qd_median=statistics.median(qd),
                          qd_flip_rate=sum(1 for a, b in zip(qd, qd[1:]) if a * b < 0) / max(1, len(qd) - 1),
                          plateau_phase=window[0][0]['probe']['phase'],
                          plateau_contact_n=statistics.median(sum(c['force_n'] for c in d['contacts'].get(f'{side}_stick', [])) for _, d in window))
        out.append(record)
    return out


def main():
    args = sys.argv[1:]
    target = None
    if '--json' in args:
        i = args.index('--json'); target = args[i + 1]; del args[i:i + 2]
    root = Path(args[0])
    records = [r for v in args[1:] for r in table(root, v)]
    for r in records:
        if not r.get('diag', True):
            print(f"{r['variant']:22s} {r['case']:12s} {r['status']:14s} {r['target_min']:+.4f}  (no diag)")
            continue
        t = r['termination']
        f = lambda key, fmt: format(r[key], fmt) if r.get(key) is not None else '-'
        print(f"{r['variant']:22s} {r['case']:12s} {r['status']:14s} {r['target_min']:+.4f} term {t['reason']}@{t['step']} F={t['force_norm_n'] or 0:5.2f} "
              f"plateau@{r.get('plateau_step','-')}{(r.get('plateau_phase') or '-')[0]} cone {f('cone_plateau_rad','.4f')} gap {f('gap_to_native_cone_rad','+.4f')} "
              f"qd_out {f('outward_qd_median','+.2f')} flip {f('qd_flip_rate','.2f')} Fpl {f('plateau_contact_n','.2f')} "
              f"Fpk {f('press_peak_contact_n','.1f')} sep {f('press_min_separation_mm','+.3f')}")
    if target:
        Path(target).write_text(json.dumps(records, indent=1))


if __name__ == '__main__':
    main()
