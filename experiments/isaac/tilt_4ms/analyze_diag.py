"""Summarize a tilt_diag run: per-step table around an event and phase statistics.

Usage: analyze_diag.py RUN_DIR [--from STEP --to STEP] [--stats]
"""
import argparse
import json
import math
from pathlib import Path


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def load(run):
    run = Path(run)
    import gzip
    path = run / 'diag.jsonl'
    diag = [json.loads(l) for l in (path.open() if path.exists() else gzip.open(str(path) + '.gz', 'rt'))]
    variant = diag[0].get('variant')
    diag = {r['step']: r for r in diag[1:]}
    trace = [json.loads(l) for l in (run / 'trace.jsonl').open()]
    rows = []
    for t in trace:
        d = diag.get(t['step'])
        if d is None:
            continue
        rows.append((t, d))
    return variant, rows


def summarize(t, d, side):
    stick = d['contacts'].get(f'{side}_stick', [])
    shell = d['contacts'].get('controller_body', [])
    probe_v = d['probe_vel']
    ball_mass = None
    return {
        'step': t['step'], 'phase': t['probe']['phase'],
        'qx': d['q'][0], 'qy': d['q'][1], 'qdx': d['qd'][0], 'qdy': d['qd'][1], 'click': d['q'][2],
        'cone': d['cone_angle_rad'][0 if side == 'left' else 1], 'cone_max': d['cone_max_rad'][0 if side == 'left' else 1],
        'n_stick': len(stick), 'f_stick': sum(c['force_n'] for c in stick),
        'sep_min': min((c['separation'] for c in stick), default=None),
        'normal_mean': [sum(c['normal'][k] * c['force_n'] for c in stick) / max(1e-12, sum(c['force_n'] for c in stick)) for k in range(3)] if stick else None,
        'f_shell': sum(c['force_n'] for c in shell),
        'probe_force': d['probe_force_n'], 'probe_pos': d['probe_pos'], 'probe_vel': probe_v,
        'stick_ke': d['stick_kinetic_j'], 'spring_pe': d['tilt_spring_potential_j'],
        'drive': d['drive_estimate'][:2], 'projected': d['projected_joint_force'][:2],
        'incoming': d['incoming_joint_force_stick'],
        'travel': t['travel'][f'{side}_x'], 'travel_y': t['travel'][f'{side}_y'],
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument('run')
    p.add_argument('--side', default='left')
    p.add_argument('--from', dest='start', type=int)
    p.add_argument('--to', dest='end', type=int)
    p.add_argument('--stats', action='store_true')
    a = p.parse_args()
    variant, rows = load(a.run)
    print('variant', variant)
    s = [summarize(t, d, a.side) for t, d in rows]
    phases = {}
    for r in s:
        phases.setdefault(r['phase'], []).append(r)
    if a.stats:
        for name, rs in phases.items():
            fs = [r['f_stick'] for r in rs]
            zero = sum(1 for r in rs if r['n_stick'] == 0)
            flips = sum(1 for x, y in zip(rs, rs[1:]) if (x['n_stick'] == 0) != (y['n_stick'] == 0))
            print(f"{name:9s} steps {len(rs):5d} stick contact mean {sum(fs)/len(fs):7.2f} N max {max(fs):7.2f} "
                  f"zero-contact steps {zero:4d} on/off flips {flips:4d} qy [{min(r['qy'] for r in rs):+.3f},{max(r['qy'] for r in rs):+.3f}] "
                  f"qx [{min(r['qx'] for r in rs):+.3f},{max(r['qx'] for r in rs):+.3f}] cone max {max(r['cone'] for r in rs):.4f}/{rs[0]['cone_max']:.4f} "
                  f"KE max {max(r['stick_ke'] for r in rs):.2e} J shell max {max(r['f_shell'] for r in rs):.2f} N")
    if a.start is not None:
        print('step phase      qy      qdy     qx      qdx    cone   nC  F_stick  sep_min   normal(mean)          probeF                 probe_pos              probe_vel            KE_stick  PE   drive_y  proj_y')
        for r in s:
            if a.start <= r['step'] <= a.end:
                nm = '' if r['normal_mean'] is None else '[' + ','.join(f'{x:+.2f}' for x in r['normal_mean']) + ']'
                pf = '[' + ','.join(f'{x:+.2f}' for x in (r['probe_force'] or [0, 0, 0])) + ']'
                pp = '[' + ','.join(f'{x*1e3:+.2f}' for x in r['probe_pos']) + ']'
                pv = '[' + ','.join(f'{x:+.3f}' for x in r['probe_vel']) + ']'
                sep = '' if r['sep_min'] is None else f"{r['sep_min']*1e3:+.3f}"
                print(f"{r['step']:5d} {r['phase']:6s} {r['qy']:+.4f} {r['qdy']:+7.3f} {r['qx']:+.4f} {r['qdx']:+7.3f} {r['cone']:.4f} {r['n_stick']:2d} {r['f_stick']:7.2f} {sep:>8s} {nm:22s} {pf:22s} {pp:24s} {pv:24s} {r['stick_ke']:.2e} {r['spring_pe']:.2e} {r['drive'][1]:+.4f} {r['projected'][1]:+.4f}")


if __name__ == '__main__':
    main()
