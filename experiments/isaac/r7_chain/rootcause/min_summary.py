"""Tabulate minimal_stop.py outputs (one line per run; vel-sweep files listed separately)."""
import json
import sys
from pathlib import Path

for path in sorted(Path(p) for p in sys.argv[1:]):
    d = json.loads(path.read_text())
    a = d['args']
    if 'sweep' in d:
        print('SWEEP %-26s' % path.stem, ' '.join('k=%d:q=%.4f/qd=%+.3f/pqd=%+.4f' % (
            s['vel_iterations_last_step'], s['q']*1e3, s['qd'], s['probe_qd'] or 0) for s in d['sweep'][::2]))
        continue
    s, rb = d['summary'], d['readback']
    print('%-34s ext=%d it=%s dt=%.3f q[min,max]=[%.4f,%.4f] ptp=%.4f mean=%.4f sep=%s F=%.3f' % (
        path.stem, rb['external_forces_every_iteration'], rb['pad_iterations'], rb['dt'], s['q_min_mm'], s['q_max_mm'],
        s['q_ptp_mm'], s['q_mean_mm'], ('%.4f' % s['ball_key_separation_mm_mean']) if 'ball_key_separation_mm_mean' in s else '-',
        s['presser_key_force_n_mean']))
