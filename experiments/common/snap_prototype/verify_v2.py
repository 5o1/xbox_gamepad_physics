"""Regenerate Phase 1 references and verify only the two registered v2 changes.

Usage: python -m experiments.common.snap_prototype.verify_v2 --reference ROOT
The reference directory is read-only; generated evidence goes to --output.
"""
import argparse
import gc
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
from . import reference
from .metrics import evaluate
from .protocol import BUTTONS, button, dpad_probe_pose, load_profile


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--reference', type=Path, required=True)
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco/m1'))
    ap.add_argument('--legacy-ref', default='48b2779')
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    reference.OUT = args.output
    legacy_source = subprocess.check_output(['git', 'show', args.legacy_ref + ':experiments/common/snap_prototype/metrics.py'], text=True)
    namespace = {'__name__': __package__ + '.legacy_metrics', '__package__': __package__}
    exec(compile(legacy_source, '<frozen Phase 1 evaluator>', 'exec'), namespace)
    accepted = json.loads((args.reference / 'convergence_summary.json').read_text())['accepted_h']
    historical = json.loads((args.reference / 'accepted_metrics.json').read_text())
    results = {'accepted_h': accepted, 'legacy_metrics_sha256': hashlib.sha256(legacy_source.encode()).hexdigest(), 'v1': [], 'C2b': []}
    # Three historical cells, regenerated because saved fine references are decimated.
    for backend, name, case in [('continuous_reference', 'A', 'C1_ramp'), ('reduced_reference', 'Guide', 'C4_tap'), ('continuous_reference', 'Dpad_up', 'C2b_hold_1.1_from_released')]:
        b = button(name)
        tr, meta = reference.simulate(b, case, accepted, backend)
        old = namespace['evaluate'](tr, b, case, accepted, meta)
        new = evaluate(tr, b, case, accepted, meta, protocol_version=1)
        stored = next(r['metrics'] for r in historical if r['backend'] == backend and r['button'] == name and r['case_id'] == case)
        assert old == new
        assert stored == new, 'Regeneration differs from the stored Phase 1 quantities'
        results['v1'].append(dict(backend=backend, button=name, case=case, exact_legacy_equal=True, exact_historical_equal=True, metrics=new))
        del tr
        gc.collect()
    for backend in ('continuous_reference', 'reduced_reference'):
        for name in BUTTONS:
            b = button(name)
            case = 'C2b_hold_1.1_from_released'
            tr, meta = reference.simulate(b, case, accepted, backend)
            score = evaluate(tr, b, case, accepted, meta)
            assert score['K3']['pass']
            results['C2b'].append(dict(backend=backend, button=name, K3=score['K3']))
            del tr
            gc.collect()
    b = button('A')
    p = load_profile(case, b, .001)
    tr = dict(t=p.t, P_cmd=p.P, P_meas=p.P.copy(), q=np.full(p.n_steps, b.T), v=np.zeros(p.n_steps), z=np.ones(p.n_steps))
    tr['q'][(p.t >= 1) & (p.t < 3)] = 0
    results['synthetic_up_K3'] = evaluate(tr, b, case, .001)['K3']
    assert not results['synthetic_up_K3']['pass']
    # Analytic tangency: center - rotated load point is radius * rotated normal.
    arc_checks = []
    for radius in (.004, .007):
        s = np.array([-.01, 0, .45*button('Dpad_up').T, button('Dpad_up').T])
        center, rot = dpad_probe_pose(s, radius)
        point = np.einsum('...ij,j->...i', rot, [0, .01, 0])
        normal = rot[..., :, 2]
        error = float(np.max(np.abs(center - point - radius*normal)))
        assert error < 1e-15
        assert np.allclose(rot @ np.swapaxes(rot, -1, -2), np.eye(3), atol=1e-15)
        arc_checks.append(dict(radius_m=radius, max_tangency_error_m=error))
    results['arc_checks'] = arc_checks
    (args.output / 'verification.json').write_text(json.dumps(results, indent=2))
    print(json.dumps(dict(v1_exact=3, C2b_pass=8, synthetic_up_fails=True, arc_checks=arc_checks)))


if __name__ == '__main__':
    main()
