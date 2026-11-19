"""Offline reproduction of saved scores and subsystem-boundary evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from experiments.common.snap_prototype.metrics import evaluate
from experiments.common.snap_prototype.protocol import button, load_profile, probe_profile, dpad_probe_pose
from .ladder import candidates, models


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco'))
    ap.add_argument('--fork-source', type=Path)
    args = ap.parse_args()
    output = args.output
    rows = []
    for c in candidates():
        rows.extend(json.loads((output/(c.name+'.json')).read_text()))
    checks = []
    max_projection = 0.
    for r in rows:
        path = output/r['trace']
        meta = json.loads(path.with_suffix('.json').read_text())
        with np.load(path) as data:
            tr = dict(data)
        b = button(r['button'])
        load_error = None
        p = probe_profile(r['case'], b, r['outer_dt']) if r['case'].startswith('C5') else load_profile(r['case'], b, r['outer_dt'])
        nsub = round(r['outer_dt']/r['physics_dt'])
        assert len(tr['q']) == p.n_steps*nsub
        assert np.array_equal(tr['t'], np.arange(len(tr['q']))*r['physics_dt'])
        if r['case'].startswith('C5'):
            assert np.array_equal(tr['probe_s'], np.repeat(p.s, nsub))
            max_projection = max(max_projection, meta['contact_projection_max_error']/b.Fp)
        else:
            assert np.array_equal(tr['P_cmd'], np.repeat(p.P, nsub))
            load_error = float(np.max(np.abs(tr['P_meas']-tr['P_cmd']))/b.Fp)
            if not r['warning_count']:
                assert load_error < 1e-12
        assert r['settings']['armature'] == 0
        assert r['settings']['damping'] == b.damping
        if r['candidate'] in ('default', 'click') and not r['case'].startswith('C5'):
            crossing = r['first_crossing']
            assert crossing['q_start_T'] < 1 < crossing['q_end_T']
            assert crossing['limit_rows'] == 0 and crossing['limit_impulse'] == 0
        score = evaluate(tr, b, r['case'], r['physics_dt'], meta)
        assert score == r['metrics']
        checks.append(dict(candidate=r['candidate'], button=b.name, dt=r['outer_dt'], case=r['case'],
                           exact_score_equal=True,
                           load_readback_error_over_Fp=load_error,
                           unstable_diagnostic=bool(r['warning_count']),
                           stop_work=float(np.sum(tr['stop_force']*(tr['q']-tr['q_start']))),
                           max_stop_work_per_step=float(np.max(tr['stop_force']*(tr['q']-tr['q_start']))),
                           raw_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    # Check the shared path against MuJoCo's actual hinge/cap transformations.
    arc = []
    b = button('Dpad_up')
    for radius in (.004, .007):
        ms, d, _, _ = models(b, .001, radius, candidates()[1])
        m = ms[0]
        cap = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, 'cap')
        for s in (-.01, 0., .45*b.T, b.T):
            center, _ = dpad_probe_pose(s, radius)
            d.qpos[0] = s
            d.mocap_pos[0] = center
            mj.mj_forward(m, d)
            rot = d.geom_xmat[cap].reshape(3, 3)
            top = d.geom_xpos[cap]+rot@np.array([0, 0, .0005])
            err = float(np.linalg.norm(center-top-radius*rot[:, 2]))
            assert err < 1e-15
            arc.append(dict(radius_m=radius, s=s, center_error_m=err))
    result = dict(traces=len(rows), checks=checks, native_arc_checks=arc,
                  max_contact_projection_error_over_Fp=max_projection,
                  scripts={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for folder in ('experiments/common/snap_prototype', 'experiments/mujoco/snap_prototype') for p in Path(folder).rglob('*') if p.is_file() and p.suffix in ('.py', '.c', '.json')},
                  shared_library_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(mj.__file__).parent.glob('libmujoco.so*')})
    if args.fork_source:
        import subprocess
        result['fork_commit'] = subprocess.check_output(['git', '-C', str(args.fork_source), 'rev-parse', 'HEAD'], text=True).strip()
        paths = ('src/engine/engine_core_constraint.c', 'src/engine/engine_forward.c', 'src/engine/engine_passive.c', 'include/mujoco/mjplugin.h')
        result['fork_files'] = {p: hashlib.sha256((args.fork_source/p).read_bytes()).hexdigest() for p in paths}
    (output/'verification.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(dict(traces=len(rows), native_arc_checks=len(arc), max_contact_projection_error_over_Fp=max_projection)))


if __name__ == '__main__':
    main()
