"""Check (e): the copied S2 RC1_H fixture with only the creation flag changed."""
import argparse
import gc
import hashlib
import importlib.metadata
import json
from pathlib import Path
import platform

import numpy as np
from experiments.common.snap_prototype import protocol
from s2_model import Model
from s2_step import step

p = argparse.ArgumentParser()
p.add_argument('--urdf', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
btn = protocol.button('A', a.urdf)
rows = []
for enabled in (False, True):
    m = Model(btn, .001, 'main', a.urdf, None, iterations=(10, 1),
              enable_external_forces_every_iteration=enabled)
    readback = m.scene.physx_system.get_enable_external_forces_every_iteration()
    assert readback == enabled
    q, v, measured = [], [], []
    for _ in range(2000):
        result = step(m, {}, 0, .6 * btn.Fp, 'qf')
        q.append(result['q'])
        v.append(result['v'])
        measured.append(result['P_meas'])
    q, v, measured = map(np.asarray, (q, v, measured))
    k, target = protocol.branch_linear(btn, 0)
    expected = target + .6 * btn.Fp / k
    error = float(np.max(np.abs(q[-250:] - expected)) / btn.T)
    stem = 'flag_on' if enabled else 'flag_off'
    np.savez_compressed(a.output / (stem + '.npz'), q=q, v=v, P_meas=measured,
                        t=np.arange(2000)*.001, P_cmd=np.full(2000, .6*btn.Fp))
    row = dict(flag=enabled, scene_flag_readback=readback, expected_q_over_T=expected/btn.T,
               q_tail_mean_over_T=float(np.mean(q[-250:])/btn.T), error_over_T=error,
               finite=bool(np.isfinite(q).all() and np.isfinite(v).all()),
               load_readback_error=float(np.max(np.abs(measured-.6*btn.Fp))),
               cfm_scale=m.link.cfm_scale, solver_iterations=m.iterations,
               stiffness_N_per_m=k, target_m=target, mass_kg=m.inertial['mass'],
               damping_N_s_per_m=btn.damping, T_m=btn.T, Fp_N=btn.Fp)
    rows.append(row)
    print(json.dumps(row), flush=True)
    m.close()
    del m
    gc.collect()
summary = dict(sapien=importlib.metadata.version('sapien'), python=platform.python_version(),
               numpy=np.__version__, urdf_sha256=hashlib.sha256(a.urdf.read_bytes()).hexdigest(),
               cases=rows, baseline_reproduced=abs(rows[0]['error_over_T']-.12813) < .0001,
               enabled_within_one_percent=rows[1]['error_over_T'] <= .01)
(a.output/'rc1_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
assert all(r['finite'] for r in rows)
assert summary['baseline_reproduced'], 'flag-off case did not reproduce the a3 RC1 error'
assert summary['enabled_within_one_percent'], 'flag-on RC1 equilibrium misses the 1% T gate'
