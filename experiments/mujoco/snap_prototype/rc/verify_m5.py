"""Offline audit of the full v2 matrix, without rerunning its dynamics."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from experiments.common.snap_prototype.protocol import BUTTONS,CASES,PROBE_CASES,button,load_profile,probe_profile
from experiments.common.snap_prototype.metrics import evaluate
from .m5 import GROUPS


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',type=Path,default=Path('build/experiments/snap_phase2/mujoco/m5'))
    args=ap.parse_args()
    rows=json.loads((args.output/'results.json').read_text())
    expected={(g,b,dt,c) for g in GROUPS for b in BUTTONS for dt in (.001,.004) for c in CASES+PROBE_CASES}
    assert {(r['group'],r['button'],r['dt'],r['case']) for r in rows}==expected
    assert len(rows)==len(expected)
    assert max(i for i,r in enumerate(rows) if not r['case'].startswith('C5')) < min(i for i,r in enumerate(rows) if r['case'].startswith('C5'))
    manifest=json.loads((args.output/'manifest.json').read_text())
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==digest for p,digest in manifest['sources'].items())
    assert hashlib.sha256((args.output.parent/'REVIEW_CONFIG.json').read_bytes()).hexdigest()==manifest['frozen_review_config_sha256']
    checked=[]
    max_projection=0.
    for r in rows:
        p=args.output/r['trace']
        meta=json.loads(p.with_suffix('.json').read_text())
        with np.load(p) as arrays: tr=dict(arrays)
        b=button(r['button']);probe=r['case'].startswith('C5')
        profile=probe_profile(r['case'],b,r['dt']) if probe else load_profile(r['case'],b,r['dt'])
        assert len(tr['q'])==profile.n_steps and np.array_equal(tr['t'],profile.t)
        assert np.array_equal(tr['P_cmd'],np.zeros(profile.n_steps) if probe else profile.P)
        if probe:assert np.array_equal(tr['probe_s'],profile.s)
        else:assert np.max(np.abs(tr['P_meas']-tr['P_cmd'])) < 1e-12*b.Fp
        assert np.max(np.abs(tr['applied_total']-tr['P_cmd']-tr['stop_force'])) < 1e-12*b.Fp
        assert set(np.unique(tr['z'])).issubset({0.,1.})
        assert meta['model_fingerprint_before']==meta['model_fingerprint_after']
        settings=meta['solver_settings']
        assert settings['armature']==0 and settings['damping']==b.damping
        assert settings['joint_stiffness']==0 and not settings['forcelimited']
        assert settings['gainprm'][2]==0 and settings['biasprm'][2]==0
        assert settings['solver']==2 and settings['integrator']==4
        assert all(w['number']==0 for w in meta['warnings'])
        if r['group']=='affine_L3_v2':
            assert np.all((tr['forward_count']>=1)&(tr['forward_count']<=81))
        else: assert np.all(tr['forward_count']==0) and np.all(tr['stop_force']==0)
        score=evaluate(tr,b,r['case'],r['dt'],meta,protocol_version=2)
        assert score==r['metrics']==meta['metrics']
        max_projection=max(max_projection,meta['contact_projection_max_error']/b.Fp)
        checked.append(dict(group=r['group'],button=b.name,dt=r['dt'],case=r['case'],raw_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),exact_score_equal=True))
    result=dict(traces=len(rows),all_scores_exact=True,model_parameters_unchanged=True,
                max_contact_projection_error_over_Fp=max_projection,checks=checked)
    (args.output/'verification.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='checks'}))


if __name__=='__main__':main()
