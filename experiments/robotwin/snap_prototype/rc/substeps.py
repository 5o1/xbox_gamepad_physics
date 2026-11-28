"""Source transcription for a single fixed-base prismatic TGS frame.

Adapted from the prior bottoming diagnostic scalar_v561.py (not an engine hook).
DyCpuGpuArticulation.h: implicit drive / unilateral limit impulse updates;
DyFeatherstoneArticulation.cpp: prismatic position clamp. Validate against native
q, velocity, drive and limit impulses before interpreting predicted excursions.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from experiments.common.snap_prototype import protocol
from ..run_sapien import save_json


def frame(q, v, load, dt, npos, nvel, k, damping, target, upper,
          response, reciprocal, mode='force'):
    h = dt / npos
    a = h * (h*k + damping)
    if mode == 'force':
        x = 1 / (1 + a*response)
        bias, multiplier = k*x*h, -x*a
    else:
        x = 1 / (1 + a)
        bias, multiplier = k*x*reciprocal*h, -x*a*reciprocal
    v += load * dt * response
    qstart = q
    drive = lo = hi = 0.0
    events = []
    for it in range(npos+nvel):
        dp = q-qstart
        newdrive = drive if it >= npos else drive + v*multiplier + (target-qstart-dp)*bias
        v += (newdrive-drive)*response
        future = dp+v*h
        el, eh = qstart, upper-qstart
        limited, delta = False, 0.0
        if el+dp < 0 or el+future < 0:
            limited, nv = True, v
            if el+dp < 0:
                if it < npos:
                    nv = -(el+dp)/h*.7
            else:
                nv = -(el+dp)/h
            delta = max(lo+(nv-v)*reciprocal, 0)-lo
            lo += delta
        elif eh-dp < 0 or eh-future < 0:
            limited, nv = True, v
            if eh-dp < 0:
                if it < npos:
                    nv = (eh-dp)/h*.7
            else:
                nv = (eh-dp)/h
            delta = min(hi+(nv-v)*reciprocal, 0)-hi
            hi += delta
        if not limited:
            if v > 0:
                delta = max(-v*reciprocal, -lo)
                lo += delta
            else:
                delta = min(-v*reciprocal, -hi)
                hi += delta
        v += delta*response
        drive = newdrive
        if it < npos:
            q = max(0, min(upper, q+v*h))
        events.append(dict(iteration=it, q_over_T=q/upper, v=v,
                           drive_impulse=drive, low_impulse=lo, high_impulse=hi))
    return dict(q=q, v=v, drive=drive, limit=lo+hi, events=events)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data', type=Path, required=True)
    p.add_argument('--urdf', type=Path, required=True)
    a = p.parse_args()
    rows = []
    seen = set()
    for index in ('s1_index.json', 'ladder_index.json', 'paths_index.json', 'confirm_index.json'):
        if not (a.data/index).exists():
            continue
        for meta in json.loads((a.data/index).read_text()):
            if meta['raw_trace'] in seen:
                continue
            seen.add(meta['raw_trace'])
            if not meta['case_id'].startswith('RC2') or meta['button'] == 'Dpad_up' or not meta['solver_settings']['tgs']:
                continue
            tr = np.load(a.data/meta['raw_trace'])
            btn = protocol.button(meta['button'], a.urdf)
            native = tr['native'][-1]
            k, target = protocol.branch_linear(btn, 1)
            implicit = meta['candidate'] == 'implicit_target_control'
            load = float(tr['P_cmd'][-1])
            if implicit:
                target += load/k
                load = 0.0
            mode = meta['drive']['mode']
            if mode in ('acc', 'acceleration'):
                k /= btn.inertia
            damping = meta['drive']['damping']
            pred = frame(float(tr['q'][-2]), float(tr['v'][-2]), load, meta['dt'],
                         *meta['solver_settings']['iterations'], k, damping, target,
                         btn.T, float(native[6]), float(native[7]), mode=mode)
            errors = dict(q_over_T=abs(pred['q']-tr['q'][-1])/btn.T,
                          v=abs(pred['v']-tr['v'][-1]),
                          drive_over_Fp_dt=abs(pred['drive']-native[4])/(btn.Fp*meta['dt']),
                          limit_over_Fp_dt=abs(pred['limit']-native[10]-native[11])/(btn.Fp*meta['dt']))
            validated = errors['q_over_T'] <= 1e-4 and errors['drive_over_Fp_dt'] <= 1e-3 and errors['limit_over_Fp_dt'] <= 1e-3 and errors['v'] <= 1e-3
            positions = [e['q_over_T'] for e in pred['events']]
            rows.append(dict(candidate=meta['candidate'], dt=meta['dt'], button=btn.name,
                             case_id=meta['case_id'], path=meta['path'], raw_trace=meta['raw_trace'],
                             errors=errors, validated=bool(validated),
                             predicted_min_over_T=min(positions), predicted_max_over_T=max(positions),
                             predicted_excursion_over_T=max(positions)-min(positions),
                             native_final=native.tolist(), predicted=pred,
                             evidence_type='source transcription checked against native final state and impulses; not substep measurement'))
    save_json(a.data/'substep_predictions.json', rows)
    print('validated', sum(r['validated'] for r in rows), '/', len(rows))


if __name__ == '__main__':
    main()
