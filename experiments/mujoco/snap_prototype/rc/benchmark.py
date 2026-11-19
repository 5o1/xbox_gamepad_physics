"""Pinned CPU timings: 1,000 warmups and 12,000 measured physics steps.

Measures relay selection + load/pose write + engine step, excluding trace I/O.
Both point tap and r7 probe repeat their full registered outer-held profile.
"""
import argparse
import json
import os
from pathlib import Path
import time
import mujoco as mj
import numpy as np
from experiments.common.snap_prototype.protocol import BUTTONS, button, load_profile, probe_profile, dpad_probe_pose
from .ladder import candidates, models, predictive_stop, solved_predictor


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, default=Path('build/experiments/snap_phase2/mujoco'))
    ap.add_argument('--steps', type=int, default=12000)
    ap.add_argument('--candidates', nargs='*')
    args = ap.parse_args()
    if len(os.sched_getaffinity(0)) != 1:
        raise RuntimeError('Pin to one allowed CPU using taskset')
    rows = []
    for c in candidates():
        if args.candidates and c.name not in args.candidates:
            continue
        if c.integrator != 'discrete':
            continue  # Unstable trajectories are not meaningful throughput baselines.
        for name in BUTTONS:
            b = button(name)
            for outer_dt in (.001, .004):
                h = c.physics_dt or outer_dt
                nsub = round(outer_dt/h)
                for case in ('C4_tap', 'C5t@r7'):
                    probe = case.startswith('C5')
                    p = probe_profile(case, b, outer_dt) if probe else load_profile(case, b, outer_dt)
                    ms, d, _, _ = models(b, h, p.radius_m if probe else None, c)
                    d.userdata[:2] = [b.T, b.inertia]
                    centers = None
                    if probe:
                        centers = dpad_probe_pose(p.s, p.radius_m)[0] if b.kind == 'revolute' else np.column_stack((np.zeros(p.n_steps), np.zeros(p.n_steps), p.radius_m-p.s))
                    old_passive, old_control = mj.get_mjcb_passive(), mj.get_mjcb_control()
                    if c.callback:
                        mj.set_mjcb_passive(predictive_stop)
                    if c.contact_aware:
                        mj.set_mjcb_control(solved_predictor(mj.MjData(ms[0])))
                    samples = np.empty(args.steps)
                    try:
                        for i in range(args.steps+1000):
                            j = (i//nsub) % p.n_steps
                            begin = time.perf_counter_ns()
                            q, z = d.qpos[0], int(d.userdata[3])
                            if z == 0 and q >= b.q_p:
                                z = 1
                            elif z == 1 and q <= b.q_r:
                                z = 0
                            d.userdata[3] = z
                            m = ms[z]
                            d.qfrc_applied[0] = 0 if probe else p.P[j]
                            if probe:
                                d.mocap_pos[0] = centers[j]
                            mj.mj_step(m, d)
                            end = time.perf_counter_ns()
                            if i >= 1000:
                                samples[i-1000] = (end-begin)/1000
                    finally:
                        mj.set_mjcb_passive(old_passive)
                        mj.set_mjcb_control(old_control)
                    dest = args.output/'benchmark'/c.name/f'dt{outer_dt:g}'/name/(case+'.npy')
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    np.save(dest, samples)
                    rows.append(dict(candidate=c.name, button=name, outer_dt=outer_dt, physics_dt=h, case=case,
                                     samples=args.steps, warmup=1000, core=next(iter(os.sched_getaffinity(0))),
                                     step_us=float(np.median(samples)), p90_us=float(np.percentile(samples, 90)),
                                     mean_us=float(np.mean(samples)), outer_us=float(np.mean(samples))*nsub))
        print(c.name, 'benchmarked', flush=True)
        (args.output/'benchmark.json').write_text(json.dumps(rows, indent=2))


if __name__ == '__main__':
    main()
