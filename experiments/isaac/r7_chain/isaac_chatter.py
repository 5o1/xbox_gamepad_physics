"""Chatter metrics and per-step characterization from phase-4 Isaac diagnostic outputs.

T4 runs: trace.jsonl (tracked runner: probe phase, PD target, commanded force) joined
with diag_contacts.jsonl (+ diag_substeps.jsonl when physics substeps were used).
Point-force runs: trace.jsonl from point_force_diag.py (applied force is the command).
Inferred click joint force decomposition, along +q (pressed = body -Z; root orientation
identity, so body = world): joint axial force on left_stick_x_frame from the incoming
wrench, minus actuation, spring k*(0-q), drive damping d*(0-qd) and viscous c*(0-qd);
the remainder is attributed to the limit. It is checked against mid-travel samples
(0.01 mm < q < 0.39 mm), where no limit can act.
"""
import argparse
import json
from pathlib import Path

import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))  # run with -I: sibling module
from chatter_common import metrics  # noqa: E402

UPPER = 0.00039999998989515007


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def decompose(r, static, side):
    joint = side + '_stick_click'
    rot1 = static['joint_frames'][joint]['localRot1_wxyz']
    link = side + '_stick_x_frame'
    f_in = R(r['body_pose_w'][link][3:]) @ R(rot1) @ np.asarray(r['incoming_joint_wrench_raw'][link][:3])
    along = -float(f_in[2])
    q, qd = r['q'][joint], r['qd'][joint]
    k = static['dof']['stiffness'][joint]
    d = static['dof']['damping'][joint]
    c = static['dof']['friction'][joint][2]
    act = r['native_actuation_n'][joint]
    spring, damping, viscous = k * (0. - q), d * (0. - qd), c * (0. - qd)
    return {'joint_force_plus_q_n': along, 'actuation_n': act, 'spring_n': spring, 'drive_damping_n': damping,
            'viscous_n': viscous, 'drive_total_n': spring + damping, 'limit_inferred_n': along - (act + spring + damping + viscous)}


SCALE = {'contact': 1}


def stick_contact(r, side):
    # Contact views convert impulse with the 4 ms sample dt; with physics substeps the impulse is
    # per physics step, so multiply by the substep count (set per run in t4()).
    return SCALE['contact'] * sum(p['force_norm_n'] for e in r['pairs'] if e['sensor'] == side + '_stick' for p in e['pairs'])


def t4(d, side='left'):
    static = json.loads((d / 'diag_static.json').read_text())
    trace = [json.loads(x) for x in (d / 'trace.jsonl').read_text().splitlines()]
    diag = [json.loads(x) for x in (d / 'diag_contacts.jsonl').read_text().splitlines()]
    sub = [json.loads(x) for x in (d / 'diag_substeps.jsonl').read_text().splitlines()] if (d / 'diag_substeps.jsonl').exists() else []
    n = min(len(trace), len(diag))
    substeps = static['variant'].get('physics_substeps_per_sample', 1)
    SCALE['contact'] = substeps
    pdt = static['physics']['get_physics_dt']
    by_sample = {}
    for r in sub:
        by_sample.setdefault(r['sample'], []).append(r)
    steps = []  # per physics step
    for i in range(n):
        tr = trace[i]
        for r in by_sample.get(i, []) + [diag[i]]:
            steps.append((i, tr, r))
    hold = [(i, tr, r) for i, tr, r in steps if tr['probe']['phase'] == 'hold']
    t = [k * pdt for k in range(len(hold))]
    q = [r['q'][side + '_stick_click'] for _, _, r in hold]
    depth = [-r['probe_pos_w'][2] for _, _, r in hold]
    contact = [stick_contact(r, side) for _, _, r in hold]
    command = [-tr['probe']['force_n'][2] for _, tr, _ in hold]
    m = metrics(t, q, UPPER, depth, contact, command)
    dec = [decompose(r, static, side) for _, _, r in steps]
    mid = [x['limit_inferred_n'] for x, (_, _, r) in zip(dec, steps) if 1e-5 < r['q'][side + '_stick_click'] < 3.9e-4]
    hold_dec = [decompose(r, static, side) for _, _, r in hold]
    at_stop = [x['limit_inferred_n'] for x, (_, _, r) in zip(hold_dec, hold) if r['q'][side + '_stick_click'] >= UPPER - 1e-9]
    below = [x['limit_inferred_n'] for x, (_, _, r) in zip(hold_dec, hold) if r['q'][side + '_stick_click'] < UPPER - 1e-6]
    m.update(physics_dt_s=pdt, substeps_per_sample=substeps, score=json.loads((d / 'result.json').read_text()).get('score', {}).get('target_min'),
             status=json.loads((d / 'result.json').read_text()).get('status'),
             limit_inference_check_mid_travel_abs_max_n=float(np.abs(mid).max()) if mid else None, mid_travel_steps=len(mid),
             limit_inferred_at_stop_mean_n=float(np.mean(at_stop)) if at_stop else None,
             limit_inferred_below_stop_abs_max_n=float(np.abs(below).max()) if below else None,
             command_cap_n=16.0, probe_velocity_peak_to_peak_m_s=float(np.ptp([-r['probe_lin_vel_w'][2] for _, _, r in hold])),
             qd_min=float(min(r['qd'][side + '_stick_click'] for _, _, r in hold)), qd_max=float(max(r['qd'][side + '_stick_click'] for _, _, r in hold)),
             variant=static['variant'], scene=static['physics']['scenes'])
    table = []
    for (i, tr, r), x in list(zip(hold, hold_dec))[:24]:
        table.append({'sample': i, 'substep': r.get('substep'), 'q_mm': r['q'][side + '_stick_click'] * 1e3,
                      'qd_m_s': r['qd'][side + '_stick_click'], 'limit_active': r['q'][side + '_stick_click'] >= UPPER - 1e-9,
                      **{k: round(v, 4) for k, v in x.items()}, 'contact_n': stick_contact(r, side),
                      'probe_z_mm': r['probe_pos_w'][2] * 1e3, 'probe_vz_m_s': r['probe_lin_vel_w'][2],
                      'pd_target_z_mm': tr['probe']['target_m'][2] * 1e3, 'pd_command_z_n': tr['probe']['force_n'][2],
                      'pd_command_norm_n': float(np.linalg.norm(tr['probe']['force_n'])), 'cap_n': 16.0})
    series = {'t_s': t, 'q_m': q, 'probe_depth_m': depth, 'contact_n': contact, 'command_n': command,
              'qd': [r['qd'][side + '_stick_click'] for _, _, r in hold], 'limit_n': [x['limit_inferred_n'] for x in hold_dec],
              'drive_n': [x['drive_total_n'] for x in hold_dec]}
    return m, table, series


def point(d, side='left'):
    res = json.loads((d / 'result.json').read_text())
    rows = [json.loads(x) for x in (d / 'trace.jsonl').read_text().splitlines()]
    static = json.loads((d / 'diag_static.json').read_text())
    hold = [r for r in rows if r['phase'] == 'hold']
    t = [r['time_s'] for r in hold]
    q = [r['q_m'] for r in hold]
    depth = [-r['application_point_world_m'][2] for r in hold]
    applied = [r['applied_vertical_n'] for r in hold]
    m = metrics(t, q, UPPER, depth, applied, applied)
    dec = [decompose(r, static, side) for r in hold]
    m.update(physics_dt_s=res['dt_s'], hold_tilt=res.get('hold_tilt'), vmax=res.get('click_max_velocity_readback'),
             limit_inferred_at_stop_mean_n=float(np.mean([x['limit_inferred_n'] for x, r in zip(dec, hold) if r['q_m'] >= UPPER - 1e-9])) if any(r['q_m'] >= UPPER - 1e-9 for r in hold) else None,
             shaft_angle_max_deg=max(r['shaft_angle_deg'] for r in hold),
             qd_min=float(min(r['qd'][side + '_stick_click'] for r in hold)), qd_max=float(max(r['qd'][side + '_stick_click'] for r in hold)))
    return m, None, {'t_s': t, 'q_m': q}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True, help='output/p4')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    report, tables, series = {}, {}, {}
    for d in sorted(x for x in a.root.iterdir() if x.is_dir()):
        m, table, s = (point(d) if d.name.startswith('a_') else t4(d))
        report[d.name] = m
        series[d.name] = s
        if table:
            tables[d.name] = table
    (a.out / 'isaac_chatter.json').write_text(json.dumps(report, indent=1, default=str) + '\n')
    (a.out / 'isaac_chatter_tables.json').write_text(json.dumps(tables, indent=1) + '\n')
    (a.out / 'isaac_chatter_series.json').write_text(json.dumps(series) + '\n')
    keys = ['steps', 'physics_dt_s', 'q_min_mm', 'q_max_mm', 'q_peak_to_peak_mm', 'fraction_steps_at_stop', 'dip_events',
            'dip_mean_spacing_steps', 'fft_dominant_period_steps', 'fft_dominant_period_ms', 'fraction_steps_without_contact',
            'contact_min_n', 'contact_max_n', 'probe_depth_peak_to_peak_mm', 'probe_vs_q_corr_lag0', 'probe_vs_q_best_lag_steps',
            'command_min_n', 'command_max_n', 'limit_inference_check_mid_travel_abs_max_n', 'limit_inferred_at_stop_mean_n',
            'score', 'status']
    for name, m in report.items():
        print(name, {k: (round(m[k], 5) if isinstance(m.get(k), float) else m.get(k)) for k in keys if k in m})


if __name__ == '__main__':
    main()
