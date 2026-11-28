"""Build S-1 comparison tables from the v2 matrix and untouched suite outputs."""
import argparse
import csv
import json
from pathlib import Path


GROUPS = ('baseline', 'tgs_1_1', 'pgs')
BUTTONS = ('A', 'Guide', 'LB', 'Dpad_up')


def read(path):
    return json.loads(path.read_text())


def write_csv(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def num(value):
    return 'n/a' if value is None else f'{value:.6g}'


def passed(row):
    if row is None:
        return None
    return bool(row.get('passed', row.get('status') == 'passed'))


def case_key(suite, row):
    fields = dict(T1='angle_deg', T2='multiplier', cone='direction', T3v2='vertical_force_n')
    return row['case'] if suite == 'T4' else f"{row['side']}:{row[fields[suite]]}"


def details(suite, row):
    if row is None:
        return 'NOT RUN'
    label = 'PASS' if passed(row) else row.get('status', 'FAIL').upper()
    fields = {
        'T1': ('trigger_force_n', 'transition_window_n', 'low_force_max_signal_or_fraction', 'max_angle_error_deg'),
        'T2': ('stable_min', 'stable_max', 'stable_middle_time_fraction'),
        'cone': ('steady_min_deg', 'steady_max_deg', 'release_max_deg', 'release_max_speed_rad_s'),
        'T3v2': ('hold_min_angle_deg', 'hold_click_max', 'positive_control_final_hold_min', 'unload_final_signal'),
        'T4': ('target_min', 'return_time_after_withdraw_s', 'internal_pairs'),
    }
    values = '/'.join(num(row.get(key)) for key in fields[suite])
    if suite == 'T4':
        values += f"/misfires={len(row.get('misfires', {}))}"
    return label+' '+values


def expected_cases(repo):
    base = repo/'tests/acceptance/robotwin'
    click = read(base/'stick_click_protocol.json')
    cone = read(base/'stick_cone_production_protocol.json')
    t3 = read(base/'stick_click_t3_point_v2.json')
    t4 = read(repo/'tests/acceptance/data/ruling20_sdf303_v1.json')
    return dict(T1=[f'{s}:{a}' for s in ('left','right') for a in click['T1']['angles_deg']],
                T2=[f'{s}:{a}' for s in ('left','right') for a in click['T2']['force_multipliers']],
                cone=[f'{s}:{a}' for s in cone['sides'] for a in cone['directions']],
                T3v2=[f'{s}:{a}' for s in t3['sides'] for a in t3['force']['vertical_levels_n']],
                T4=[r['case_id'] for r in t4['cases']])


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data', type=Path, required=True, help='s3_s4 directory')
    p.add_argument('--repo', type=Path, default=Path('.'))
    a = p.parse_args()
    data = a.data
    rows = [r for group in GROUPS for r in read(data/'snap'/f'{group}_index.json')]
    verification = read(data/'verification.json')
    snap_csv, failures = [], []
    for r in rows:
        score = r['metrics']
        row = dict(candidate=r['candidate'], dt_ms=round(r['dt']*1000), button=r['button'],
                   case=r['case_id'], passed=score['pass'], raw_trace='snap/'+r['raw_trace'])
        for i in range(1,7):
            key = f'K{i}'
            row[key] = score[key]['pass']
            if score[key]['pass'] is False:
                failures.append(dict(candidate=r['candidate'], dt_ms=round(r['dt']*1000),
                                     button=r['button'], case=r['case_id'], criterion=key,
                                     quantities=json.dumps(score[key], separators=(',',':')),
                                     raw_trace='snap/'+r['raw_trace']))
        snap_csv.append(row)
    write_csv(data/'snap_cases.csv', snap_csv)
    if failures:
        write_csv(data/'snap_failures.csv', failures)
    out = ['# SAPIEN Phase 2 follow-up: ruling S-1, full v2 matrix and pad comparison', '',
           '## Failures and decision', '']
    for group in GROUPS:
        rr = [r for r in rows if r['candidate']==group]
        point = [r for r in rr if not r['case_id'].startswith('C5')]
        probe = [r for r in rr if r['case_id'].startswith('C5')]
        out.append(f"- **{group}: {'GO' if all(r['metrics']['pass'] for r in rr) else 'NO-GO'}**; "
                   f"point-force cases {sum(r['metrics']['pass'] for r in point)}/{len(point)}, "
                   f"probe cases {sum(r['metrics']['pass'] for r in probe)}/{len(probe)} pass all applicable criteria. "
                   f"Maximum probe energy residual is {max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in probe):.6g}% FpT (gate <=2%).")
    complete = all((data/'pad'/g/f'dt{ms}'/'override_receipt.json').is_file()
                   for g in GROUPS for ms in (1,4))
    if not complete:
        out.append('- **S4 stopped before physics:** the source mirror lacks '
                   '`_resource_lock.json`, required by the suite\'s forced public-resource '
                   'preparation path. Both built resource closures have zero missing '
                   'declared outputs. Pad compromise and RTF remain unmeasured; '
                   'reviewer direction on the input route is pending.')
    out += ['', 'The reviewer decision rule requires both the full snap matrix and the '
            'pad comparison. A failed snap matrix is sufficient to reject an L1 '
            'candidate. No L2 binding or engine change is made in this task.', '',
            '## S3: full registered v2 matrix', '',
            'All 23 point-force profiles and all four probe profiles are executed '
            'at both timesteps for all four buttons, for each of three groups: '
            '648 full-resolution traces, 216 per group. Every score explicitly '
            'uses `metrics.evaluate(..., protocol_version=2)`. C3r remains '
            'report-only for K4 as defined by the frozen metrics; other applicable '
            'criteria are retained.', '',
            'Point-force profiles retain the Phase 1 generalized `set_qf` path. '
            'Only the candidate solver settings change. As-built inertials and '
            'drive damping, zero armature, force drive, native limits, gravity off '
            'and default cfmScale 0.025 remain unchanged. TGS 1/1 changes the '
            'button articulation only. Kinematic probes retain the Phase 1 '
            '10/1 or 64/16 policy; lowering probe iterations too would be an '
            'additional intervention and is not adopted.', '',
            'The D-pad probe calls the shared `dpad_probe_pose` with axis +X, '
            'arm +Y and contacting cap normal -Z in the standalone model frame. '
            'This is the same positive press direction as the model articulation. '
            'The helper supplies both the initial and commanded arc center; '
            'the angle profile and sphere radii are unchanged.', '',
            '| Candidate | dt ms | Button | Point pass / 23 | Probe pass / 4 | Failed K1/K2/K3/K4/K5/K6 components | Max K5 overtravel %T | Max K6 residual %FpT |',
            '|---|---:|---|---:|---:|---|---:|---:|']
    for group in GROUPS:
        for dt in (.001,.004):
            for name in BUTTONS:
                rr = [r for r in rows if r['candidate']==group and r['dt']==dt and r['button']==name]
                point = [r for r in rr if not r['case_id'].startswith('C5')]
                probe = [r for r in rr if r['case_id'].startswith('C5')]
                counts = '/'.join(str(sum(r['metrics'][f'K{i}']['pass'] is False for r in rr)) for i in range(1,7))
                over = max(r['metrics']['K5']['overtravel_pct_T'] for r in rr)
                energy = max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in rr)
                out.append(f"| {group} | {dt*1000:g} | {name} | {sum(r['metrics']['pass'] for r in point)}/23 | "
                           f"{sum(r['metrics']['pass'] for r in probe)}/4 | {counts} | {over:.6g} | {energy:.6g} |")
    out += ['', 'Every case pass flag and each failed criterion with its original '
            'quantities is retained in `s3_s4/snap_cases.csv` and '
            '`s3_s4/snap_failures.csv`. No threshold was changed. Sidecars contain '
            'all K1–K6 values, state/drive/CFM readbacks, probe iterations, source '
            'hashes, wall time and raw trace handles.', '',
            '## S4: frozen whole-pad timestep suite', '',
            'The wrapper invokes the unchanged `timestep_suite.run` and its '
            'T1/T2/cone/T3v2/T4 functions. It uses `enable_tgs=False` for PGS '
            'through the native scene config, and the public articulation '
            'iteration setters after load for TGS 1/1. Probe body iterations '
            'and all loads, criteria, material/contact parameters and joint '
            'policies remain unchanged.', '',
            'The frozen top-level `accepted`/`readbacks_match` flags explicitly '
            'require the baseline iteration policy. They are reported unchanged '
            'and are not relabeled as physics failures for an intentional '
            'override. The comparison below uses the original per-case physics '
            'results and retains the loader policy and effective native settings.', '']
    cases = expected_cases(a.repo)
    pad_rows = []
    if not complete:
        out += ['**S4 is incomplete.** The public-resource setup stopped before '
                'physics because the source mirror lacks `_resource_lock.json`. '
                'Both built resource closures contain every declared output file. '
                'The unchanged resolver nevertheless attempts preparation, whose '
                'input-receipt validation requires the package lock. No package '
                'install, resource rebuild, or resolver bypass was performed '
                'without reviewer direction. See the setup logs; missing case '
                'values below are NOT RUN, not physics failures.', '']
    for ms in (1,4):
        out += [f'### Pad cases at {ms} ms', '',
                'Cell formats: T1 = trigger N / transition width N / low-force '
                'signal-or-fraction / angle error deg; T2 = stable min / max / '
                'middle fraction; cone = steady min / max deg / release max deg / '
                'release max speed rad/s; T3v2 = minimum tilt deg / maximum click '
                '/ positive-control minimum / final unload signal; T4 = target '
                'minimum / return seconds / internal pairs / misfire count.', '',
                '| Suite | Frozen case | Baseline | TGS 1/1 | PGS |',
                '|---|---|---|---|---|']
        indexes = {}
        for group in GROUPS:
            for suite in cases:
                path = data/'pad'/group/f'dt{ms}'/suite/'results.json'
                found = read(path)['results'] if path.is_file() else []
                indexes[(group,suite)] = {case_key(suite,r): r for r in found}
        for suite, names in cases.items():
            for name in names:
                cells = []
                for group in GROUPS:
                    row = indexes[(group,suite)].get(name)
                    cells.append(details(suite,row))
                    pad_rows.append(dict(candidate=group, dt_ms=ms, suite=suite,
                                         case=name, passed=passed(row),
                                         values=json.dumps(row, separators=(',',':')) if row else '',
                                         raw_results=f'pad/{group}/dt{ms}/{suite}/results.json'))
                out.append(f'| {suite} | {name} | '+' | '.join(cells)+' |')
        for group in GROUPS[1:]:
            differences = []
            for suite,names in cases.items():
                for name in names:
                    b = indexes[('baseline',suite)].get(name)
                    c = indexes[(group,suite)].get(name)
                    if b is not None and c is not None and passed(b)!=passed(c):
                        differences.append(f'{suite}:{name} {passed(b)}->{passed(c)}')
            out += ['', f'{group} changes in physics pass flags versus baseline: '
                    + (', '.join(differences) if differences else 'none among jointly executed cases')+'.', '']
    write_csv(data/'pad_cases.csv', pad_rows)
    out += ['### Timing', '',
            'Scene.step wall time includes shared-node scheduling delays; '
            'process CPU time is also recorded. Physics-only RTF excludes load '
            'calls, scoring and trace serialization. End-to-end RTF includes '
            'those costs. A single process runs with affinity [5] and nice 19 '
            'because core 24 was busy (57% idle over 3 s, best available core '
            'about 59% idle). These are observed shared-node costs, not an '
            'isolated performance benchmark.', '',
            '| Candidate | dt ms | Frozen-suite accepted | Physics steps | Wall us/step | CPU us/step | Physics RTF | End-to-end RTF |',
            '|---|---:|---|---:|---:|---:|---:|---:|']
    for group in GROUPS:
        for ms in (1,4):
            path = data/'pad'/group/f'dt{ms}'/'override_receipt.json'
            if path.is_file():
                r = read(path)
                out.append(f"| {group} | {ms} | {r['original_suite_accepted']} | {r['total_steps']} | "
                           f"{r['physics_wall_us_per_step']:.5g} | {r['physics_cpu_us_per_step']:.5g} | "
                           f"{r['physics_rtf']:.5g} | {r['end_to_end_rtf']:.5g} |")
            else:
                out.append(f'| {group} | {ms} | NOT RUN | n/a | n/a | n/a | n/a | n/a |')
    length_path = data/'length1'/'length1_index.json'
    if length_path.is_file():
        length = read(length_path)
        out += ['', '## Report-only tolerance_length = 1', '',
                'A separate fresh process constructs PhysxEngine(1, 0.2) '
                'before any other SAPIEN object and retains it for the run. '
                'Tolerance speed 0.2 is the existing port default; only length '
                'changes from 0.1 to 1. The project TGS policy and default '
                'cfmScale remain unchanged. These are mechanism data points, '
                'not an adopted global-scale change or a pad regression result.', '',
                '| dt ms | Button | H / L max equilibrium error %T | Min q/T bottom / 2Fp | Native link CFM on L |',
                '|---:|---|---:|---:|---:|']
        for dt in (.001,.004):
            for name in BUTTONS:
                rr = {r['case_id']:r for r in length if r['dt']==dt and r['button']==name}
                out.append(f"| {1000*dt:g} | {name} | {100*rr['RC1_H']['error_over_T']:.6g} / {100*rr['RC1_L']['error_over_T']:.6g} | "
                           f"{rr['RC2_bottom']['q_min_over_T']:.8g} / {rr['RC2_tap']['q_min_over_T']:.8g} | {rr['RC1_L']['tail_native_mean'][8]:.8g} |")
    out += ['', '## Research context, scope and verification', '',
            f"All {verification['matrix_traces_verified']} full matrix traces were independently "
            f"rescored with protocol_version=2; {len(verification['errors'])} verification errors. "
            f"All {verification['length1_traces_verified']} tolerance-length traces were also checked. "
            f"Maximum point-force command/readback difference is {verification['point_command_readback_max_error_over_Fp']:.6g} Fp. "
            f"The shared arc's sphere-surface identity has maximum arithmetic error "
            f"{verification['shared_arc_surface_identity_max_error_m']:.6g} m over 62 sampled poses. "
            'Native solver settings, default CFM, zero armature, unchanged force mode, '
            'full profile lengths and clocks, and probe iterations were checked. '
            'The installed SAPIEN distribution is 3.0.3+concon.physx5.6.1.a3; '
            'xbox-gamepad-physics distribution metadata still says 0.4.2, while '
            'src and tests are ordinary-file copies of the requested fd77183 checkout. '
            'No package was installed or upgraded.', '',
            'Both reviewer-supplied research reports were read. Their source '
            'findings distinguish NVIDIA\'s intended per-iteration force path '
            'from the L1 solver changes, identify the PhysX 5.6.1 prismatic '
            'clamp as a bug removed in 5.7.0, and identify the inverse-length '
            'scaling of effective CFM. Those research findings do not substitute '
            'for this task\'s measurements. The immutable copies and hashes are '
            'under `s3_s4/research_evidence/`.', '',
            'Unauthorized choices I made: selected core 5 at nice 19 after '
            'finding no fully idle core; used the unchanged Phase 1 generalized '
            'force path for registered point-force profiles; kept probe iteration '
            'settings fixed while overriding the articulation; adapted the shared '
            'arc helper to the standalone joint frame; timed Scene.step with '
            'read-only instrumentation; retained both setup attempts rather '
            'than deleting them. No criterion, physical parameter, frozen suite '
            'file, src file, shared module, engine source, package install, GPU '
            'setting, or station was changed.', '',
            'S4 wrapper implementation correction: removed an unbound '
            'PhysxSceneConfig.cpu_workers field write; the unchanged suite '
            'already sets cpu_workers=0 through its supported keyword API. '
            'That first attempt failed before loading or stepping the pad. '
            'The subsequent resource-lock failure is an environment/input '
            'prerequisite, not a measured physics failure.', '',
            'Verification handles: `s3_s4/snap/*_index.json` and the matching '
            'full-resolution NPZ/JSON files; `s3_s4/pad_cases.csv`; original '
            '`pad/<candidate>/dt<ms>/<suite>/results.json`; '
            '`override_receipt.json` with actual scene and iteration readbacks; '
            '`s3_s4/length1/length1_index.json`; `s3_s4/verification.json`; '
            'the execution/source hashes and stage logs. The scripts are '
            '`rc/full_v2.py` and `rc/pad_suite.py` under the owned backend '
            'experiment directory. `s3_s4/staged_scan.log` records the required '
            'staged privacy scan. As in S1/S2, the unchanged scanner reads the '
            'primary checkout\'s ignored teleop configuration through a read-only '
            'open redirection because that ignored file is absent from this '
            'worktree; its pattern checks are unchanged.', '',
            '## Ruling S-1 (verbatim)', '', '```markdown',
            (data/'ruling_S1_VERBATIM.md').read_text().rstrip('\n'), '```', '']
    (data.parent/'S2_REPORT.md').write_text('\n'.join(out))
    print(data.parent/'S2_REPORT.md')


if __name__ == '__main__':
    main()
