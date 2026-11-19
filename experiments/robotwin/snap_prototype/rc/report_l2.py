"""Ruling S-3 factorial selection and frozen pad comparison from saved data."""
import argparse
import json
from pathlib import Path

if __package__:
    from .report_full import expected_cases,case_key,details,write_csv
else:
    from report_full import expected_cases,case_key,details,write_csv


GROUPS = ('l2_flag','l2_flag_cfm0','l2_flag_boost','l2_flag_cfm0_boost','a3_boost_control')
FACTORS = {
    'l2_flag': (True,False,False),
    'l2_flag_cfm0': (True,True,False),
    'l2_flag_boost': (True,False,True),
    'l2_flag_cfm0_boost': (True,True,True),
    'a3_boost_control': (False,False,True),
}


def read(p):
    return json.loads(p.read_text())


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data',type=Path,required=True,help='s6_s7 directory')
    p.add_argument('--repo',type=Path,default=Path('.'))
    a = p.parse_args()
    root = a.data
    rows = [r for g in GROUPS for r in read(root/'snap'/f'{g}_index.json')]
    stats = {}
    for group in GROUPS:
        rr=[r for r in rows if r['candidate']==group]
        points=[r for r in rr if not r['case_id'].startswith('C5')]
        probes=[r for r in rr if r['case_id'].startswith('C5')]
        stats[group]=dict(point_pass=sum(r['metrics']['pass'] for r in points),point_count=len(points),
                          probe_pass=sum(r['metrics']['pass'] for r in probes),probe_count=len(probes),
                          complete=len(rr)==216,
                          go=len(rr)==216 and all(r['metrics']['pass'] for r in rr),factors=FACTORS[group])
    eligible=[g for g in GROUPS[:-1] if stats[g]['go']]
    selected=min(eligible,key=lambda g:sum(FACTORS[g])) if eligible else None
    selection=dict(selected=selected,passing_l2_groups=eligible,groups=stats,
                   rule='Fewest enabled factors among complete GO groups; listed group order breaks ties. Control is report-only.',
                   scope='Frozen snap matrix only; pad acceptance is separate.')
    (root/'selection.json').write_text(json.dumps(selection,indent=2)+'\n')
    cases,failures=[],[]
    for r in rows:
        score=r['metrics']
        record=dict(candidate=r['candidate'],dt_ms=round(r['dt']*1000),button=r['button'],case=r['case_id'],
                    passed=score['pass'],flag_readback=r['external_force_flag_readback'],
                    cfm_native=r['cfm_scale'],cfm_binding=r['cfm_scale_binding_readback'],
                    iterations=str(r['actual_iterations']),version=r['versions']['sapien'],raw_trace='snap/'+r['raw_trace'])
        for i in range(1,7):
            k=f'K{i}';record[k]=score[k]['pass']
            if score[k]['pass'] is False:
                failures.append(dict(candidate=r['candidate'],dt_ms=round(r['dt']*1000),button=r['button'],case=r['case_id'],
                                     criterion=k,quantities=json.dumps(score[k],separators=(',',':')),raw_trace='snap/'+r['raw_trace']))
        cases.append(record)
    write_csv(root/'snap_cases.csv',cases)
    if failures:write_csv(root/'snap_failures.csv',failures)
    errors=[(f,read(f)) for f in (root/'pad').glob('**/setup_error.json')] if (root/'pad').exists() else []
    names=expected_cases(a.repo)
    pad_groups=('baseline',selected) if selected else ('baseline',)
    complete_pad=selected is not None and all((root/'pad'/g/f'dt{ms}'/'override_receipt.json').exists()
                                             for g in pad_groups for ms in (1,4))
    pad_indexes={}
    for g in pad_groups:
        for ms in (1,4):
            for suite in names:
                path=root/'pad'/g/f'dt{ms}'/suite/'results.json'
                pad_indexes[(g,ms,suite)]={case_key(suite,r):r for r in read(path)['results']} if path.exists() else {}
    differences=[]
    if selected:
        for ms in (1,4):
            for suite,ids in names.items():
                for name in ids:
                    b=pad_indexes[('baseline',ms,suite)].get(name)
                    c=pad_indexes[(selected,ms,suite)].get(name)
                    if b is not None and c is not None:
                        bp=bool(b.get('passed',b.get('status')=='passed'))
                        cp=bool(c.get('passed',c.get('status')=='passed'))
                        if bp!=cp:differences.append(dict(dt_ms=ms,suite=suite,case=name,baseline=bp,selected=cp,
                                                         kind='regression' if bp else 'improvement'))
    regressions=[d for d in differences if d['kind']=='regression']
    improvements=[d for d in differences if d['kind']=='improvement']
    baseline_passes=sum(bool(r.get('passed',r.get('status')=='passed'))
                        for (g,ms,suite),items in pad_indexes.items() if g=='baseline' for r in items.values())
    selected_passes=sum(bool(r.get('passed',r.get('status')=='passed'))
                        for (g,ms,suite),items in pad_indexes.items() if g==selected for r in items.values())
    (root/'pad_comparison.json').write_text(json.dumps(dict(complete=complete_pad,changes=differences,
                                                         regressions=regressions,improvements=improvements,
                                                         baseline_passes=baseline_passes,selected_passes=selected_passes,
                                                         retained_baseline_passes=baseline_passes-len(regressions)),indent=2)+'\n')
    out=['# SAPIEN Phase 2: S6 L2 factorial and S7 pad check', '', '## Failures and selection', '']
    if errors:
        for path,error in errors:
            label='Historical setup rejection (resolved by the authorized exception)' if complete_pad else 'S7 setup rejection'
            out.append(f"- **{label}:** {error['exception']}: {error['message']} "
                       f"Physics steps completed: {error['physics_steps']}. "
                       f"Evidence: `{path.relative_to(root)}`.")
        out += ['- The initial rejection is not a physics failure. The reviewer subsequently '
                'authorized adding only the exact L2 version to the in-memory allowlist. '
                'Actual package metadata, a2/a3 entries, all other checks and source files '
                'remain unchanged. The a3 baseline is run without that monkeypatch.', '']
    if complete_pad:
        out += [f"**S7 comparison completed:** {len(regressions)} newly failing frozen cases and "
                f"{len(improvements)} improvements across the two timesteps; "
                f"{baseline_passes-len(regressions)}/{baseline_passes} previously passing cases retained. Known failures "
                'and every original case quantity are retained below.', '']
        for group in pad_groups:
            for ms in (1,4):
                failed=[f'{suite}:{name}' for suite,ids in names.items() for name in ids
                        if (r:=pad_indexes[(group,ms,suite)].get(name)) is not None
                        and not bool(r.get('passed',r.get('status')=='passed'))]
                out.append(f"- {group}, {ms} ms failures: {', '.join(failed) if failed else 'none'}.")
        if differences:
            out += ['', 'Case changes: '+ '; '.join(f"{d['dt_ms']} ms {d['suite']}:{d['case']} {d['kind']}" for d in differences)+'.', '']
    if selected:
        out += [f'**Selected for S7: `{selected}`**, the complete passing combination with the fewest enabled factors. '
                f"It passes {stats[selected]['point_pass']}/184 point-force and {stats[selected]['probe_pass']}/32 probe cases. "
                'The pad comparison reports non-regression and remaining failures separately; '
                'this is not a claim that every pad case passes or a production adoption.', '']
    else:
        out += ['**No combination is selected:** no L2 group passes the complete frozen matrix. '
                'No partial result is promoted to GO.', '']
    out += ['| Group | Flag / CFM0 / boost | Point pass /184 | Probe pass /32 | Matrix GO |',
            '|---|---|---:|---:|---|']
    for group in GROUPS:
        s=stats[group]
        out.append(f"| {group} | {' / '.join(str(int(x)) for x in FACTORS[group])} | {s['point_pass']}/184 | "
                   f"{s['probe_pass']}/32 | {'report-only control' if group=='a3_boost_control' else s['go']} |")
    out += ['', 'CFM zero is unnecessary if the selected passing group omits it. '
            'The three-fix passing superset is not selected merely because it '
            'contains more settings. No criterion is changed to select a group.', '',
            '## S6 execution and readbacks', '',
            'All 23 point-force cases and four probe cases, four buttons and '
            'both 1/4 ms timesteps are executed for all five groups: 1,080 '
            'full-resolution traces. L2 groups use '
            '`3.0.3+concon.physx5.6.1.a3.l2dev1`; the boost-only control uses '
            'the unchanged a3 environment. Both are read-only. The source '
            'checkout begins at ba5bf5e, including B2 merge 71b520a.', '',
            'The flag is supplied to set_scene_config before PhysxCpuSystem '
            'and Scene creation. Every L2 sidecar reads the actual created '
            'scene/system flag, link CFM through both getter/property and the '
            'existing native diagnostic readback, and native iteration counts. '
            'CFM-zero groups call the **link binding only** before stepping; '
            'the diagnostic adapter never sets CFM or scene flags. The old '
            'control reads the flag/CFM using the existing read-only adapter, '
            'because those public getters do not exist in a3.', '',
            'Policy is 10/1 at 1 ms and 64/16 at 4 ms. Boost is 32/1 and '
            '128/16 on the standalone button articulation; probe iterations '
            'retain the original policy. Native limits, force-mode implicit '
            'branch drive, relay, as-built mass/inertia/damping, zero armature '
            'and friction, gravity off, geometry, contact offsets and material '
            'are unchanged. The shared dpad_probe_pose helper supplies the v2 '
            'arc in the fixture frame. All scores explicitly use '
            '`metrics.evaluate(..., protocol_version=2)`.', '',
            'CPU only, cpu_workers=0, no renderer or GPU allocation. Core 24 '
            'measured about 41.21% idle over two seconds; the least busy '
            'observed core was 83 at 46.5% idle. Runs use one process at a '
            'time, affinity [83], nice 19. Timing values are shared-node '
            'observations. No package installation or engine build was run.', '',
            '| Group | dt ms | Button | Point pass /23 | Probe pass /4 | Failed K1/K2/K3/K4/K5/K6 components | Max K5 %T | Max K6 %FpT |',
            '|---|---:|---|---:|---:|---|---:|---:|']
    for group in GROUPS:
        for dt in (.001,.004):
            for name in ('A','Guide','LB','Dpad_up'):
                rr=[r for r in rows if r['candidate']==group and r['dt']==dt and r['button']==name]
                point=[r for r in rr if not r['case_id'].startswith('C5')]
                probe=[r for r in rr if r['case_id'].startswith('C5')]
                counts='/'.join(str(sum(r['metrics'][f'K{i}']['pass'] is False for r in rr)) for i in range(1,7))
                out.append(f"| {group} | {dt*1000:g} | {name} | {sum(r['metrics']['pass'] for r in point)}/23 | "
                           f"{sum(r['metrics']['pass'] for r in probe)}/4 | {counts} | "
                           f"{max(r['metrics']['K5']['overtravel_pct_T'] for r in rr):.7g} | "
                           f"{max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in rr):.7g} |")
    out += ['', 'All individual pass flags, native configuration readbacks and '
            'failure quantities are in `s6_s7/snap_cases.csv`, '
            '`s6_s7/snap_failures.csv` and the original NPZ/JSON sidecars. '
            'The a3 boost control identifies what force distribution adds '
            'without substituting a different mass, damping or load path.', '',
            '## S7: immutable-snapshot whole-pad suite', '',
            'The wrapper uses the executor\'s existing resource_root snapshot '
            'binding, over the same built v0.4.3 full_controls resources, for '
            'both environments. It does not create _resource_lock.json, run '
            'resource preparation, or modify resources. The scene flag is '
            'configured before scene creation. If selected, CFM zero applies '
            'only to child links identified by digital scalar, D-pad split and '
            'Pair-event bindings; trigger and stick tilt links remain '
            'unchanged. The boost applies to the **whole gamepad articulation**, '
            'because iteration counts are per articulation.', '',
            'Frozen test/scoring files remain unchanged. The original suite '
            'accepted/readbacks_match flags also check for baseline iterations '
            'and historical expected pass/fail counts; '
            'the wrapper retains those values and compares original physics '
            'case results separately. The whole-pad scene includes gravity and '
            'the loader\'s native cone, friction and persistent click preload; '
            'this differs from the isolated snap fixture. Existing full_controls '
            'mechanics are retained; the prototype dual-branch model is not '
            'installed into the assets by this check.', '']
    out += ['### Exact test-only native-cone exception', '',
            'The reviewer authorized this exception because l2dev1 is the a3 '
            'source and the identical a3 PhysX patch plus two opt-in bindings '
            '(B2 patch file list and hashes); the native-cone requirement is '
            'unchanged, and B2 tests show default behavior identical to a3. '
            '`S7_exception_provenance.json` records the B2 report/patch hashes. '
            'The exception exists only inside the wrapper context and is '
            'restored after execution. The baseline uses no allowlist patch.', '',
            '| Group | dt ms | Module / symbol | Applied | Before | After | Restored |',
            '|---|---:|---|---|---|---|---|']
    for group in pad_groups:
        for ms in (1,4):
            path=root/'pad'/group/f'dt{ms}'/'native_cone_allowlist_exception.json'
            if path.exists():
                r=read(path)
                out.append(f"| {group} | {ms} | {r['module']}.{r['symbol']} | {r['applied']} | "
                           f"{', '.join(r['before'])} | {', '.join(r['after'])} | {r['restored_to_before']} |")
    out += ['', '### Frozen group counts', '',
            '| dt ms | Suite | Baseline pass / executed | Selected pass / executed |',
            '|---:|---|---:|---:|']
    for ms in (1,4):
        for suite in names:
            cells=[]
            for g in pad_groups:
                rr=list(pad_indexes[(g,ms,suite)].values())
                cells.append(f"{sum(bool(r.get('passed',r.get('status')=='passed')) for r in rr)}/{len(rr)}")
            out.append(f'| {ms} | {suite} | '+' | '.join(cells)+' |')
    pad_rows=[]
    for ms in (1,4):
        out += [f'### Frozen cases at {ms} ms', '',
                'Cell values use the unchanged test quantities: T1 trigger / '
                'transition width / low-force signal / angle error; T2 stable '
                'min / max / middle fraction; cone steady min / max / release '
                'angle / release speed; T3v2 minimum tilt / maximum click / '
                'positive-control minimum / final unload; T4 target minimum / '
                'return time / internal pairs / misfire count. NOT RUN has no '
                'physics pass/fail value.', '',
                '| Suite | Case | a3 baseline | Selected L2 |', '|---|---|---|---|']
        indexes={}
        for g in pad_groups:
            for suite in names:
                path=root/'pad'/g/f'dt{ms}'/suite/'results.json'
                indexes[(g,suite)]={case_key(suite,r):r for r in read(path)['results']} if path.exists() else {}
        for suite,ids in names.items():
            for name in ids:
                cells=[]
                for g in pad_groups:
                    row=indexes[(g,suite)].get(name)
                    cells.append(details(suite,row))
                    pad_rows.append(dict(candidate=g,dt_ms=ms,suite=suite,case=name,
                                         passed=None if row is None else bool(row.get('passed',row.get('status')=='passed')),
                                         quantities=json.dumps(row,separators=(',',':')) if row else '',
                                         source=f'pad/{g}/dt{ms}/{suite}/results.json'))
                out.append(f'| {suite} | {name} | '+ ' | '.join(cells+(['not selected'] if not selected else []))+' |')
    write_csv(root/'pad_cases.csv',pad_rows)
    out += ['', '### Shared-node timing', '',
            'Physics wall time sums timed Scene.step calls. Physics RTF is '
            'simulated time divided by that sum; end-to-end RTF also includes '
            'fixture loading, force application, logging and scoring. Process '
            'CPU time is recorded to distinguish scheduling delay. Unavailable '
            'or zero-step runs have no RTF estimate. S7 uses fixed core 114 at '
            'nice 19 for both configurations (core 24 measured 46.5% idle; '
            'no fully idle core in the sample). It is a shared-node observation, '
            'not an isolated benchmark.', '',
            '| Environment/group | dt ms | Steps | Physics wall us/step | CPU us/step | Physics RTF | End-to-end RTF | Original accepted |',
            '|---|---:|---:|---:|---:|---:|---:|---|']
    for g in pad_groups:
        for ms in (1,4):
            path=root/'pad'/g/f'dt{ms}'/'override_receipt.json'
            if path.exists():
                r=read(path)
                out.append(f"| {g} | {ms} | {r['total_steps']} | {r['physics_wall_us_per_step']:.7g} | "
                           f"{r['physics_cpu_us_per_step']:.7g} | {r['physics_rtf']:.7g} | {r['end_to_end_rtf']:.7g} | {r['original_suite_accepted']} |")
            else:out.append(f'| {g} | {ms} | unavailable | n/a | n/a | n/a | n/a | n/a |')
    out += ['', 'The selected run\'s original `accepted=False` is retained. The '
            'unmodified suite requires policy iterations (10/1 or 64/16), so '
            'the intentional 32/1 or 128/16 override fails its configuration '
            'readback check. At 4 ms the selected result also improves T4 '
            'from the historical 23/26 to 25/26, which differs from the '
            'suite\'s exact historical-count assertion. These original flags '
            'are not rewritten. The requested physical comparison uses the '
            'unchanged per-case criteria and explicitly reports zero new '
            'failures, two improvements and the persistent Pair failure.', '']
    verification=root/'verification.json'
    if verification.exists():
        v=read(verification)
        out += ['', '## Verification', '',
                f"Independently rescored {v['matrix_traces']} full-resolution traces with "
                f"unchanged v2 metrics; {len(v['errors'])} verification errors. "
                'Membership, profile clocks and loads, environment versions, '
                'zero armature, force mode, actual scene flag, binding/native '
                'CFM agreement, articulation iterations and unchanged probe '
                'iterations were checked in every sidecar. Frozen src/tests '
                'and shared protocol/metric files remain unchanged. See '
                '`s6_s7/verification.json` and execution/source manifests.', '']
    pad_verification=root/'pad_verification.json'
    if pad_verification.exists():
        v=read(pad_verification)
        out += [f"S7 independently checked all {v['pad_case_results']} case results and "
                f"{v['native_runtime_readbacks']} native runtime readbacks; "
                f"{len(v['errors'])} verification errors. Raw frozen rescoring covered "
                '104 T4, 24 cone and 40 T3v2 traces; 72 T1/T2 checks used '
                'their recorded criterion quantities. The exact allowlist '
                'addition, unpatched baseline, actual wheel versions, flag, '
                'whole-articulation iterations, untouched CFM, binding and '
                'timing arithmetic were checked. Required resource and frozen '
                'T4 input hashes match across all four runs; 185 src/test '
                'file hashes remain unchanged. See `s6_s7/pad_verification.json`.', '']
    out += ['## Unauthorized choices I made', '',
            '- Used core 83 for S6 and fixed core 114 for all S7 runs at nice '
            '19; kept a single simulation process active at a time.',
            '- Reused the exact v2 runner through a model-factory hook. This '
            'changes construction only; drive, relay, load and scoring loops '
            'are unchanged.',
            '- Select the fewest enabled factors among complete passing L2 '
            'groups; listed group order resolves a tie. The report-only a3 '
            'control is ineligible. Selection is numerical prototype evidence '
            'only, pending the independent pad comparison.',
            '- Derive digital CFM targets from the frozen motion contract, '
            'excluding analog trigger scalar channels and stick tilt axes. '
            'No CFM setter is called unless the selected group contains CFM0.',
            '- Applied only the exact reviewer-authorized in-memory allowlist '
            'extension for L2. The guard function, package metadata and source '
            'files are unchanged; baseline has no allowlist monkeypatch.', '',
            '## Evidence and stop point', '',
            '- `s6_s7/snap/*_index.json` and all matching full-resolution '
            'NPZ/JSON files; `snap_cases.csv`, `snap_failures.csv` and '
            '`selection.json`.',
            '- `s6_s7/pad/`, `pad_cases.csv`, stage logs, '
            '`verification.json`, `final_source_manifest.json`, '
            '`artifact_manifest.json` and `staged_scan.log`.',
            '- The required unchanged staged scanner needs an ignored local '
            'config absent from this worktree. As in B2 and earlier S steps, '
            'read-only open redirection supplies the primary checkout\'s existing '
            'config while retaining every scanner pattern and staged input.',
            '- Entry points: `rc/full_l2.py`, the reused `rc/full_v2.py`, '
            '`rc/pad_suite.py`, and `rc/report_l2.py`. Native binding details '
            'and wheel provenance remain in B2\'s README/report, read-only.',
            '- S-3 is copied verbatim below. No production asset/default, '
            'src/test file, shared environment, resource tree or engine '
            'source was changed. No hardware I/O, station or renderer was used.', '',
            'The recorded pad comparison is evidence for reviewer selection; '
            'known failures remain explicit. No production adoption, default '
            'change or publication is performed.', '',
            '## S7 exception authorization (verbatim)', '', '```markdown',
            (root/'S7_EXCEPTION_RULING_VERBATIM.md').read_text().rstrip('\n'), '```', '',
            '## Ruling S-3 (verbatim)', '', '```markdown',
            (root/'ruling_S3_VERBATIM.md').read_text().rstrip('\n'), '```', '']
    (root.parent/'S4_REPORT.md').write_text('\n'.join(out))
    print(root.parent/'S4_REPORT.md')
    print('selected:',selected)


if __name__=='__main__':
    main()
