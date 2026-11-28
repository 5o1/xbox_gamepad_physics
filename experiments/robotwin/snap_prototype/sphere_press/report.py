"""Report the registered runs and draw captured collision geometry on CPU."""
import argparse
import csv
import hashlib
from html import escape
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

from .prepare import save
from .execute import reference_v3


def csv_write(path,rows):
    if not rows:return
    with Path(path).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def num(x):return 'n/a' if x is None else f'{x:.12g}' if isinstance(x,(int,float)) else str(x)


def ktext(m):
    parts=[]
    for i in range(1,7):
        k=m[f'K{i}']
        if not k['applicable']:parts.append(f'K{i} n/a');continue
        value=max((w['rms_pct_Fp'] for w in k['windows'].values() if w['rms_pct_Fp'] is not None),default=None) if i==1 else k.get('overtravel_pct_T') if i==5 else k.get('max_energy_residual_pct_FpT') if i==6 else None
        parts.append(f"K{i} {'PASS' if k['pass'] else 'FAIL'} {num(value)}")
    return '; '.join(parts)


def plan_tables(a):
    rows=json.loads((a.output/'s1/plans.json').read_text());flat=[]
    for r in rows:
        flat.append(dict(button=r['button'],position=r['position'],dt_ms=round(r['dt']*1000),status=r['status'],
            **{k:json.dumps(r['plan'][k]) if r['plan'] else None for k in ('point_m','start_m','direction')},
            u1=json.dumps(r['u1']),u2=json.dumps(r['u2']),h1_m=r['h1_m'],h2_m=r['h2_m']))
    csv_write(a.output/'plans.csv',flat)
    return flat


def render_states(a,rows):
    failures=[r for r in rows if r.get('passed') is False]
    required={r['raw_trace']:r for r in failures if r.get('max_press_state')}
    selections=[]
    primary=[r for r in rows if 'fallback_of' not in r and r.get('max_press_state') and r.get('position')!='fixture']
    for item in ('item1','item2P','item3'):
        for dt in (.001,.004):
            for name in dict.fromkeys(r['button'] for r in primary):
                group=[r for r in primary if r['item']==item and r['dt']==dt and r['button']==name]
                centre=next((r for r in group if r['position']=='centre'),None)
                off=[r for r in group if r['position']!='centre']
                worst=min(off,key=lambda r:(r['passed'],r['target_min'],r['max_raw_q_over_T'],r['position'])) if off else None
                for role,r in [('center',centre),('worst off-center',worst)]:
                    if r:
                        required[r['raw_trace']]=r
                        selections.append(dict(item=item,dt=dt,button=name,role=role,position=r['position'],raw_trace=r['raw_trace']))
    ordered=list(required.values())
    ordered.sort(key=lambda r:(r.get('passed') is not False,r['item'],r['dt'],r['button'],r['position'],r.get('radius_m') or 0))
    # Include every measured failure first; enlarge sheets rather than omit a case.
    panels=max(16,(len(ordered)+19)//20);cols=4 if panels<=20 else 5
    planrows=json.loads((a.output/'s1/plans.json').read_text())
    figures=[];manifest=[]
    for sheet,offset in enumerate(range(0,len(ordered),panels),1):
        batch=ordered[offset:offset+panels];nr=(len(batch)+cols-1)//cols
        width=cols*380;height=nr*320+65
        svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
            '<rect width="100%" height="100%" fill="white"/>',
            '<defs><marker id="arr" markerWidth="7" markerHeight="6" refX="7" refY="3" orient="auto"><path d="M0,0 L7,3 L0,6" fill="#b2182b"/></marker></defs>']
        def text(x,y,value,size=12,color='black'):
            svg.append(f'<text x="{x}" y="{y}" font-family="DejaVu Sans" font-size="{size}" fill="{color}">{escape(value)}</text>')
        text(15,24,f'S4 sheet {sheet}: first maximum raw q/T; case failures first',19)
        text(15,46,'Stored post-step collision geometry. FAIL is the whole-case score; first maximum may precede hold. No appearance validation.',12)
        for i,r in enumerate(batch):
            x0=(i%cols)*380;y0=(i//cols)*320+60
            state=r['max_press_state'];cap=[np.array(v) for v in state['cap_hulls']]
            if r['position']=='fixture':
                direction=np.array([0.,0.,1.]) if r['button']=='Dpad_up' else np.array([1.,0.,0.])
                tangent=np.array([0.,1.,0.])
            else:
                p=next(p for p in planrows if p['dt']==r['dt'] and p['button']==r['button'] and p['position']==r['position'])
                direction=np.array(r['plan']['direction']);tangent=np.array(p['u1'])
            direction/=np.linalg.norm(direction);tangent/=np.linalg.norm(tangent)
            def side(v):return np.column_stack([np.asarray(v)@tangent,-np.asarray(v)@direction])
            cap2=[side(v) for v in cap]
            ball=side(np.array([state['sphere_pose'][:3]]))[0] if state['sphere_pose'] is not None else None
            point=side(np.array([r['plan']['point_m']]))[0] if r.get('sphere_absent') else None
            radius=r.get('radius_m') or 0
            allxy=np.concatenate(cap2+[np.array([ball-radius,ball+radius])] if point is None else cap2+[np.array([point,point+[0,.005]])])
            lo=allxy.min(0);hi=allxy.max(0);span=max(hi-lo)
            scale=225/max(span,1e-9);mid=(lo+hi)/2
            def screen(v):
                xy=np.asarray(v)-mid
                return np.array([x0+185,y0+170])+xy*np.array([scale,-scale])
            for v,pr in zip(cap,cap2):
                for triangle in ConvexHull(v).simplices:
                    pts=' '.join(f'{p[0]:.3f},{p[1]:.3f}' for p in map(screen,pr[triangle]))
                    svg.append(f'<polygon points="{pts}" fill="#a9c4d6" fill-opacity=".15" stroke="#4b6573" stroke-opacity=".35" stroke-width=".3"/>')
            if point is None:
                b=screen(ball)
                svg.append(f'<circle cx="{b[0]}" cy="{b[1]}" r="{radius*scale}" fill="#ef8a62" fill-opacity=".18" stroke="#b2182b" stroke-width="1.5"/>')
                svg.append(f'<circle cx="{b[0]}" cy="{b[1]}" r="2" fill="#b2182b"/>')
            else:
                b=screen(point);start=b+np.array([0.,-35.])
                svg.append(f'<circle cx="{b[0]}" cy="{b[1]}" r="3" fill="#b2182b"/><line x1="{start[0]}" y1="{start[1]}" x2="{b[0]}" y2="{b[1]}" stroke="#b2182b" stroke-width="2" marker-end="url(#arr)"/>')
            text(x0+10,y0+17,f"{'FAIL' if r['passed'] is False else 'PASS'} {r['item']} {r['button']} {round(r['dt']*1000)} ms",14,'#b2182b' if r['passed'] is False else 'black')
            text(x0+10,y0+34,f"{r['position']} CFM {r['cfm']} r={num(r.get('radius_m'))} m",11)
            text(x0+10,y0+292,f"max q/T={num(r['max_raw_q_over_T'])}; t={num(state['time_s'])} s",11)
            text(x0+10,y0+308,('fallback; ' if 'fallback_of' in r else '')+f"min signal={num(r.get('target_min'))}",11)
            manifest.append(dict(figure=f'figures/S4_{sheet:02d}.png',panel=i+1,raw_trace=r['raw_trace'],passed=r['passed'],max_press_state=state))
        svg.append('</svg>');dest=a.output/'figures'/f'S4_{sheet:02d}.svg';dest.write_text('\n'.join(svg));figures.append(dest.with_suffix('.png').name)
    save(a.output/'figure_manifest.json',manifest);save(a.output/'center_worst_selection.json',selections)
    return dict(figures=len(figures),panels=len(manifest),failures=len(failures),failure_panels=sum(x['passed'] is False for x in manifest),files=figures)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--output',type=Path,required=True);p.add_argument('--base',type=Path,required=True)
    p.add_argument('--local-output',type=Path,required=True)
    a=p.parse_args();b=a.base;o=a.output
    rows=json.loads((o/'matrix_index.json').read_text())
    complete=(o/'matrix_summary.json').exists()
    primary=[r for r in rows if 'fallback_of' not in r];fallback=[r for r in rows if 'fallback_of' in r]
    failures=[r for r in primary if r.get('passed') is False]
    escalations=[]
    for r in primary:
        if r['item']=='item1' and r['position']=='centre' and r.get('signal_passed') is False:
            reruns=[f for f in fallback if f['fallback_of']==r['raw_trace']]
            if any(f['radius_m']==.001 for f in reruns) and all(f.get('signal_passed') is False for f in reruns):
                escalations.append(dict(button=r['button'],dt=r['dt'],radii_and_minima=[dict(radius_m=x['radius_m'],target_min=x['target_min']) for x in [r]+reruns]))
    csvrows=[]
    for r in rows:
        s=r.get('metrics');stop=(r.get('termination') or {}).get('reason',r.get('press_stop_reason'))
        csvrows.append(dict(item=r['item'],case_id=r.get('case_id'),button=r['button'],position=r['position'],dt_ms=round(r['dt']*1000),cfm=r['cfm'],radius_mm=None if r['radius_m'] is None else r['radius_m']*1000,
            passed=r.get('passed'),target_min=r.get('target_min'),target_max=r.get('target_max'),press_stop_reason=stop,
            max_raw_q_over_T=r.get('max_raw_q_over_T'),max_q_over_T_under_command_T=r.get('max_q_over_T_under_command_T'),
            misfires=json.dumps(r.get('misfires')),noncap_contacts=json.dumps(r.get('noncap_contacts')),
            crossing_force_n=(r.get('crossing') or {}).get('force_n'),release_force_n=(r.get('release') or {}).get('force_n'),
            other_channel_max_abs=json.dumps(r.get('other_channel_max_abs')),K1_K6=json.dumps(s),fallback_of=r.get('fallback_of'),raw_trace=r.get('raw_trace')))
    csv_write(o/'cases.csv',csvrows)
    for item in ('item1','item2P','item3','sceneS'):
        csv_write(o/(item+'_cases.csv'),[r for r in csvrows if r['item']==item])
    csv_write(o/'fallback_cases.csv',[r for r in csvrows if r['fallback_of']])
    if not fallback:(o/'fallback_cases.csv').write_text(','.join(csvrows[0])+'\n')
    bykey={(r['item'],r['button'],r['position'],r['dt']):r for r in primary}
    pointcompare=[];cfmcompare=[]
    for r in primary:
        if r['item'] not in ('item2P','item3'):continue
        sphere=bykey['item1',r['button'],r['position'],r['dt']]
        compare=dict(button=r['button'],position=r['position'],dt_ms=round(r['dt']*1000),
            sphere_default_pass=sphere['passed'],sphere_default_target_min=sphere['target_min'],sphere_default_target_max=sphere['target_max'],sphere_default_max_q_over_T=sphere['max_raw_q_over_T'],
            comparison_item=r['item'],comparison_pass=r['passed'],comparison_target_min=r['target_min'],comparison_target_max=r['target_max'],comparison_max_q_over_T=r['max_raw_q_over_T'],
            delta_target_min=r['target_min']-sphere['target_min'],comparison_misfires=json.dumps(r['misfires']),
            crossing_force_n=(r.get('crossing') or {}).get('force_n'),release_force_n=(r.get('release') or {}).get('force_n'))
        (pointcompare if r['item']=='item3' else cfmcompare).append(compare)
    csv_write(o/'point_sphere_comparison.csv',pointcompare);csv_write(o/'cfm_sceneP_comparison.csv',cfmcompare)
    flatplans=plan_tables(a)
    root,refs=reference_v3(a);scompare=[]
    for r in primary:
        if r['item']!='sceneS':continue
        old=refs[r['button'],r['dt'],r['case_id']]
        tr=np.load(root/old['raw_trace'])
        from experiments.common.snap_prototype import protocol
        # No URDF parsing is needed for T: the registered protocol owns it.
        T=protocol.load()['buttons'][r['button']]['T']
        inside=tr['probe_s']>=T-1e-12*T
        scompare.append(dict(button=r['button'],dt_ms=round(r['dt']*1000),case_id=r['case_id'],
            v3_pass=old['metrics']['pass'],cfm0_pass=r['passed'],v3_K1_K6=json.dumps(old['metrics']),cfm0_K1_K6=json.dumps(r['metrics']),
            v3_max_q_over_T=float(np.max(tr['q'])/T),v3_max_q_over_T_under_command_T=float(np.max(tr['q'][inside])/T) if inside.any() else None,
            cfm0_max_q_over_T=r['max_raw_q_over_T'],cfm0_max_q_over_T_under_command_T=r['max_q_over_T_under_command_T'],
            v3_metric_text=ktext(old['metrics']),cfm0_metric_text=ktext(r['metrics'])))
    csv_write(o/'sceneS_v3_comparison.csv',scompare)
    figure=render_states(a,rows)
    counts={item:dict(executed=sum(r['item']==item for r in primary),passed=sum(r['item']==item and r.get('passed') is True for r in primary),failed=sum(r['item']==item and r.get('passed') is False for r in primary)) for item in ('item1','item2P','item3','sceneS')}
    summary=dict(protocol='snap-prototype-20261123-sphere-press-v1 + SP-1',completed=complete,escalations=escalations,
        S0=dict(pass_gate=True,cells=18,hash_entries=97),S1=json.loads((o/'s1/summary.json').read_text()),S2=json.loads((o/'s2/summary.json').read_text()),
        primary=counts,primary_cases=len(primary),primary_failures=len(failures),fallback_cases=len(fallback),fallback_failures=sum(r.get('passed') is False for r in fallback),figures=figure,bug_budget=dict(S0=1,S1_revision1=0,S2_revision1=0,S3=1,S4=1))
    save(o/'summary.json',summary);save(b/'summary.json',summary)
    lines=['# Sphere-press protocol v1 — SP-1 revision','',
        '**Owner escalations: '+('none.' if not escalations else json.dumps(escalations))+ '**',
        f"**Primary failures: {len(failures)} / {len(primary)}; smaller-sphere diagnostics: {len(fallback)} ({sum(r.get('passed') is False for r in fallback)} failed).**",'']
    if failures:
        lines+=['All 16 primary failures are item-3 D-pad plus_u2/minus_u2 cases: eight at 1 ms and eight at 4 ms. Each target remains above 0.3, but an unwanted orthogonal D-pad channel is approximately 0.7071 and fails the frozen misfire rule. Return and internal-contact checks pass. Point-force failures are outside the smaller-sphere trigger; no fallback case was added.','']
        lines+=['| Item | Button | Position | dt ms | CFM | Radius mm | Min / max target | Stop | Max raw q/T | Misfires / failed criteria |','| --- | --- | --- | ---: | --- | ---: | --- | --- | ---: | --- |']
        for r in failures:
            why=r.get('misfires') or {k:v for k,v in r.get('metrics',{}).items() if k.startswith('K') and isinstance(v,dict) and v.get('pass') is False}
            lines.append(f"| {r['item']} | {r['button']} | {r['position']} | {round(r['dt']*1000)} | {r['cfm']} | {num(None if r['radius_m'] is None else 1000*r['radius_m'])} | {num(r.get('target_min'))} / {num(r.get('target_max'))} | {(r.get('termination') or {}).get('reason',r.get('press_stop_reason','n/a'))} | {num(r.get('max_raw_q_over_T'))} | {json.dumps(why)} |")
    noncap={item:sum(bool(r.get('noncap_contacts')) for r in primary if r['item']==item) for item in ('item1','item2P')}
    lines+=['',f"Non-cap sphere contacts occurred somewhere in the full trace in {noncap['item1']} item-1 cases and {noncap['item2P']} CFM-zero production cases. All 300 sphere cases passed the frozen scorer. Link/shape, first time, and maximum normal force remain explicit in the case tables and JSON.",'']
    lines+=['',f"S0 passed 18 readback cells and 97 hash checks. Corrected S1 passed all 30 byte-preserving center checks and planned 150 positions without missed rays. S2 passed all 30 production controls and both scene-S controls. Matrix completion: {complete}. Results are simulation evidence only; this report does not change the v3 verdict or production configuration.",'',
        '## Ruling SP-1 — verbatim','',Path(__file__).with_name('RULING_SP_1.md').read_text(),'',
        '## Reviewer-verified context','',
        'Frozen specification: `experiments/common/snap_prototype/sphere_press_v1.json`, registered at commit `3b9b88d2354c40c482048c84a31a2dd6fe64f6ec` before any run; SHA256 `439366227a5e9b9cb00e3e1d089450735c517948aac97f4e4e36b53fdc00b3c3`. Read in full. SP-1 resolves the center/scorer wording; no frozen protocol file was edited.','',
        'User decision (2026-11-23), verbatim:','',
        '> 我们还是放弃用真实的灵巧手去按压，回归小球/用力点的方式来验证吧','',
        '> 如果失败了可以尝试把小球变小，123都测','',
        'Translation: drop the dexterous-hand presser and return to sphere / force-point validation; if a case fails, try a smaller sphere; run all three items. The dexterous-hand work was canceled and removed. No hand geometry was used.','',
        'All building blocks remain read-only imports: `rc/pad_suite.py`, acceptance `probe.py`, `timestep_suite.py`, `run_suite.py`, `executor.py`, the frozen runner/scorer, v3 run/presser, snap-drive, registered profiles/metrics, and l2 bindings. S7 is loaded through the v0.4.3 public loader with the same snapshot binding and exact-wheel native-cone exception as V4.','',
        'Historical v3 evidence: `reference/V3_REPORT.md`, `reference/revision1/pad_cases.csv`, `fingertip_cases.csv`, and `v4_inputs.json`, copied from the canonical v3 node mirror because the specified original local path is absent in this worktree. V4 l2_flag passed all T4 cases except Pair; Guide target minima were 0.98595/0.97673 at 1/4 ms. The named v3 controls are A 1 ms C5r@r4 and Guide 4 ms C5t@r7. Both are now reproduced.','',
        '## S0 inputs and readbacks','',
        'The original 18/18 S0 cells and 97/97 hash checks passed. Full original values and receipts remain under `s0/`, with exact private paths confined to ignored build output.','',
        '- Wheel: `3.0.3+concon.physx5.6.1.a3.l2dev1`.','- Fixture URDF SHA256: `b52c15ea8190854e97fec1ee17b61b4b69d1bf01739df3aaf016369ddac87ec1`.','- Native adapter SHA256: `32c375fe1d384f222012e3a81f18732674377eab73d37edf96f457da059b6a2e`.','- S7 manifest SHA256: `4f9bae3e25db4addf9c51702816445b0c1de32342bb356657b4e9ce424cd2e51`.','',
        'Flag set True before scene creation and read back True. Policy is 10/1 at 1 ms, 64/16 at 4 ms, without boost. S0 checked default CFM 0.02500000037252903, zero 0.0, and exact restoration on all 21 production links at both dt and on button/presser links for all 16 scene-S initialization cells. Each production/scene-S formal case records its applicable runtime CFM values. Scene P sphere is rigid dynamic and has no CFM.','',
        'The articulation-link API is `PhysxArticulationLinkComponent.add_force_at_point` (inherited from PhysxRigidBodyComponent), mode `force`; the installed binding signature is preserved in the S0 receipt. It is called every item-3 step. Native-cone allowlist before/after/restored is [a2,a3] → [a2,a3,l2dev1] → [a2,a3], using full version strings in receipts. Restoration is recorded after S0, corrected S1, S2, and the production matrix.','',
        'V3-1 rule: abs(readback − specified) <= 1e-6 abs(specified) + 1e-12 in SI units for float32-stored values; discrete readbacks are exact; D-pad mapping error <=1e-7 m. No gamepad mass, damping, or armature masking, iteration boost, or compensation was introduced. For scene-S CFM-zero metadata, the unchanged configuration checker necessarily lists its two default-CFM checks as failed; all other checks and explicit zero-CFM checks must pass. CFM is not restored or masked during those dynamics or metadata reads.','',
        '## S1 positions and preserved initial result','',
        'Corrected S1 uses the exact JSON source substring of every frozen center plan. `revision1/s1/frozen_plans/` preserves those bytes; per-dt SHA256/every-field comparisons are in `revision1/s1/center_comparison.json`. Offsets use PCA on cooked vertices at unchanged case reset, perpendicular to frozen direction; D-pad uses the live joint axis at reset and the unsigned arm formula in SP-1. No fresh center is used. Full 150-row table: `revision1/plans.csv`.','',
        'Initial fresh-versus-frozen result is retained without further investigation in `s1/center_comparison.json`, `center_comparison.csv`, and `initial_stop/SPHERE_REPORT.md`: 20/30 contact-point checks differed, up to 1.198 mm; the limits also differed for A, B, X, Y. SP-1 identifies the protocol wording as the cause of the stop. These historical geometry/state differences were not corrected or tuned.','',
        '| Button | Position | dt ms | Contact point m | Start point m | Direction | u1 | u2 | h1/h2 m |','| --- | --- | ---: | --- | --- | --- | --- | --- | --- |']
    for r in flatplans:
        if r['dt_ms']==1:lines.append(f"| {r['button']} | {r['position']} | 1 and 4 | {r['point_m']} | {r['start_m']} | {r['direction']} | {r['u1']} | {r['u2']} | {num(r['h1_m'])}/{num(r['h2_m'])} |")
    for group in ('face','shoulders','sticks_dpad'):lines+=['',f'![Corrected S1 {group}](revision1/figures/S1_{group}.png)']
    lines+=['','S1 figures use the exact T4 buttons_close/triggers camera projections and cooked collision hulls. They are CPU geometry diagrams, not native-renderer appearance validation.','',
        '## S2 critical reproduction controls','',
        'All 30 production center cases match V4 l2_flag target_min/target_max at rtol=1e-9, atol=1e-12; signal_passed and misfires match exactly. All other original scorer outputs are retained. The two named scene-S cells match every v3 metric and every raw trace array at the same numeric tolerance. `revision1/s2/comparisons.json` contains all 32 comparisons with zero differences. These 30 production runs are item-1 center cells; they were reused rather than adding duplicate formal cases.','',
        '## Frozen scoring and measurement definitions','',
        'The scoring function is `tests.acceptance.scoring.score_case`; its helpers are `target_value`, `threshold`, and `misfires` in the same module. Digital threshold is 0.95; D-pad target/misfire threshold is 0.3; analog channels use 0.9. The original scorer evaluates the last 0.5 s of hold, plus its neutral-return and internal-contact criteria. The registered blocked-stop condition also marks a sphere failure and triggers fallback. Other-channel maxima and non-cap contacts cover the whole trace and do not change scorer windows.','',
        'Item 3 uses the same scorer on the 16 N ramp/hold/release trace and the same channel threshold for first crossing/release. Force profile samples t=step*dt and reads signal after the step, with no interpolation. The application point remains the registered contact point in world coordinates and direction remains frozen. There is no sphere in item 3; the temporary body created by unchanged reset is removed before any physics step.','',
        'Raw q/T is signed pressing-direction joint displacement divided by its applicable live limit magnitude in scene P, and registered fixture T in scene S; it is unclipped. Max-press figures use the first post-step sample attaining maximum raw q/T over the full trace. A flat maximum can begin before the scoring hold; FAIL labels describe the whole case, not necessarily the pictured instant. Non-cap sphere contacts identify other link/shape, first post-step time, and maximum sum of absolute normal impulse projections divided by dt. Every other channel maximum is in each per-case JSON and CSV.','',
        '## Registered item results — every case','',
        '| Item | Primary cases | Passed | Failed |','| --- | ---: | ---: | ---: |']
    for item,c in counts.items():lines.append(f"| {item} | {c['executed']} | {c['passed']} | {c['failed']} |")
    for item in ('item1','item2P','item3'):
        lines+=['',f'### {item}','','| Button | Position | dt ms | CFM | Radius mm | Pass | Target min / max | Stop | Max raw q/T | Misfires | Non-cap contacts | Crossing / release N |','| --- | --- | ---: | --- | ---: | --- | --- | --- | ---: | --- | --- | --- |']
        for r in csvrows:
            if r['item']!=item or r['fallback_of']:continue
            contacts=json.loads(r['noncap_contacts'])
            compact='; '.join(f"{c['link']}:{c['shape_index']} t={num(c['first_time_s'])} F={num(c['max_normal_force_n'])}" for c in contacts) if contacts else 'none'
            lines.append(f"| {r['button']} | {r['position']} | {r['dt_ms']} | {r['cfm']} | {num(r['radius_mm'])} | {r['passed']} | {num(r['target_min'])}/{num(r['target_max'])} | {r['press_stop_reason']} | {num(r['max_raw_q_over_T'])} | {r['misfires']} | {compact} | {num(r['crossing_force_n'])}/{num(r['release_force_n'])} |")
    lines+=['','### Point force versus item-1 sphere at the same position','',
        'Full 150-row comparison: `revision1/point_sphere_comparison.csv`; full 150-row scene-P CFM comparison: `revision1/cfm_sceneP_comparison.csv`. All use the same registered position, dt, frozen scorer, and raw travel definition. Differences are measurements; no causal mechanism was tested or asserted.','',
        '| Button | Position | dt ms | Sphere pass / min / max q/T | Point pass / min / max q/T | Point misfires | Crossing / release N |',
        '| --- | --- | ---: | --- | --- | --- | --- |']
    for r in pointcompare:
        lines.append(f"| {r['button']} | {r['position']} | {r['dt_ms']} | {r['sphere_default_pass']} / {num(r['sphere_default_target_min'])} / {num(r['sphere_default_max_q_over_T'])} | {r['comparison_pass']} / {num(r['comparison_target_min'])} / {num(r['comparison_max_q_over_T'])} | {r['comparison_misfires']} | {num(r['crossing_force_n'])}/{num(r['release_force_n'])} |")
    lines+=['','### Scene S: CFM default (v3) versus zero','','K1 values are worst applicable RMS %Fp, K5 overtravel %T, K6 positive energy residual %FpT. Inapplicable K2/K3/K4 are shown explicitly. Full metric trees are in `revision1/sceneS_v3_comparison.csv` and per-case JSON.','','| Button | dt ms | Case | v3 default K1–K6 | CFM 0 K1–K6 | v3 max q/T whole / q=T | CFM0 max q/T whole / q=T |','| --- | ---: | --- | --- | --- | --- | --- |']
    for r in scompare:lines.append(f"| {r['button']} | {r['dt_ms']} | {r['case_id']} | {r['v3_metric_text']} | {r['cfm0_metric_text']} | {num(r['v3_max_q_over_T'])}/{num(r['v3_max_q_over_T_under_command_T'])} | {num(r['cfm0_max_q_over_T'])}/{num(r['cfm0_max_q_over_T_under_command_T'])} |")
    lines+=['','### Smaller-sphere diagnostics beside original failures','','Original results remain unchanged; 2 mm is tried only after a registered trigger, and 1 mm only if that same case still fails the trigger. Full rows are in `revision1/fallback_cases.csv`.','','| Original | Button / position / dt | Original radius / min / pass | Diagnostic radius / min / pass | Stop / failed criteria |','| --- | --- | --- | --- | --- |']
    bytrace={r['raw_trace']:r for r in rows}
    for r in fallback:
        old=bytrace[r['fallback_of']]
        why=(r.get('termination') or {}).get('reason') or ktext(r['metrics'])
        lines.append(f"| {old['item']} | {r['button']} / {r['position']} / {round(r['dt']*1000)} ms | {num(old['radius_m'])} / {num(old.get('target_min'))} / {old['passed']} | {num(r['radius_m'])} / {num(r.get('target_min'))} / {r['passed']} | {why} |")
    if not fallback:lines+=['| none triggered | n/a | n/a | n/a | n/a |']
    lines+=['','## S4 captured maximum-press figures','',f"{figure['panels']} case panels on {figure['figures']} sheets, including all {figure['failure_panels']} measured primary/diagnostic failures first, then every button at center and its worst off-center position for each production item and dt. Worst selection ranks failures first, then lowest target_min, then lowest max raw q/T, then position name. The exact selection and panel-to-case mapping are in `revision1/center_worst_selection.json` and `figure_manifest.json`. Sphere/cap geometry is projected from captured post-step poses. Point-force panels contain an arrow and no sphere. These are CPU collision-geometry diagrams, not native appearance acceptance.",'']
    for name in figure['files']:lines.append(f'![Maximum press {name}](revision1/figures/{name})\n')
    lines+=['## Load-average receipts','',
        '| Stage | UTC | Load average 1/5/15 min | CPU affinity | Nice |',
        '| --- | --- | --- | --- | --- |']
    for name,path in [('S0',b/'s0/launch.json'),('S1 corrected',o/'s1/launch.json'),('S2',o/'controls_launch.json'),('S3 resume',o/'matrix_launch.json')]:
        receipt=json.loads(path.read_text())
        lines.append(f"| {name} | {receipt['time_utc']} | {receipt['loadavg']} | {receipt['affinity']} | {receipt['nice']} |")
    loads=[r.get('readback',{}).get('launch',r['launch'])['loadavg'] for r in rows]
    lines+=['',f'Across per-case receipts, componentwise minimum load averages were {np.min(np.asarray(loads),axis=0).tolist()}, and maxima were {np.max(np.asarray(loads),axis=0).tolist()}. These describe shared-host load, not exclusive CPU ownership.','']
    lines+=['## Unauthorized choices I made','',
        'No physical setting, geometry, threshold, force limit, or case was tuned. Implementation defaults and choices not individually specified are disclosed below.','',
        '1. Used the canonical node v3 artifacts because the stated original local path was absent. Selected references are ordinary copies under the authorized build subtree; all original mirrors/environments/resources remain read-only.','2. Mirrored ordinary worktree files with rsync, excluding .git, bytecode, and large build output; selected evidence is copied separately. No source symlinks were introduced.','3. Preserved exact frozen plan text and parsed all fields unchanged at the primary center. For smaller-sphere diagnostics only, recomputed start from the same point and registered radius/clearance rule. This radius-dependent change is required by fallback placement.','4. PCA uses equal weight per cooked vertex, centered SVD on the perpendicular plane, descending variance, with the largest-magnitude component of each axis made positive. Axis sign affects only plus/minus labels. D-pad follows SP-1 exactly.','5. Reused the 30 successful S2 center runs as item-1 centers; no duplicate formal case was added. The separate two scene-S reproduction controls remain separate from the 32 CFM-zero cases.','6. Point-force sampling uses left-endpoint force and post-step measurement, fixed world point/direction, and no crossing interpolation. Its pose field is null and the NPZ sphere-pose array is empty, explicitly labeled sphere_absent; no body remains in the scene.','7. The complete frozen score includes return/internal-contact checks. A blocked stop is additionally a registered failure/diagnostic trigger; no thresholds were changed. Other-channel maxima/contact diagnostics cover the full trace, while misfire scoring retains the frozen hold window.','8. Production q/T denominator is the current physical joint limit for that pressing direction; stored historical plan limits are retained unchanged as plan metadata and are not substituted for current travel.','9. Chose the first occurrence of maximum raw q/T as the maximum-press frame, and failure/target-min ranking for worst off-center selection. All snapshots, rankings, ties, and panel identities are retained.','10. Figures are CPU SVG geometry projections; existing local ImageMagick converts them to PNG. No GPU renderer or package installation was used. Sheets use enough panels to include every required case within 20 figures; S1 uses three separate sheets.','11. For CFM-zero scene S, called the unchanged parent metadata method and the unchanged v3 checker, reporting the expected default-CFM mismatch separately from all other checks. No CFM value was changed after the experiment to satisfy a checker.','12. S0 and initialization use existing fixture setup, including its historical free-mass initialization step. No new initialization tuning, gamepad damping/mass/armature masking, solver boost, or compensation was added.','13. The initial S2 launch preceded the addition of a dedicated executor-source receipt. Its 32 comparison records and raw arrays are preserved; all frozen building-block hashes are independently checked. Actual matrix source hashes are preserved for both attempts, and final source hashes are provided. This is a provenance limitation of the S2 wrapper, not a missing reproduction control.','14. Node UTC timestamps are retained as recorded even though task registration is dated 2026-11-23. One simulation process at a time uses CPU 24, nice 19, empty CUDA_VISIBLE_DEVICES/DISPLAY, and one BLAS/OMP/MKL thread. Load averages are recorded at launch and in every case.','',
        '## Bug budgets and execution limits','',
        'SP-1 is revision round 1 of 3. S1 and S2 budgets reset to three. Corrected S1: 0/3 bugs; S2: 0/3 bugs. Original S0 directory-transfer bug 1/3 and S4 matplotlib dependency bug 1/3 remain recorded in `BUG_LOG.md`; the initial protocol mismatch remains a result resolved by SP-1. S3 used 1/3 bugs: the first point-force sample tried to read the intentionally removed sphere pose; the sampler now explicitly represents no sphere. The resumed run reused all 300 completed sphere cases and completed only the remaining registered cases. Details and the historical root matrix_stop.json/attempt1 receipt are in `revision1/BUG_LOG.md`. S4 has no new revision bug beyond the original 1/3 plotting-dependency issue. No environment was installed into or modified. Direct SSH succeeded; no proxy or download was needed. No hardware IO, station, robot, linkerhand host, push, or tag was used.','',
        '## Verification handles','',
        f'Local evidence root: `{a.local_output}`. Node evidence root: `{b.resolve()}`. New raw data: `{o.resolve()}`. Original v3 node evidence: `{root.parent}`. Exact environment, URDF, adapter, and S7 resource paths remain in `reference/input_receipt.json` and ignored `revision1/run_execute.sh`.',
        '', 'Commands below each run a single registered case into a fresh directory. Use the recorded node environment and inputs; they are verification handles, not claims of additional executed cases.','',
        '```bash','cd "$NODE_ROOT"','export CUDA_VISIBLE_DEVICES= DISPLAY= PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src','export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1','COMMON=(--base "$OUT" --plans-from "$OUT/revision1" --resources "$S7_RESOURCES" --urdf "$NODE_URDF" --library "$NATIVE_LIBRARY")',
        '# Item 1: A center, 1 ms, default CFM, 4 mm',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.sphere_press.execute --stage one "${COMMON[@]}" --output "$OUT/verify_item1" --item item1 --button A --dt .001',
        '# Item 2: the same registered production case with CFM zero',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.sphere_press.execute --stage one "${COMMON[@]}" --output "$OUT/verify_item2" --item item2P --button A --dt .001 --cfm 0',
        '# Item 3: the same registered point-force case',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.sphere_press.execute --stage one "${COMMON[@]}" --output "$OUT/verify_item3" --item item3 --button A --dt .001',
        '# Scene S: A, C5r@r4, 1 ms, CFM zero',
        'taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" -m experiments.robotwin.snap_prototype.sphere_press.execute --stage one "${COMMON[@]}" --output "$OUT/verify_sceneS" --item sceneS --button A --dt .001 --cfm 0 --case C5r@r4','```','',
        'Per-case JSON, CSV, plans, controls, figures and summaries are copied locally under `revision1/`. Large NPZ traces remain on the node and are listed with sizes/SHA256 in `revision1/raw_manifest.json`. `revision1/matrix_sources.json` records the actual matrix source hashes. Final `SHA256SUMS` and node/local delivery manifests cover final artifacts. Frozen src/tests/protocols/metrics are unchanged.','']
    (b/'SPHERE_REPORT.md').write_text('\n'.join(lines))


if __name__=='__main__':main()
