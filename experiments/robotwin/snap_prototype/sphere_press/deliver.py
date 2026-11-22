"""Summarize the S0/S1 critical stop without launching physics or changing inputs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from html import escape
from scipy.spatial import ConvexHull

from xbox_gamepad_physics.teleop.views import project
from .prepare import save


def csv_write(path, rows):
    if not rows:return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def vec(value):
    return '['+', '.join(f'{v:.12g}' for v in value)+']'


def figures(out,plans,hulls,frozen):
    groups=[('face',['A','B','X','Y','View','Menu','Guide'],'buttons_close'),
            ('shoulders',['LB','RB'],'triggers'),
            ('sticks_dpad',['L3','R3','Dpad_up','Dpad_down','Dpad_left','Dpad_right'],'buttons_close')]
    colors=['#d62728','#1f77b4','#17becf','#ff7f0e','#9467bd']
    for title,names,view in groups:
        cols=4 if len(names)>4 else len(names);nr=(len(names)+cols-1)//cols
        width=cols*410;height=nr*390+150
        svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
             '<rect width="100%" height="100%" fill="white"/>',
             '<defs><marker id="arrow" markerWidth="8" markerHeight="6" refX="8" refY="3" orient="auto"><path d="M0,0 L8,3 L0,6" fill="black"/></marker></defs>']
        def text(x,y,value,size=13):
            svg.append(f'<text x="{x}" y="{y}" font-family="DejaVu Sans" font-size="{size}">{escape(value)}</text>')
        text(20,28,f'S1 {title}: cooked cap hulls, {view} camera',21)
        text(20,51,'Initial pose. Five fresh ray plans. No physics step / maximum-press frame.',16)
        for i,name in enumerate(names):
            x0=(i%cols)*410;y0=(i//cols)*390+75
            selected=[r for r in plans if r['dt']==.001 and r['button']==name]
            all_v=[np.asarray(v) for v in hulls[name]]
            projected=[np.array([project(view,p) for p in v]) for v in all_v]
            xy=np.concatenate(projected);low=xy.min(0);high=xy.max(0)
            span=max(high-low);scale=280/span;middle=(low+high)/2
            def screen(p):return np.array([x0+200,y0+205])+(np.asarray(p)-middle)*scale
            for v,pr in zip(all_v,projected):
                for triangle in ConvexHull(v).simplices:
                    points=' '.join(f'{p[0]:.3f},{p[1]:.3f}' for p in map(screen,pr[triangle]))
                    svg.append(f'<polygon points="{points}" fill="#d5dbdf" fill-opacity=".13" stroke="#88959e" stroke-opacity=".35" stroke-width=".25"/>')
            for row,color in zip(selected,colors):
                q=screen(project(view,row['plan']['point_m']))
                svg.append(f'<circle cx="{q[0]}" cy="{q[1]}" r="4.5" fill="{color}"/>')
            c=selected[0]['plan'];p=np.array(c['point_m']);d=np.array(c['direction'])
            q=screen(project(view,p));end=screen(project(view,p+.004*d))
            if np.linalg.norm(end-q)>1:
                svg.append(f'<line x1="{q[0]}" y1="{q[1]}" x2="{end[0]}" y2="{end[1]}" stroke="black" stroke-width="2" marker-end="url(#arrow)"/>')
            else:
                for sign in (-1,1):
                    svg.append(f'<line x1="{q[0]-7}" y1="{q[1]-sign*7}" x2="{q[0]+7}" y2="{q[1]+sign*7}" stroke="black" stroke-width="1.5"/>')
            old=screen(project(view,frozen[name]['point_m']))
            svg.append(f'<rect x="{old[0]-8}" y="{old[1]-8}" width="16" height="16" stroke="black" fill="none" stroke-width="1.5"/>')
            delta=np.linalg.norm(p-np.array(frozen[name]['point_m']))*1e6
            text(x0+15,y0+18,f'{name}: center offset {delta:.6g} um',17)
            text(x0+15,y0+370,'press '+vec(d),10)
        labels=['center','+u1','-u1','+u2','-u2']
        for i,(label,color) in enumerate(zip(labels,colors)):
            x=20+i*130
            svg.append(f'<circle cx="{x}" cy="{height-45}" r="5" fill="{color}"/>');text(x+12,height-40,label)
        text(20,height-17,'Black square: frozen T4 center. Arrow / X: press direction / into view. Panels fit individual caps.',13)
        svg.append('</svg>');(out/'figures'/f'S1_{title}.svg').write_text('\n'.join(svg))


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--local-output',type=Path,required=True);a=p.parse_args();o=a.output
    historical_root=Path(json.loads((o/'reference/input_receipt.json').read_text())['node_mirror'])/'build/experiments/snap_phase3/v3'
    (o/'figures').mkdir(exist_ok=True)
    plans=json.loads((o/'s1/plans.json').read_text())
    comparisons=json.loads((o/'s1/center_comparison.json').read_text())
    hulls=json.loads((o/'s1/cap_hulls.json').read_text())
    suite=json.loads(Path('tests/acceptance/data/ruling20_sdf303_v1.json').read_text())
    frozen={r['case_id']:r['plan'] for r in suite['cases']}
    figures(o,plans,hulls,frozen)
    table=[]
    for r in plans:
        q=r['plan'];row=dict(button=r['button'],position=r['position'],dt_ms=round(r['dt']*1000),status=r['status'],
            point_m=vec(q['point_m']),start_m=vec(q['start_m']),press_direction=vec(q['direction']),
            u1=vec(r['u1']),u2=vec(r['u2']),h1_m=r['h1_m'],h2_m=r['h2_m'])
        table.append(row);save(o/'s1/cases'/f"dt{round(r['dt']*1000)}_{r['button']}_{r['position']}.json",r)
    csv_write(o/'plans.csv',table)
    centre=[]
    for r in comparisons:
        old=frozen[r['button']];fresh=next(x['plan'] for x in plans if x['dt']==r['dt'] and x['button']==r['button'] and x['position']=='centre')
        centre.append(dict(button=r['button'],dt_ms=round(r['dt']*1000),pass_gate=r['pass_gate'],
            delta_point_um=float(np.linalg.norm(np.array(old['point_m'])-fresh['point_m'])*1e6),
            delta_start_um=float(np.linalg.norm(np.array(old['start_m'])-fresh['start_m'])*1e6),
            differing_fields=','.join(r['differences']),frozen_point_m=vec(old['point_m']),fresh_point_m=vec(fresh['point_m']),
            frozen_limits=json.dumps(old['limits']),fresh_limits=json.dumps(fresh['limits'])))
    csv_write(o/'center_comparison.csv',centre)
    rb=json.loads((o/'s0/readbacks.json').read_text())
    csv_write(o/'readbacks.csv',[dict(scene=r['scene'],dt_ms=round(r['dt']*1000),button=r.get('button','ALL'),radius_mm=r.get('radius_m',0)*1000,
        pass_gate=r['pass_gate'],cfm_default=json.dumps(r['cfm']['default']),cfm_zero=json.dumps(r['cfm']['zero']),cfm_restored=json.dumps(r['cfm']['restored'])) for r in rb])
    unique=[r for r in centre if r['dt_ms']==1]
    unchanged=True
    for r in plans:
        twin=next(x for x in plans if x['dt']!=r['dt'] and x['button']==r['button'] and x['position']==r['position'])
        unchanged &= {k:v for k,v in r.items() if k!='dt'}=={k:v for k,v in twin.items() if k!='dt'}
    historical=[]
    with (o/'reference/revision1/pad_cases.csv').open() as f:
        for row in csv.DictReader(f):
            if row['suite']=='T4':
                q=json.loads(row['l2_flag_quantities']);historical.append(dict(dt_ms=int(row['dt_ms']),button=row['case'],quantities=q))
    save(o/'historical_v4_t4.json',historical)
    spec=json.loads(Path('experiments/common/snap_prototype/sphere_press_v1.json').read_text())
    planned_counts=dict(item1=150,item2_scene_P=150,item2_scene_S=32,item3=150,S2_scene_P=30,S2_scene_S=2)
    summary=dict(status='STOP: S1 critical centre-plan mismatch; reviewer decision required',
        escalations=['S1 fresh contact_plan differs from frozen T4 recorded plans'],
        owner_centre_unreachable_escalations=None,owner_escalation_reason='No production sphere presses ran; no reachability claim can be made',
        S0=dict(pass_gate=True,cells=len(rb),hash_entries=97),S1=dict(pass_gate=False,plans=len(plans),
            center_checks=len(centre),center_checks_failed=sum(not r['pass_gate'] for r in centre),
            contact_point_checks_failed=sum('point_m' in r['differences'] for r in comparisons),off_cap=0,dt_independent=unchanged,physics_steps=0),
        S2=dict(status='not run',scene_P=0,scene_S=0),S3=dict(status='not run',item1=0,item2_scene_P=0,item2_scene_S=0,item3=0,fallbacks=0),
        S4=dict(status='maximum-press figures unavailable; no press ran',diagnostic_figures=3),planned_counts=planned_counts,
        bug_budget=dict(S0=1,S1=0,S2=0,S3=0,S4=1))
    save(o/'summary.json',summary)
    lines=['# Sphere-press protocol v1 — critical stop at S1','',
        '**REVIEWER ESCALATION: fresh center plans differ from the frozen T4 plans. S2 and S3 were not run.**',
        'There is no center-unreachable owner escalation: reachability has not been measured. No scientific acceptance verdict is available. This report does not change the v3 verdict or production configuration.','',
        'S0 passed 18/18 readback cells and 97/97 input hash entries. S1 generated 150/150 plans, with zero off-cap rays and zero physics steps. The plans are identical across dt. Of 30 center checks, 24 differ in at least one checked field; 20 differ in contact/start position. Six checks pass. Three initial-pose diagnostic figures were rendered. No maximum-press state exists.','',
        '## Critical findings first','',
        '| Button | Contact delta, µm (both dt) | Differing fields | Frozen / fresh upper limit |',
        '| --- | ---: | --- | --- |']
    for r in unique:
        lines.append(f"| {r['button']} | {r['delta_point_um']:.12g} | {r['differing_fields'] or 'none'} | {r['frozen_limits']} / {r['fresh_limits']} |")
    lines += ['',
        'Differences are actual recorded values, not inferred physics failures. For example, R3 contact Z is 0.0587393157184124 m in the frozen T4 record versus 0.059937480837106705 m from the fresh neutral-pose ray. B differs by 0.372122973204 mm and Y by 0.697989016771 mm. A and X fail only the extra limits comparison; their contact/start/direction match. Even excluding limits, the other center-position failures require the task-mandated stop.','',
        'The frozen suite loads its plans directly from `tests/acceptance/data/ruling20_sdf303_v1.json`; `executor.reset_case()` does not call `probe.contact_plan()`. The fresh plans here call the unchanged function on the S7 pad loaded at each frozen root pose, before any step. This code-path difference is confirmed. Why the historical recorded points differ is **not confirmed**.','',
        'Testable hypothesis (not executed): the frozen point capture used a different cap state or historical limit/geometry configuration than the fresh neutral S7 load. Minimum discriminating check: inspect the original `source_paths` ball-plan/live-config/trace joint values at capture; transform their cap hulls into the same root frame and raycast without stepping. A point shift matching the recorded capture-state displacement supports a state difference; neutral-state equality with changed source vertices/limits supports a geometry/configuration difference; neither match refutes both explanations. No source, geometry, limit, tolerance, or setting was changed to make this gate pass.','',
        'A second issue needs a reviewer ruling before matrix scoring: frozen T4 criteria use D-pad threshold 0.3; `probe.threshold()` and `probe.misfires()` use 0.95. The protocol simultaneously says T4 criteria unchanged and specifies misfires per `probe.misfires`. No alternative scoring has been adopted.','',
        '## Reviewer-verified context reproduced','',
        'Specification: `experiments/common/snap_prototype/sphere_press_v1.json`, registration commit `3b9b88d2354c40c482048c84a31a2dd6fe64f6ec`. It was read in full before execution; frozen status and all three requested items are retained.','',
        'User decision (2026-11-23), verbatim:','',
        '> 我们还是放弃用真实的灵巧手去按压，回归小球/用力点的方式来验证吧','',
        '> 如果失败了可以尝试把小球变小，123都测','',
        'Translation: drop the dexterous-hand presser and return to sphere / force-point validation; if a case fails, try a smaller sphere; run all three items. Dexterous-hand work was canceled and removed. No hand geometry was loaded or used.','',
        'Read-only building blocks: `rc/pad_suite.py` (l2_flag with snapshot binding and native-cone exception), acceptance `probe.py` (BallProbe/contact_plan/ray_surface/misfires/threshold/SETTINGS/PRESS_STOP), `timestep_suite.py`, `run_suite.py`, `executor.py`, v3 run/presser, and l2 binding patch. The production and fixture loaders were imported without source edits.','',
        'Historical v3 evidence was read from the canonical node mirror because the stated local v3 directory is absent in this worktree. Report, pad/fingertip CSVs, v4 input receipts, and input receipt are copied unchanged under `reference/`. Historical V4 l2_flag T4 passed every case except Pair; Guide target minima were about 0.98595 at 1 ms and 0.97673 at 4 ms. These historical results are not current reproductions. The two required scene-S controls are A/1 ms/C5r@r4 and Guide/4 ms/C5t@r7; neither was run after this critical stop.','',
        '## S0 inputs and readbacks','',
        'All 97 checked hash entries match: the two historical fixture/adapter hashes, all 94 V4 input entries, and the separately checked S7 manifest (the latter duplicates the corresponding historical manifest entry). Exact file paths and values are in `s0/inputs.json`.','',
        '- Fixture URDF: `b52c15ea8190854e97fec1ee17b61b4b69d1bf01739df3aaf016369ddac87ec1`.','- Native adapter: `32c375fe1d384f222012e3a81f18732674377eab73d37edf96f457da059b6a2e`.','- S7 manifest: `4f9bae3e25db4addf9c51702816445b0c1de32342bb356657b4e9ce424cd2e51`.','',
        'Exact wheel version: `3.0.3+concon.physx5.6.1.a3.l2dev1`. Scene creation sets `enable_external_forces_every_iteration=True`; native scene readback is True in all 18 cells. Production pad and scene-S gamepad/presser iterations read [10,1] at 1 ms and [64,16] at 4 ms. Pad solver-policy readbacks are archived. No iteration boost or compensation is used.','',
        'Scene P: all 21 articulation links, at both dt, were read at default CFM 0.02500000037252903, set to zero, read as 0.0, then restored exactly. Scene S: the button and sphere-bearing presser link were similarly checked for every four-button × two-dt × two-radius initialization cell (16 cells). Presser roots are not named as CFM-zero targets by the scene-S protocol. Default and zero readbacks pass V3-1. No damping, mass, or armature masking was applied to a gamepad.','',
        'Point-force API exists on the actual articulation link: `PhysxArticulationLinkComponent.add_force_at_point`, inherited from `PhysxRigidBodyComponent`, signature `(force: float32[3], point: float32[3], mode="force")`. The method docstring from the installed primary binding is retained in each P receipt. It was inspected, not used to apply a force.','',
        'Native-cone allowlist before/after/restored: `[a2,a3]` → `[a2,a3,l2dev1]` → `[a2,a3]`, with full exact version strings and the imported V4 justification in `s0/native_cone_allowlist_exception.json`. S1 has its own restored receipt.','',
        'Registered sphere protocol SHA256: `439366227a5e9b9cb00e3e1d089450735c517948aac97f4e4e36b53fdc00b3c3`. It matches the bytes in registration commit `3b9b88d`.','',
        'V3-1 rule used by the unchanged imported helper: `abs(readback - specified) <= 1e-6 * abs(specified) + 1e-12` in SI units for float32-stored quantities; discrete checks remain exact; D-pad center mapping error must be <=1e-7 m. S0 scene-S uses the unchanged v3 configuration and geometry checks. Full unrounded values remain in JSON.','',
        '## S1 plans and diagnostic figures','',
        'The full 150-row plan table is `plans.csv`; `s1/plans.json` and 150 files in `s1/cases/` retain full precision. Rows below show the 75 dt-independent plans (both 1 and 4 ms were computed and match exactly). h and point/start coordinates are meters; u and press are dimensionless world vectors. No position is off cap.','',
        '| Button | Position | Contact point m | Start point m | Press direction | u1 | u2 | h1 / h2 m |','| --- | --- | --- | --- | --- | --- | --- | --- |']
    for r in table:
        if r['dt_ms']==1:
            lines.append(f"| {r['button']} | {r['position']} | {r['point_m']} | {r['start_m']} | {r['press_direction']} | {r['u1']} | {r['u2']} | {r['h1_m']:.12g} / {r['h2_m']:.12g} |")
    lines += ['']
    for title in ('face','shoulders','sticks_dpad'):
        lines += [f'![S1 {title}](figures/S1_{title}.png)','']
    lines += ['These are perspective projections of the cooked collision hulls from the exact T4 camera presets, not native-renderer appearance acceptance. All 15 caps and their five fresh contact points are shown; black squares mark frozen centers; press arrows/crosses and numerical directions are labeled. They show the initial pose, not maximum press. Views nearly parallel to the press direction can hide depth shifts; the numerical delta and comparison table carry that evidence.','',
        '## S2 controls','',
        '| Control | Required | Executed | Gate |','| --- | ---: | ---: | --- |','| Scene P, center, default CFM, 4 mm | 30 | 0 | not run after S1 stop |','| Scene S, default CFM, two named v3 cells | 2 | 0 | not run after S1 stop |','',
        'The registered numeric tolerance remains rtol=1e-9, atol=1e-12, with exact signal_passed/misfires. No reproduction-pass claim is made. `historical_v4_t4.json` is explicitly historical.','',
        '## Items 1–3, scene S, fallback, and S4','',
        '| Item | Required primary cases | Executed | Result |','| --- | ---: | ---: | --- |','| 1: production sphere, default CFM | 150 | 0 | not run |','| 2: production sphere, CFM 0 | 150 | 0 | not run |','| 2: scene-S articulation sphere, CFM 0 | 32 | 0 | not run |','| 3: production point force | 150 | 0 | not run |','| Smaller sphere diagnostics | triggered cases only | 0 | no measured press failure to trigger fallback |','',
        'Target extrema, pass/fail, press stop, raw max q/T, misfires, non-cap contacts, other-channel maxima, crossing/release forces, center/worst-off-center comparisons, and scene-S K1–K6 CFM comparisons are unavailable because no load case ran. Missing values are not zero and are not passes. Historical v3 fingertip values remain in the unchanged reference CSV; no new CFM-zero comparison exists. No sphere/cap maximum-press figures were fabricated.','',
        '## Unauthorized choices I made (implementation defaults and choices disclosed)','',
        'No intentional deviation from a registered physical value was adopted. The following implementation choices were not individually prescribed and are disclosed for review:','',
        '1. Copied canonical historical references into the authorized output subtree because the suggested local v3 directory is absent; alternative was stopping immediately for those missing local copies. Canonical node inputs were explicitly supplied and were accessible read-only.','2. Used ordinary rsync of the worktree, excluding `.git`, ignored build output, and bytecode; copied selected build references separately. Existing mirrors, environments, sources, and snapshots remain read-only.','3. Used fresh, unstepped S7 gamepads at frozen case root poses for S1. Compared fresh `probe.contact_plan()` against the frozen T4 stored plans using V3-1 scalar tolerance. Alternative was silently substituting frozen plans or accepting depth differences; neither was taken. The center ambiguity now requires reviewer direction.','4. Compared axis/pivot/limits in addition to contact/start/direction. This adds limit-only mismatches for A/X, explicitly separated above; contact-point mismatches independently trigger the required stop.','5. PCA uses concatenated cooked hull vertices with equal vertex weights, orthogonal projection, centered SVD, descending singular values. Each principal-axis sign is fixed by making its largest-magnitude world component positive. Alternative sign choices swap only plus/minus labels. D-pad u1 follows the signed T4 arm and u2 is normalized press cross u1; h1=h2=4 mm. Ray origins use the fresh center contact plus offset, preserving the same line parallel to the press direction.','6. Computed all S1 plan comparisons before raising the aggregate critical stop. No physics step ran in S1. S0 scene-S initialization calls the existing FingertipModel initializer, whose inherited setup includes one free-mass scene step; these are initialization readbacks, not acceptance load cases.','7. Checked default/zero/restoration CFM on all 21 pad links and the named scene-S button/presser links, then discarded the S0 scenes. No sphere P CFM setter exists or was needed.','8. Rendered three CPU-only SVG diagnostic sheets of cooked collision hulls using imported T4 perspective camera projection. Alternative native SAPIEN appearance rendering would require an unverified rendering setup and is not needed to document a no-physics plan gate. These figures are labeled geometry diagrams and carry no appearance-readiness claim.','9. Kept the node\'s recorded UTC timestamps unchanged (2026-11-22T23:21Z), although the task/protocol is dated 2026-11-23. No assumption about the reason for the date difference is made.','10. No item-3 force-point frame convention, force sampling convention, worst-case selection rule, or ambiguous D-pad scoring rule was adopted, since execution stopped before those decisions were needed.','',
        '## Execution conditions and bug budget','',
        'All node simulation initialization ran sequentially in one process at a time, CPU-only (`CUDA_VISIBLE_DEVICES=`), `taskset -c 24 nice -n 19`, cpu_workers=0; BLAS/OMP/MKL threads were 1, DISPLAY empty, bytecode writes disabled. Launch/load receipts: S0 final load [29.685546875,38.44091796875,36.10302734375]; S1 final [31.63134765625,38.30322265625,36.1064453125]. Direct SSH succeeded on its first attempt; no proxy, download, package install, hardware IO, station, or robot access occurred.','',
        'S0 bug budget: 1/3 (nested node output directory omitted before transfer/launch; rsync code 11 and log-open failure occurred before Python; explicit mkdir fixed delivery; S0 subsequently passed). S1: 0/3; critical plan differences are results, not relabeled as a bug. S2/S3: 0/3. S4: 1/3 (matplotlib unavailable; replaced optional plotting dependency with direct SVG drawing; no environment changes). See `BUG_LOG.md`.','',
        '## Verification handles','',
        f'Local output: `{a.local_output}`. Node output: `{o.resolve()}`. Canonical v3 input: `{historical_root}`. Exact historical environment/URDF/adapter/resource paths are in `reference/input_receipt.json` and `run_stage.sh`; no private absolute path is embedded in committed executor files.','',
        '```bash','cd "$NODE_ROOT"','export CUDA_VISIBLE_DEVICES= DISPLAY= PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:src','export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1','taskset -c 24 nice -n 19 "$NODE_ENV/bin/python" \\','  -m experiments.robotwin.snap_prototype.sphere_press.prepare --stage s0 \\','  --resources "$S7_RESOURCES" --urdf "$NODE_URDF" \\','  --library "$NATIVE_LIBRARY" --output "$OUT"','# The identical command with --stage s1 reproduces the critical plan check.','```','',
        'One-case commands for items 1/2/3 are unavailable: those runners were not implemented or launched after the required S1 stop. Presenting a command as tested would be misleading. The registered matrices and all later parameters remain frozen for resumption after reviewer direction.','',
        'Key raw/summary files: `s0/inputs.json`, `s0/readbacks.json`, `s0/native_cone_allowlist_exception.json`, `s1/plans.json`, `s1/center_comparison.json`, `s1/cap_hulls.json`, `s1/cases/*.json`, `plans.csv`, `center_comparison.csv`, `readbacks.csv`, `summary.json`, and three `figures/S1_*.png`. Logs are `s0.log` and `s1.log`. There are no new load-case NPZ files. `SHA256SUMS` and `node_manifest.json` cover the delivered evidence; `key_source_sha256.json` covers the frozen inputs and new executor.','',
        '## Reviewer decisions needed','',
        '1. Should center plans use the exact stored frozen T4 plans (to reproduce V4), while fresh cooked-hull PCA/rays are used only for offsets, or should fresh neutral `contact_plan()` results replace them? The second choice changes the reproduction inputs and needs explicit protocol direction.','2. For D-pad scoring, should the frozen T4 0.3 target/misfire criterion be preserved, or should `probe.threshold`/`probe.misfires` 0.95 apply where the sphere protocol names them?','']
    (o/'SPHERE_REPORT.md').write_text('\n'.join(lines))
    source_paths=[Path('experiments/common/snap_prototype/sphere_press_v1.json'),Path('experiments/robotwin/snap_prototype/rc/pad_suite.py'),Path('experiments/robotwin/snap_prototype/v3/presser.py'),Path('experiments/robotwin/snap_prototype/v3/run.py')]
    source_paths += list(Path('experiments/robotwin/snap_prototype/sphere_press').glob('*.py'))
    source_paths += list(Path('tests/acceptance').rglob('*.py'))+[Path('tests/acceptance/data/ruling20_sdf303_v1.json')]
    save(o/'key_source_sha256.json',{str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in source_paths})


if __name__=='__main__':main()
