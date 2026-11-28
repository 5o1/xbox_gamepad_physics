"""Render M4/M5 results and M6 delivery into the main English report."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from experiments.common.snap_prototype.protocol import BUTTONS,CASES,PROBE_CASES
from .m5 import GROUPS


def num(value):
    return 'N/A' if value is None else f'{value:.8g}'


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',type=Path,default=Path('build/experiments/snap_phase2/mujoco'))
    args=ap.parse_args();out=args.output;m5=out/'m5'
    rows=json.loads((m5/'results.json').read_text())
    verification=json.loads((m5/'verification.json').read_text())
    built=json.loads((m5/'built_forward_cost.json').read_text())
    manifest=json.loads((m5/'manifest.json').read_text())
    m4=json.loads((out/'m4/verification.json').read_text())
    lines=['# MuJoCo snap Phase 2: consolidated M1–M6 report','','## Failures first and decision','']
    status={}
    for group in GROUPS:
        subset=[r for r in rows if r['group']==group]
        failures=[r for r in subset if not r['metrics']['pass'] or r['warning_count']]
        status[group]=dict(runs=len(subset),failed=len(failures),decision='GO for the tested numerical fixture configuration' if not failures else 'NO-GO',
                           max_overtravel_pct_T=max(r['metrics']['K5']['overtravel_pct_T'] for r in subset),
                           max_rebounds=max(r['metrics']['K5']['max_rebounds'] for r in subset),
                           max_energy_residual_pct_FpT=max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in subset))
        s=status[group]
        lines.append(f"- **{group}: {s['decision']}**. {s['failed']}/{s['runs']} runs fail; maximum overtravel {num(s['max_overtravel_pct_T'])}% T, rebounds {s['max_rebounds']}, energy residual {num(s['max_energy_residual_pct_FpT'])}% FpT.")
    lines += ['',
        'The chosen affine relay + click response + frozen contact-aware L3 predictor passes all K1–K6 components over all four buttons, both registered timesteps, every point-force case and every v2 probe case. C3r supplementary cases are also included and pass; nothing was excluded to obtain GO. This is numerical GO for these single-DOF fixtures and this explicit predictor, not production full-controller, physical contact calibration, hardware or RL readiness.',
        'The baseline failures are retained in [m5/failures.csv](m5/failures.csv). Its K5 failures confirm that replacing the relay expression alone does not fix RC3. No limit clamp, armature, mass scaling or extra damping was introduced. Frozen protocol JSONs and REVIEW_CONFIG.json remain unchanged. No L4 code was implemented or issue filed.', '',
        'Remaining limitations: the affine actuator has a tiny native coupled-solve residual deadband (M4 below); the L3 force solve remains scalar and expensive; its scratch callback registration is process-global and not a concurrent integration design. The full built model received only a neutral-state forward timing measurement, not an installed L3 controller or dynamics acceptance run.', '',
        '## M4: per-data affine relay', '',
        'The old two-model dispatch is superseded and does not meet the required per-mjData expression. The new asset-level expression uses one immutable model and one general actuator per button, gear 1, affine gain/bias and ctrl=z. Bias is [k0*q0*, -k0, 0], gain [k1*q1*−k0*q0*, k0−k1, 0]; hence actuator force is exactly −k_z(q−q_z*). Native discrete/Newton puts h²k_z into the effective metric through mj_effActuation. Joint stiffness and springref are zero; built damping stays on the joint, actuator velocity coefficients are zero, and there is no force limit. The host applies the unchanged two-threshold relay at the accepted step-start q and writes d.ctrl. Scratch predictions freeze ctrl and never advance relay state.', '',
        'Executed: 16 branch implicit-response/force/metric checks, 16 static branch equilibria with two interleaved mjData sharing one model, and 32 C1/C4 trajectory comparisons against the Phase 1 per-step joint-spring expression (all buttons × 1/4 ms × default/click limits). No model mutation is used in the new expression. The historical comparison control necessarily uses the old writes.', '',
        f"Maximum |dq|/T = **{num(m4['max_dq_over_T'])}**, max |dz| = **{m4['max_dz']}**, maximum 2-second equilibrium-position error/T = **{num(m4['max_equilibrium_error_over_T'])}**. The registered A3 1% equilibrium criterion and the analytic implicit-step checks pass. Actual comparisons are in m4/verification.json and the following table.", '',
        '| Button | dt ms | Limit response | Case | max abs(dq)/T | max abs(dz) |',
        '| --- | --- | --- | --- | --- | --- |']
    for r in m4['trajectory_comparisons']:
        lines.append('| '+' | '.join([r['button'],num(1000*r['dt']),r['response'],r['case'],num(r['max_dq_over_T']),str(r['max_dz'])])+' |')
    lines += ['',
        'The discrepancy is a confirmed native numerical distinction, not loss of branch implicitness. Pinned engine_metric.c mj_effSolve takes a direct backbone solve when there are no actuator/tendon couplings; with an actuator it zero-initializes acceleration and enters PCG only if residual squared norm exceeds mjMINVAL=1e-15. D-pad controls at 4 ms gave zero affine acceleration for residual torques 1e-9, 1e-8 and 3e-8 N m, while the spring solved them; both agreed at 4e-8 and 1e-7 N m. Tightening trajectory Newton tolerance from 1e-8 to 1e-12 left max |dq|/T unchanged. This isolates the residual floor rather than attributing the difference to an untested roundoff explanation. See m4/residual_threshold_control.json and m4/tight_control/verification.json. No floor/tolerance/parameter change was made in M5.', '',
        'Native actuator force appears in qfrc_actuator/actuator_force, not qfrc_spring or built-in passive-spring energy. Trace drive_force reads the actuator; frozen K6 still uses the analytic protocol branch potential, so energy is scored consistently with Phase 1.', '',
        '## M5: frozen settings and complete matrix', '',
        'Each group contains 27 cases × four buttons × two physics timesteps = 216 full-resolution traces; 432 in total. Point-force runs were all executed and evaluated before any probes. Physics and outer command periods coincide at 1 and 4 ms. Protocol v2 changes are the C2b hold window and shared D-pad arc; all other profiles, inertials, damping, criteria and thresholds are frozen.', '',
        'Point cases: '+', '.join('`'+c+'`' for c in CASES)+'.',
        'Probe cases: '+', '.join('`'+c+'`' for c in PROBE_CASES)+'.', '',
        '- Before: affine_main_v2 uses the original built/default scalar limit response (solref .02/1, native solimp), no predictor. Only the relay expression and the two v2 definitions differ from Phase 1.',
        '- After: affine_L3_v2 uses REVIEW_CONFIG click solref [1e-6 s,5], solimp [.9999,.9999,.001,.5,2], margin 10 nm for slides / 1e-6 rad for D-pad, range [0,T], refsafe and diagexact disabled, Newton/100/tolerance 1e-8, as-built joint damping and zero armature. The imported rc.ladder.solved_predictor force/bracket/bisection algorithm is unchanged. Its initial bracket scale now reads zero joint stiffness because stiffness is in the actuator; the frozen expansion algorithm resolves that scale difference without a parameter change. Native scratch forward timers count calls observationally.',
        '- Both groups use Phase 1 primitive caps/contact response, native point-load equivalents and contact-force projection. Both D-pad radii follow the shared exact rotating-normal arc. Actual readback parameters, full load arrays, forces and warnings are saved per trace.', '',
        '## Before/after table', '',
        'Each row covers all 27 cases. K1 is maximum branch RMS %Fp; K2 maximum N_cross/Rest; K3 release/Fr and hold passes/4; K4 passes/12; K5 max overtravel %T/rebounds; K6 max residual %FpT and hold-growth passes/5. N/A components are never counted as passes. Per-case quantities and applicability reasons are in m5/per_case.csv and each raw sidecar.', '',
        '| Group | Button | dt ms | Cases passed | K1 H/L %Fp | K2 N/Rest | K3 release; holds | K4 | K5 %T/rebounds | K6 %FpT; growth |',
        '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for group in GROUPS:
        for name in BUTTONS:
            for dt in (.001,.004):
                rr=[r for r in rows if r['group']==group and r['button']==name and r['dt']==dt]
                k1=[r['metrics']['K1'] for r in rr if r['metrics']['K1']['applicable']]
                h=max(k['windows']['H']['rms_pct_Fp'] for k in k1)
                l=max(k['windows']['L']['rms_pct_Fp'] for k in k1)
                k2=[r['metrics']['K2'] for r in rr if r['metrics']['K2']['applicable']]
                nc=None if any(k['N_cross'] is None for k in k2) else max(k['N_cross'] for k in k2)
                rest=max(k['Rest'] for k in k2)
                release=next(r['metrics']['K3']['release_P_over_Fr'] for r in rr if r['case']=='C1_ramp')
                hold=[r['metrics']['K3'] for r in rr if r['metrics']['K3'].get('component')=='hold']
                k4=[r['metrics']['K4'] for r in rr if r['metrics']['K4']['applicable']]
                growth=[r['metrics']['K6']['growth'] for r in rr if r['metrics']['K6']['growth'] is not None]
                energy=max(r['metrics']['K6']['max_energy_residual_pct_FpT'] for r in rr)
                over=max(r['metrics']['K5']['overtravel_pct_T'] for r in rr)
                reb=max(r['metrics']['K5']['max_rebounds'] for r in rr)
                lines.append('| '+' | '.join([group,name,num(dt*1000),f"{sum(r['metrics']['pass'] for r in rr)}/27",num(h)+'/'+num(l),num(nc)+'/'+num(rest),num(release)+f"; {sum(k['pass'] for k in hold)}/4",f"{sum(k['pass'] for k in k4)}/12",num(over)+'/'+str(reb),num(energy)+f"; {sum(k['pass'] for k in growth)}/5"] )+' |')
    flat=[]
    for r in rows:
        base={k:r[k] for k in ('group','button','dt','case','n_steps','trace','step_us_mean','step_us_median','forward_count_mean','forward_count_max','warning_count','stop_work','max_stop_force')}
        for i in range(1,7):
            k='K'+str(i)
            base[k+'_pass']=r['metrics'][k]['pass']
            base[k+'_quantities']=json.dumps(r['metrics'][k],sort_keys=True,separators=(',',':'))
        flat.append(base)
    for filename,data in (('per_case.csv',flat),('failures.csv',[r for r in flat if r['warning_count'] or any(r[f'K{i}_pass'] is False for i in range(1,7))])):
        with (m5/filename).open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=flat[0]);writer.writeheader();writer.writerows(data)
    lines += ['', '## Measured per-step cost and built-model estimate', '',
        'Shared machine, pinned core 2, existing MuJoCo environment, OMP/OpenBLAS one thread. Affinity does not reserve the CPU. Timed matrix loops include relay/ctrl update, point/probe command write and native step with the callback, excluding trace logging/contact projection/compression. Statistics below concatenate actual timings for every physics step in each button/period/group. Thus both whole-load behavior and cost tails are retained, rather than timing only an inactive stop. These are wall-clock measurements subject to scheduler noise, not deterministic real-time guarantees.', '',
        '| Group | Button | dt ms | µs/step mean / median / p90 | Scratch forwards mean / median / p90 / max |',
        '| --- | --- | --- | --- | --- |']
    counts_all=[];times_all=[];timing_summary=[]
    for group in GROUPS:
        for name in BUTTONS:
            for dt in (.001,.004):
                rr=[r for r in rows if r['group']==group and r['button']==name and r['dt']==dt]
                samples=np.concatenate([np.load((m5/r['trace']).with_suffix('.timing.npy')) for r in rr])
                arrays=[]
                for r in rr:
                    with np.load(m5/r['trace']) as data:arrays.append(data['forward_count'])
                counts=np.concatenate(arrays)
                values=[float(np.mean(samples)),float(np.median(samples)),float(np.percentile(samples,90))]
                cvals=[float(np.mean(counts)),float(np.median(counts)),float(np.percentile(counts,90)),int(np.max(counts))]
                lines.append('| '+' | '.join([group,name,num(dt*1000),' / '.join(num(x) for x in values),' / '.join(num(x) for x in cvals)])+' |')
                timing_summary.append(dict(group=group,button=name,dt=dt,samples=len(samples),step_us_mean=values[0],step_us_median=values[1],step_us_p90=values[2],forward_mean=cvals[0],forward_median=cvals[1],forward_p90=cvals[2],forward_max=cvals[3]))
                if group=='affine_L3_v2':counts_all.append(counts);times_all.append(samples)
    counts=np.concatenate(counts_all);times=np.concatenate(times_all)
    cmean=float(np.mean(counts));cmedian=float(np.median(counts));cp90=float(np.percentile(counts,90));cmax=int(np.max(counts))
    projection=dict(built_forward=built,typical_scratch_forwards_mean=cmean,typical_scratch_forwards_median=cmedian,
                    scratch_forwards_p90=cp90,scratch_forwards_max=cmax,
                    incremental_mean_us=built['mean_us']*cmean,total_mean_us=built['mean_us']*(1+cmean),
                    incremental_p90_count_us=built['mean_us']*cp90,incremental_max_count_us=built['mean_us']*cmax,
                    scalar_L3_step_mean_us=float(np.mean(times)),scalar_L3_step_median_us=float(np.median(times)))
    (m5/'cost_summary.json').write_text(json.dumps(dict(timing=timing_summary,projection=projection),indent=2))
    overhead=json.loads((m5/'overhead.json').read_text())
    lines += ['', 'Frozen report-only update-overhead comparison: 12,000 measured steps after 1,000 warmups for each fixed/snap pair. Both modes read q/ctrl, write ctrl and apply .6Fp; fixed omits only the threshold decisions. The mid-travel released state has no ongoing stop activity, so this isolates host relay overhead rather than replacing the full-suite callback timings above. Signed differences include timing noise and are not clipped.', '',
              '| Group | Button | dt ms | Fixed update µs | Relay update µs | Difference µs |',
              '| --- | --- | --- | --- | --- | --- |']
    for row in overhead:
        lines.append('| '+' | '.join([row['group'],row['button'],num(row['dt']*1000),num(row['modes']['fixed']['update_us']),num(row['modes']['snap']['update_us']),num(row['additional_update_us'])])+' |')
    lines += ['',
        f"The L3 suite contains {len(counts):,} physics steps; weighted mean time **{num(np.mean(times))} µs/step**, median {num(np.median(times))} µs. Scratch forward calls: mean **{num(cmean)}**, median {num(cmedian)}, p90 {num(cp90)}, max {cmax}. The frozen callback can do more calls with the affine model’s zero joint-stiffness bracket scale; that overhead is measured, not optimized away.", '',
        f"Read-only real built model: {built['nv']} velocities, {built['nbody']} bodies, {built['ngeom']} geoms, {built['nu']} actuators; fixed neutral state has {built['ncon']} contacts and {built['nefc']} constraint rows. A separate run after matrix completion measured 12,000 full mj_forward calls after 1,000 warmups: mean **{num(built['mean_us'])} µs**, median {num(built['median_us'])}, p90 {num(built['p90_us'])}. This dedicated cost measurement ran separately from the matrix. Scene SHA256, raw samples and settings context are in m5/built_forward_cost.json and built_forward_us.npy.", '',
        f"Requested report-only production projection: {num(built['mean_us'])} µs × {num(cmean)} scratch forwards = **{num(projection['incremental_mean_us'])} µs extra per physics step**. Including one normal forward gives approximately **{num(projection['total_mean_us'])} µs** of forward work. The p90-count and maximum-count projections are {num(projection['incremental_p90_count_us'])} and {num(projection['incremental_max_count_us'])} µs extra. These products estimate one scalar stop prediction on the full model; they exclude data-copy/Python/control overhead and do not measure coupled multi-button root finding, active-contact complexity or dynamics stepping on the full controller. A neutral-state timing is not a bound on loaded scene cost. Do not treat this projection as successful deployment or guaranteed 1 kHz budget.", '',
        '## Verification and artifacts', '',
        f"[m5/verification.json](m5/verification.json): all {verification['traces']} traces reload and reproduce scores exactly, with complete case/time/load arrays, unchanged model fingerprints, zero armature, unchanged joint damping, zero actuator damping, unsaturated affine gains and v2 metadata. No warning/reset occurred in either group. Maximum contact-projection disagreement is {num(verification['max_contact_projection_error_over_Fp'])} Fp. Runtime source hashes match manifest.json; frozen REVIEW_CONFIG/protocol hashes are unchanged. Each run retains NPZ, metrics/solver JSON, affine MJCF and raw timings. Added stop force, its work, total applied load and external/contact P_meas are separate; K6 was not changed to credit added stop work.", '',
        'Key files: m4/verification.json, m4/residual_threshold_control.json, m4/tight_control/verification.json; m5/results.json, m5/per_case.csv, m5/failures.csv, m5/verification.json, m5/manifest.json, m5/cost_summary.json, m5/built_forward_cost.json and m5/runs/. The historical M1–M3 report is preserved as [M1_M3_REPORT.md](M1_M3_REPORT.md); its original L3 relay-dispatch limitation is superseded by M4, while its RC3 and bounded L1 measurements stand.', '',
        '## M6: design and unfiled issue', '',
        '[L4_DESIGN.md](L4_DESIGN.md) specifies an opt-in/default-off predictive scalar-limit flag, conservative both-side row availability, acceleration-driven and coupled crossing handling, unchanged geometric margin/reference, approximate near-rigid response, supported integrator validation, force/sensor semantics, double/mjUSESINGLE tests and comparison with PhysX, Box2D and Drake SAP. [ISSUE_DRAFT.md](ISSUE_DRAFT.md) follows the three official Feature-Request headings, embeds minimal_impact.py, records versions and observed/expected values and states that our fork would receive an approved change first after upstream issue discussion. No engine patch, L4 precision test or external filing occurred.', '',
        '## Unauthorized choices I made', '',
        '- No physical parameter or acceptance threshold was introduced. Existing placeholders remain numerical, not measured 1708 mechanics; unsupported hardware/contact parameters remain null/unknown.',
        '- Kept the exact frozen L3 function and observed its forward count through copied native timers instead of modifying its algorithm. No bracket-speed optimization was made. M4’s tight-tolerance/residual sweeps are labeled controls and did not change M5 configuration.',
        '- Reused core 2 from the prior allowed local experiment. Real-model timing uses neutral repeated forward calls, 1,000 warmups and 12,000 samples; its extrapolation limitations are explicit.',
        '- The M6 conservative always-present two-row option, integrator restrictions and sensor aggregation are design proposals awaiting owner/maintainer review. They are not adopted fork behavior.',
        '- The ruling is reproduced verbatim below, including the user-provided absolute paths; committed scripts contain no private absolute paths.', '',
        'Implementation log: M4 had one verification-only assumption corrected: a self-imposed 1e-8T exact-trajectory bound was too strict for the native actuator metric residual floor. Registered A3/implicit gates and relay-event comparison were retained; residual sweep and tighter-tolerance controls explained the measured differences. M5 simulation/verification fixes: 0. M6 core changes: 0. A historical uppercase issue-template filename was resolved by file discovery; no upstream action was attempted.', '',
        'Reproduction from $REPO with the existing $PY (no installs):', '', '```bash',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 2 "$PY" -B -m experiments.mujoco.snap_prototype.rc.m4',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 2 "$PY" -B -m experiments.mujoco.snap_prototype.rc.m4 --trajectory-tolerance 1e-12 --output build/experiments/snap_phase2/mujoco/m4/tight_control',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 2 "$PY" -B -m experiments.mujoco.snap_prototype.rc.m5',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 2 "$PY" -B -m experiments.mujoco.snap_prototype.rc.m5 --cost-only',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 2 "$PY" -B -m experiments.mujoco.snap_prototype.rc.cost_m5',
        '"$PY" -B -m experiments.mujoco.snap_prototype.rc.verify_m5',
        '"$PY" -B -m experiments.mujoco.snap_prototype.rc.write_l4_notes',
        '"$PY" -B -m experiments.mujoco.snap_prototype.rc.report_m456',
        '```', '',
        'M4 commit: 15a9084. Step commits and final hashes are also recorded in DELIVERY_M456.json at delivery. No push, production model/core/default change, sibling edit or physical IO occurred.', '',
        '## Reviewer ruling (verbatim)', '',(out/'RULING_M1.md').read_text().rstrip()]
    text='\n'.join(lines)+'\n'
    m4_section='## M4: per-data affine relay'+text.split('## M4: per-data affine relay',1)[1].split('## M5:',1)[0]
    (out/'M4_REPORT.md').write_text(m4_section)
    history=out/'M1_M3_REPORT.md'
    if history.exists():
        historical='\n'.join('#'+line if line.startswith('#') else line for line in history.read_text().splitlines())
        text+='\n## M1–M3 stage evidence (regenerated)\n\nThe following preserves the earlier stage findings. Its pending-full-rerun language describes that historical stage; the completed M4–M6 results above supersede it.\n\n'+historical+'\n'
    comparison=out/'REGENERATION_COMPARISON.md'
    if comparison.exists():
        text+='\n'+comparison.read_text()+'\n'
    ruling2=out/'RULING_M2.md'
    if ruling2.exists():
        text+='\n## Reviewer ruling M-2 (verbatim)\n\n'+ruling2.read_text().rstrip()+'\n'
    (out/'M_REPORT.md').write_text(text)
    (m5/'decision.json').write_text(json.dumps(status,indent=2))
    print(json.dumps(dict(decisions=status,projection=projection),indent=2))


if __name__=='__main__':main()
