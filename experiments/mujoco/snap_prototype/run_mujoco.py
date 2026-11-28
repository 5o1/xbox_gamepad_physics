"""Native passive-spring relay prototype, fixed registered physics and policy.

Run only after run_reference has accepted h. This standalone prototype does not
call production loaders or change their timestep bounds/defaults.
"""
from __future__ import annotations
import argparse
import csv
import json
import os
from pathlib import Path
import platform
from importlib.metadata import version as distribution_version
import sys
import time
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
if __package__ in (None,''):
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from experiments.common.snap_prototype.protocol import (BUTTONS,CASES,PROBE_CASES,button,branch_linear,Relay,load_profile,probe_profile,resource_root)
from experiments.common.snap_prototype.metrics import evaluate
from experiments.common.snap_prototype.reference import save_trace

ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'build/experiments/snap_prototype/mujoco'
SOURCE='https://github.com/5o1/mujoco/blob/ac1bfe32700667d98b0eea412900beef5d98cbc2/src/engine/'


def model_xml(btn,dt,radius=None,integrator='discrete'):
    built=ET.parse(resource_root()/'mujoco/full_controls/scene_fixed.xml').getroot()
    original=built.find(f".//joint[@name='{btn.joint}']")
    # These four joints inherit native default scalar limit response; do not
    # substitute the unrelated click or circular-tendon policy.
    limit=' '.join(f'{key}="{original.get(key)}"' for key in ('solreflimit','solimplimit','margin') if original.get(key) is not None)
    option=built.find('option');flags=option.find('flag')
    opts={key:option.get(key) for key in ('solver','iterations','tolerance')}
    option_text=' '.join(f'{k}="{v}"' for k,v in opts.items())
    flagtext=' '.join(f'{key}="{flags.get(key)}"' for key in ('refsafe','diagexact'))
    I=np.array(btn.inertia_com)
    full=' '.join(map(str,(I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2])))
    com=' '.join(map(str,btn.com))
    k,s=branch_linear(btn,0)
    kind='slide' if btn.kind=='prismatic' else 'hinge'
    axis='0 0 -1' if kind=='slide' else '-1 0 0'
    cap_pos='0 0 -0.0005' if kind=='slide' else '0 0.01 -0.0005'
    # A primitive cap centered at the specified load point, 12 x 6 x 1 mm.
    contact='solref="0.002 1" solmix="1000000"' if radius else 'contype="0" conaffinity="0"'
    sphere='' if radius is None else f'<body name="probe" mocap="true" pos="0 {0 if kind=="slide" else .01} {radius+.0001}"><geom name="sphere" type="sphere" size="{radius}"/></body>'
    return f'''<mujoco model="snap_{btn.name}">
    <compiler angle="radian"/>
    <option timestep="{dt}" integrator="{integrator}" gravity="0 0 0" {option_text}><flag {flagtext}/></option>
    <worldbody><body name="fixed_base"><body name="cap_body">
      <inertial pos="{com}" mass="{btn.mass_kg}" fullinertia="{full}"/>
      <joint name="press" type="{kind}" axis="{axis}" limited="true" range="0 {btn.T}" damping="{btn.damping}" armature="0" stiffness="{k}" springref="{s}" {limit}/>
      <geom name="cap" type="box" pos="{cap_pos}" size="0.006 0.003 0.0005" {contact}/>
    </body></body>{sphere}</worldbody></mujoco>'''


def build(btn,dt,radius=None,integrator='discrete',group='MuJoCo_main',dpad_margin_rad=None):
    xml=model_xml(btn,dt,radius,integrator)
    if group=='click_limit':
        from experiments.mujoco.snap_prototype.click_limit import apply
        xml=apply(xml,btn,dpad_margin_rad)
    elif group!='MuJoCo_main':
        raise ValueError(group)
    m=mj.MjModel.from_xml_string(xml);d=mj.MjData(m)
    mj.mj_forward(m,d)
    if not np.isclose(d.M[0],btn.inertia,rtol=2e-12,atol=1e-16):
        raise RuntimeError(f'Implementation bug: inertia readback {d.M[0]} != {btn.inertia}')
    settings=dict(solver=int(m.opt.solver),iterations=int(m.opt.iterations),tolerance=float(m.opt.tolerance),
                  integrator=int(m.opt.integrator),timestep=float(m.opt.timestep),disableflags=int(m.opt.disableflags),enableflags=int(m.opt.enableflags),
                  solreflimit=m.jnt_solref[0].tolist(),solimplimit=m.jnt_solimp[0].tolist(),margin=float(m.jnt_margin[0]),
                  damping=float(m.dof_damping[0]),armature=float(m.dof_armature[0]),inertia=float(d.M[0]),gravity=m.opt.gravity.tolist())
    if radius:
        settings['contact']={k:getattr(m,'geom_'+k).tolist() for k in ('solref','solimp','solmix','friction','condim','priority','margin','gap')}
        settings['contact_note']='Cap solref .002/1, solmix 1e6 is the project trial contact response; probe retains native defaults. No fitting. Primitive cap 12x6x1 mm, top center at load point. Dpad uses -X hinge and neutral tangent motion, not exact arc following.'
    return m,d,xml,settings


def set_branch(m,branches,z):
    k,s=branches[z]
    m.jnt_stiffness[0]=k
    m.qpos_spring[int(m.jnt_qposadr[0])]=s


def verify_runtime():
    b=button('A');m,d,_,_=build(b,.001)
    # Away from limits, compare the first step after each runtime write with
    # the analytic backward-Euler scalar formula. No mj_forward after writes.
    rows=[]
    for z in (0,1,0,1):
        mj.mj_resetData(m,d);d.qpos[0]=.4*b.T;d.qvel[0]=0
        k,s=branch_linear(b,z);set_branch(m,[branch_linear(b,0),branch_linear(b,1)],z)
        P=k*(d.qpos[0]-s)+.01*b.Fp;d.qfrc_applied[0]=P
        q0=float(d.qpos[0]);expected_v=m.opt.timestep*(P-k*(q0-s))/(b.inertia+m.opt.timestep*b.damping+m.opt.timestep**2*k)
        mj.mj_step(m,d)
        err=abs(d.qvel[0]-expected_v)
        rows.append(dict(z=z,k=k,q_star=s,expected_v=expected_v,actual_v=float(d.qvel[0]),absolute_error=err,**{'pass':bool(err<1e-11)}))
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'runtime_write_check.json').write_text(json.dumps(rows,indent=2))
    return all(r['pass'] for r in rows)


def expressibility():
    rows=[]
    for name in BUTTONS:
        b=button(name);branches=[branch_linear(b,z) for z in (0,1)]
        for dt in (.001,.004):
            for z,load in ((0,.6),(1,.55)):
                m,d,xml,settings=build(b,dt);d.qpos[0]=b.T if z else 0
                r=Relay(b,z);n=round(2/dt)
                q=np.zeros(n);v=np.zeros(n);states=np.zeros(n);P=np.full(n,load*b.Fp)
                for i in range(n):
                    state=r.update(float(d.qpos[0]));set_branch(m,branches,state);d.qfrc_applied[0]=P[i];mj.mj_step(m,d)
                    q[i]=d.qpos[0];v[i]=d.qvel[0];states[i]=state
                k,s=branches[z];target=s+load*b.Fp/k;error=abs(q[-1]-target)/b.T
                path=OUT/'expressibility'/f'{name}_{dt}_{z}.npz'
                meta=dict(backend='mujoco',group='expressibility',button=name,case_id='constant',dt=dt,q0=b.T if z else 0,v0=0,z0=z,solver_settings=settings)
                save_trace(path,dict(t=np.arange(n)*dt,P_cmd=P,P_meas=P,q=q,v=v,z=states),meta)
                rows.append(dict(button=name,dt=dt,z=z,P_over_Fp=load,target=target,q_final=float(q[-1]),error_over_T=error,final_state=int(states[-1]),trace=str(path.relative_to(ROOT)),**{'pass':bool(error<=.01 and states[-1]==z)}))
    (OUT/'expressibility.json').write_text(json.dumps(rows,indent=2))
    return all(r['pass'] for r in rows)


def contact_load(m,d,cap_id):
    force=np.zeros(6);generalized=np.zeros(m.nv)
    body=int(m.geom_bodyid[cap_id])
    for i in range(d.ncon):
        con=d.contact[i]
        if cap_id not in con.geom:continue
        mj.mj_contactForce(m,d,i,force)
        sign=1 if con.geom[1]==cap_id else -1
        frame=con.frame.reshape(3,3)
        f=sign*frame.T@force[:3];torque=sign*frame.T@force[3:]
        mj.mj_applyFT(m,d,f,torque,con.pos,body,generalized)
    return float(generalized[0])


def run_case(b,case,dt,integrator='discrete',group='MuJoCo_main',dpad_margin_rad=None):
    probe=case.startswith('C5');p=probe_profile(case,b,dt) if probe else load_profile(case,b,dt)
    m,d,xml,settings=build(b,dt,p.radius_m if probe else None,integrator,group,dpad_margin_rad)
    n=len(p.t);P=np.zeros(n) if probe else p.P
    tr=dict(t=p.t,P_cmd=P,P_meas=np.empty(n),q=np.empty(n),v=np.empty(n),z=np.empty(n,dtype=np.int8),drive_force=np.empty(n),limit_impulse=np.zeros(n))
    if probe:
        tr['probe_s']=p.s
        tr['engine_contact_load']=np.zeros(n)
    r=Relay(b);branches=[branch_linear(b,z) for z in (0,1)]
    cap=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'cap')
    for i in range(n):
        z=r.update(float(d.qpos[0]));set_branch(m,branches,z)
        d.qfrc_applied[0]=P[i]
        if probe:d.mocap_pos[0,2]=p.radius_m-(b.lever_m or 1.)*p.s[i]
        mj.mj_step(m,d)
        tr['q'][i]=d.qpos[0];tr['v'][i]=d.qvel[0];tr['z'][i]=z
        tr['P_meas'][i]=contact_load(m,d,cap) if probe else d.qfrc_applied[0]
        tr['drive_force'][i]=-d.qfrc_spring[0]
        if d.nefc:
            rows=np.where(d.efc_type[:d.nefc]==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT),d.efc_force[:d.nefc],0.)
            qforce=np.zeros(m.nv);mj.mj_mulJacTVec(m,d,qforce,rows)
            tr['limit_impulse'][i]=abs(qforce[0])*dt
            if probe:
                contact_rows=np.where(d.efc_type[:d.nefc]>=int(mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS),d.efc_force[:d.nefc],0.)
                contact_force=np.zeros(m.nv);mj.mj_mulJacTVec(m,d,contact_force,contact_rows)
                tr['engine_contact_load'][i]=contact_force[0]
    projection_error=float(np.max(np.abs(tr['P_meas']-tr['engine_contact_load']))) if probe else None
    if probe and projection_error>1e-8*b.Fp:
        raise RuntimeError(f'Contact projection implementation bug: {projection_error/b.Fp} Fp')
    meta=dict(contact_projection_max_error=projection_error,backend='mujoco',group=group,version=mj.__version__,distribution_version=distribution_version('mujoco'),python=platform.python_version(),dt=dt,button=b.name,case_id=case,q0=0.,v0=0.,z0=0,solver_settings=settings,
              load_application='mocap sphere contact, mj_contactForce transformed to world then mj_applyFT for exact generalized load' if probe else 'qfrc_applied[0], exact generalized equivalent; read back after mj_step',
              solver_source='built mujoco/full_controls/scene_fixed.xml option/flags and target joint attributes; no click/tendon response substitution',
              source_evidence=dict(passive=SOURCE+'engine_passive.c#L679-L685',metric=SOURCE+'engine_metric.c#L2055-L2117',position_stage=SOURCE+'engine_forward.c#L172-L175',step=SOURCE+'engine_forward.c#L2022-L2058'),
              binary_source_correspondence='Pinned source is the release commit cited by the prior reports; binary-source reproducible build identity is not independently attested.',warnings=[dict(number=int(w.number),lastinfo=int(w.lastinfo)) for w in d.warning])
    if group=='click_limit':
        from experiments.mujoco.snap_prototype.click_limit import metadata
        meta['diagnostic']=metadata(b,settings)
        meta['solver_source']='Ruling A-1: CLICK_LIMIT_RESPONSE and builder.py:198-205 native joint-limit attributes; hinge margin converted from 10 nm at registered 0.01 m lever'
        settings['range']=m.jnt_range[0].tolist()
        settings['joint_reference']=float(m.qpos0[0])
    output=OUT if group=='MuJoCo_main' else OUT/group
    path=output/integrator/f'dt{dt:g}'/b.name/f'{case}.npz';save_trace(path,tr,meta)
    path.with_suffix('.xml').write_text(xml)
    row=dict(button=b.name,dt=dt,case_id=case,integrator=integrator,trace=str(path.relative_to(ROOT)),metrics=evaluate(tr,b,case,dt,meta))
    if group!='MuJoCo_main':row['group']=group
    return row


def overhead(steps=20000):
    if len(os.sched_getaffinity(0))!=1:
        raise RuntimeError('Overhead must be run with taskset pinned to one core')
    rows=[]
    for name in BUTTONS:
        b=button(name)
        for dt in (.001,.004):
            samples={};total={}
            for mode in ('fixed','snap'):
                m,d,_,_=build(b,dt);r=Relay(b);branches=[branch_linear(b,z) for z in (0,1)]
                times=np.empty(steps);whole=np.empty(steps)
                for i in range(steps+1000):
                    begin=time.perf_counter_ns();q=float(d.qpos[0])
                    if mode=='snap':set_branch(m,branches,r.update(q))
                    d.qfrc_applied[0]=.6*b.Fp
                    updated=time.perf_counter_ns();mj.mj_step(m,d);end=time.perf_counter_ns()
                    if i>=1000:times[i-1000]=(updated-begin)/1000;whole[i-1000]=(end-begin)/1000
                samples[mode]=float(np.median(times));total[mode]=float(np.median(whole))
            rows.append(dict(button=name,dt=dt,steps=steps,core=next(iter(os.sched_getaffinity(0))),update_us=samples,loop_us=total,increment_us=samples['snap']-samples['fixed']))
    (OUT/'overhead.json').write_text(json.dumps(rows,indent=2));return rows


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--overhead',action='store_true')
    ap.add_argument('--group',choices=('MuJoCo_main','click_limit'),default='MuJoCo_main')
    ap.add_argument('--dpad-margin-rad',type=float)
    args=ap.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    if args.overhead:
        if args.group!='MuJoCo_main':raise ValueError('Diagnostic overhead not requested')
        overhead();return 0
    gate=json.loads((ROOT/'build/experiments/snap_prototype/reference/convergence_summary.json').read_text())
    if gate['accepted_h'] is None:raise RuntimeError('Critical reference gate failed; stop')
    if args.group=='MuJoCo_main':
        if not verify_runtime():print('CRITICAL: runtime branch writes do not match same-step implicit formula');return 2
        if not expressibility():print('CRITICAL: two-branch expressibility failed');return 2
    elif args.dpad_margin_rad is None:
        raise ValueError('Set --dpad-margin-rad after resolving the reviewer hinge-unit question')
    output=OUT if args.group=='MuJoCo_main' else OUT/args.group
    output.mkdir(parents=True,exist_ok=True)
    rows=[]
    # Every point-force run is evaluated before any probes are started.
    for suite in (CASES,PROBE_CASES):
        for name in BUTTONS:
            for dt in (.001,.004):
                for case in suite:
                    row=run_case(button(name),case,dt,group=args.group,dpad_margin_rad=args.dpad_margin_rad);rows.append(row)
                    (output/'metrics.json').write_text(json.dumps(rows,indent=2))
                print(name,dt,'point' if suite==CASES else 'probe','done',flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())
