"""Execute SP-1 controls and registered sphere/point cases with frozen scorers."""
import argparse
from contextlib import ExitStack
from dataclasses import asdict, replace
import gc
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import sapien

from tests.acceptance import load_suite, run_case
from tests.acceptance import scoring
from tests.acceptance.robotwin import executor, probe
from tests.acceptance.robotwin.timestep_protocol import resample_suite
from experiments.common.snap_prototype import protocol
from experiments.robotwin.snap_prototype.rc.full_v2 import case_run
from experiments.robotwin.snap_prototype.v3.presser import FingertipModel, scalar_close, policy, configuration_readback
from experiments.robotwin.snap_prototype.rc4b.matrix import ExperimentModel
from experiments.robotwin.snap_prototype.v3.run import differences
from experiments.robotwin.snap_prototype.rc.run import Native
from .prepare import save, launch, pad_binding, frozen_plan_bytes
from itertools import product


class Recorder:
    def __init__(self,e):self.e=e;self.rows=[]
    def write(self,row):self.rows.append(row)
    def close(self):pass


class ObservedExecutor(executor.RobotwinPressExecutor):
    def __init__(self,cfm):self.cfm_mode=cfm;self.max_ratio=-float('inf');self.noncap={};self.contacts_by_shape={}
    def reset_case(self,suite,case):
        super().reset_case(suite,case)
        links=self.art.get_links()
        before={l.name:float(l.get_cfm_scale()) for l in links}
        if self.cfm_mode=='0':
            for l in links:l.set_cfm_scale(0.)
        after={l.name:float(l.get_cfm_scale()) for l in links}
        self.receipt=dict(cfm_before=before,cfm_after=after,iterations=[self.art.get_solver_position_iterations(),self.art.get_solver_velocity_iterations()],
            ball_iterations=[self.ball.get_solver_position_iterations(),self.ball.get_solver_velocity_iterations()],
            policy=asdict(self.gamepad.solver_policy),flag=bool(self.scene.physx_system.get_enable_external_forces_every_iteration()),launch=launch())
        self.joint=self.joints[case.plan['joint']]
        limits=self.joint.get_limits()[0]
        self.T=float(limits[1] if case.plan['sign']>0 else -limits[0])
        self.pressed=self.links[case.plan['link']];self.sample_index=0
        self.receipt['T']=self.T;self.receipt['joint_limits']=limits.tolist()
        self.receipt['cfm_matches']=all(scalar_close(v,0. if self.cfm_mode=='0' else .025) for v in after.values())
        if not (self.receipt['flag'] and self.receipt['cfm_matches'] and self.receipt['iterations']==list(policy(self.dt))):
            raise RuntimeError('critical P runtime readback failure')
    def sample(self):
        if getattr(self,'sphere_absent',False):
            positions=self.gamepad.joint_positions();contacts,internal=self.contacts()
            row=dict(probe=dict(pose=None,events=self.gamepad.physical_events()),
                signals=self.gamepad.gamepad_state().as_dict(),joints=positions,contacts=contacts,
                gamepad_internal_pairs=internal,
                joint_limit_excess={n:max(lo-positions[n],positions[n]-hi,0.) for n,(lo,hi) in self.case.joint_limits.items() if not lo<=positions[n]<=hi})
        else:row=super().sample()
        ratio=float(row['joints'][self.case.plan['joint']])*self.case.plan['sign']/self.T
        row['raw_q_over_T']=ratio
        if ratio>self.max_ratio:
            self.max_ratio=ratio
            self.max_state=dict(step=self.sample_index,time_s=(self.sample_index+1)*self.dt,
                raw_q_over_T=ratio,sphere_pose=row['probe']['pose'],
                cap_hulls=[v.tolist() for v in probe.cooked_vertices(self.pressed)],
                cap_pose=[float(x) for x in (*self.pressed.pose.p,*self.pressed.pose.q)])
        for c in self.scene.get_contacts():
            if self.ball not in c.bodies:continue
            i=0 if c.bodies[1] is self.ball else 1
            other=c.bodies[i]
            shapes=getattr(c,'shapes',None)
            shape_index=None
            if shapes is not None:
                candidates=other.get_collision_shapes()
                shape_index=next((j for j,s in enumerate(candidates) if s is shapes[i] or s==shapes[i]),None)
            key=other.entity.name+':'+str(shape_index)
            normal_force=sum(abs(float(np.asarray(p.impulse)@np.asarray(p.normal)))/self.dt for p in c.points)
            rec=self.contacts_by_shape.setdefault(key,dict(link=other.entity.name,shape_index=shape_index,
                shape_identity_available=shapes is not None,first_time_s=(self.sample_index+1)*self.dt,max_normal_force_n=0.,
                noncap=other is not self.pressed))
            rec['max_normal_force_n']=max(rec['max_normal_force_n'],normal_force)
            if rec['noncap']:self.noncap[key]=rec
        self.sample_index+=1
        return row


def case_path(item,dt,button,position,radius,cfm):
    return Path(item)/f'dt{round(dt*1000)}'/button/f'{position}_cfm{cfm}_r{round(radius*1000)}'


def production(a,button,position,dt,cfm='default',radius=.004,item='item1',point=False):
    suite=resample_suite(dt);original=suite.case(button)
    planroot=getattr(a,'plans_from',None) or a.output
    row=next(r for r in json.loads((planroot/'s1/plans.json').read_text()) if r['button']==button and r['position']==position and r['dt']==dt)
    if row['status']!='planned':
        return dict(item=item,button=button,position=position,dt=dt,cfm=cfm,radius_m=radius,status='position off cap',passed=None)
    plan=dict(row['plan'])
    if position=='centre':
        raw=(planroot/'s1/frozen_plans'/f'dt{round(dt*1000)}_{button}.json').read_bytes()
        if raw!=frozen_plan_bytes(button) or json.loads(raw)!=original.plan:raise RuntimeError('critical S2 center bytes differ')
        plan=json.loads(raw)
    if radius!=.004 and not point:
        plan['start_m']=(np.asarray(plan['point_m'])-np.asarray(plan['direction'])*(radius+suite.settings['approach_clearance_m'])).tolist()
    case=replace(original,plan=plan)
    suite=replace(suite,settings={**suite.settings,'radius_m':radius})
    e=ObservedExecutor(cfm);sink=Recorder(e)
    if point:
        result=point_case(e,suite,case,sink)
    else:
        result=run_case(e,suite,case,sink)
    rows=sink.rows
    result.update(item=item,button=button,position=position,dt=dt,cfm=cfm,radius_m=None if point else radius,status='completed',
        passed=bool(result['physics_passed'] and (result.get('termination') or {}).get('reason')!='blocked'), max_raw_q_over_T=e.max_ratio,readback=e.receipt,
        other_channel_max_abs={n:max(abs(r['signals'][n]) for r in rows) for n in rows[0]['signals'] if n!=plan['channel']},
        noncap_contacts=list(e.noncap.values()),all_sphere_contact_shapes=list(e.contacts_by_shape.values()),
        max_press_state=e.max_state,plan=plan,launch=launch())
    result['fallback_trigger']=(not result['signal_passed'] or bool(result['misfires']) or (result.get('termination') or {}).get('reason')=='blocked') if not point else False
    stem=case_path(item,dt,button,position,radius,cfm)
    keys=list(rows[0]['signals']);dest=a.output/stem
    dest.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(str(dest)+'.npz',t=np.array([(r['step']+1)*dt for r in rows]),
        q_over_T=np.array([r['raw_q_over_T'] for r in rows]),
        signals=np.array([[r['signals'][k] for k in keys] for r in rows]),
        sphere_pose=np.empty((0,7)) if point else np.array([r['probe']['pose'] for r in rows]),
        force=np.array([r['probe']['force_n'] for r in rows]),
        phase=np.array([r['probe']['phase'] for r in rows]),
        target=np.array([r['probe'].get('target_m',[0,0,0]) for r in rows]))
    result.update(raw_trace=str(stem)+'.npz',signal_columns=keys)
    save(Path(str(dest)+'.json'),result)
    e.scene.clear();del e,sink,rows;gc.collect()
    return result


def point_case(e,suite,case,sink):
    # The dynamic ball is created by the unchanged reset for identical pad setup,
    # then removed before any step: item 3 has no contact presser.
    e.reset_case(suite,case)
    e.scene.remove_entity(e.ball.entity)
    e.sphere_absent=True
    direction=np.asarray(case.plan['direction']);point=np.asarray(case.plan['point_m'])
    crossing=None;release=None;above=False;rows=[]
    th=scoring.threshold(case.plan['channel'],suite.criteria)
    for step in range(round(7./e.dt)):
        t=step*e.dt
        f=16*t/3 if t<3 else 16. if t<3.5 else 16*(6.5-t)/3 if t<6.5 else 0.
        phase='ramp_up' if t<3 else 'hold' if t<3.5 else 'ramp_down' if t<6.5 else 'observe'
        e.pressed.add_force_at_point(direction*f,point)
        e.step(e.dt);r=e.sample();value=scoring.target_value(case.plan,r['signals'],r['probe']['events'])
        if crossing is None and value>=th:crossing=dict(force_n=f,time_s=(step+1)*e.dt,signal=value,step=step);above=True
        if above and release is None and value<th:release=dict(force_n=f,time_s=(step+1)*e.dt,signal=value,step=step)
        r['step']=step;r['probe'].update(phase=phase,phase_age_s=t-(3. if phase=='hold' else 6.5 if phase=='observe' else 0.),
            force_n=(direction*f).tolist(),termination=None)
        rows.append(r);sink.write(r)
    result=scoring.score_case(suite,case,rows)
    result.update(crossing=crossing,release=release,press_stop_reason='profile_complete',sphere_absent=True,
                  application_point_frame='world; registered initial contact point remains fixed',
                  force_profile_sampling='left endpoint t=step*dt; post-step signal; 7 s total')
    return result


def reference_v3(a):
    root=Path(json.loads((a.base/'reference/input_receipt.json').read_text())['node_mirror'])/'build/experiments/snap_phase3/v3/revision1/v3'
    return root,{(r['button'],r['dt'],r['case_id']):r for r in json.loads((root/'index.json').read_text())}


def scene_s(a,button,dt,case,cfm='default',radius=None,item='sceneS'):
    adapter=Native(a.library);held={}
    def factory(btn,clock,candidate,args,native):
        m=FingertipModel(btn,clock,'baseline',args.urdf,native)
        original_create=m.create_probe
        def create(r):
            original_create(r if radius is None else radius)
            before={'button':float(m.link.get_cfm_scale()),'presser':float(m.finger.link.get_cfm_scale())}
            if cfm=='0':
                m.link.set_cfm_scale(0.);m.finger.link.set_cfm_scale(0.)
            after={'button':float(m.link.get_cfm_scale()),'presser':float(m.finger.link.get_cfm_scale())}
            m.sp_cfm=dict(before=before,after=after)
            m.sp_max_ratio=-float('inf');m.sp_max_state=None
            previous_step=m.scene.step
            def observed_step():
                result=previous_step()
                ratio=float(m.art.get_qpos()[0])/m.btn.T
                if ratio>m.sp_max_ratio:
                    m.sp_max_ratio=ratio
                    cap=[]
                    for shape in m.link.get_collision_shapes():
                        transform=(m.link.pose*shape.local_pose).to_transformation_matrix()
                        vertices=np.array(list(product((-1.,1.),repeat=3)))*np.asarray(shape.half_size)
                        cap.append((vertices@transform[:3,:3].T+transform[:3,3]).tolist())
                    m.sp_max_state=dict(step=len(m.finger_samples)-1,time_s=len(m.finger_samples)*m.dt,
                        raw_q_over_T=ratio,sphere_pose=[float(x) for x in (*m.finger.link.pose.p,*m.finger.link.pose.q)],cap_hulls=cap)
                return result
            m.scene.step=observed_step
            if not all(scalar_close(x,0. if cfm=='0' else .025) for x in after.values()):raise RuntimeError('critical S CFM readback failure')
        m.create_probe=create
        original_metadata=m.metadata
        def metadata():
            if cfm=='default':
                result=original_metadata()
            else:
                result=ExperimentModel.metadata(m)
                readback=configuration_readback(m,m.finger)
                unexpected=set(readback['failures'])-{'default_gamepad_cfm','default_presser_cfm'}
                if unexpected:raise RuntimeError('critical non-CFM fixture readback: '+str(unexpected))
                result['configuration_readback']=readback
                result['configuration_readback']['expected_cfm0_failures']=readback['failures']
                result['configuration_readback']['SP_cfm0_gate_passed']=not unexpected and all(scalar_close(x,0.) for x in m.sp_cfm['after'].values())
            result['sphere_press_cfm_readback']=m.sp_cfm
            return result
        m.metadata=metadata;held['model']=m
        return m
    runargs=SimpleNamespace(urdf=a.urdf,output=a.output/item)
    with ExitStack() as stack:
        cls=sapien.physx.PhysxArticulationLinkComponent
        for suffix in ('position','velocity'):
            name=f'get_solver_{suffix}_iterations'
            def getter(link,method=name):return getattr(link.articulation,method)()
            stack.enter_context(patch.object(cls,name,getter,create=True))
        row=case_run(runargs,adapter,'baseline',button,dt,case,model_factory=factory)
    m=held.pop('model');trace=np.load(runargs.output/row['raw_trace'])
    inside=trace['probe_s']>=m.btn.T-1e-12*m.btn.T
    row.update(max_press_state=m.sp_max_state,item=item,cfm=cfm,radius_m=m.finger.radius,position='fixture',status='completed',passed=row['metrics']['pass'],
        max_raw_q_over_T=float(np.max(trace['q'])/m.btn.T),
        max_q_over_T_under_command_T=float(np.max(trace['q'][inside])/m.btn.T) if inside.any() else None,
        min_q_over_T=float(np.min(trace['q'])/m.btn.T),launch=launch())
    row['raw_trace']=str(Path(item)/row['raw_trace'])
    row['fallback_trigger']=not row['passed']
    save((a.output/row['raw_trace']).with_suffix('.json'),row)
    del m,trace;gc.collect()
    return row


def controls(a):
    refs={(r['dt_ms']/1000,r['button']):r['quantities'] for r in json.loads((a.base/'historical_v4_t4.json').read_text())}
    names=json.loads(Path('experiments/common/snap_prototype/sphere_press_v1.json').read_text())['buttons']
    rows=[];checks=[];exception={}
    try:
        with pad_binding(a.resources,exception):
            for dt in (.001,.004):
                for name in names:
                    row=production(a,name,'centre',dt,item='item1');rows.append(row)
                    old=refs[dt,name]
                    diff=differences({k:row[k] for k in ('target_min','target_max','signal_passed','misfires')},
                                     {k:old[k] for k in ('target_min','target_max','signal_passed','misfires')})
                    if row['misfires']!=old['misfires'] or row['signal_passed']!=old['signal_passed']:
                        diff.append(dict(path='exact_signal_passed_or_misfires',old=[old['signal_passed'],old['misfires']],new=[row['signal_passed'],row['misfires']]))
                    checks.append(dict(scene='P',button=name,dt=dt,pass_gate=not diff,differences=diff))
                    save(a.output/'s2/production_index.json',rows);save(a.output/'s2/comparisons.json',checks)
                    print('S2 P',dt,name,row['target_min'],'match',not diff,flush=True)
                    if diff:raise RuntimeError('S2 critical production reproduction failure')
    finally:save(a.output/'s2/native_cone_allowlist_exception.json',exception)
    root,refs=reference_v3(a);srows=[]
    for name,dt,case in [('A',.001,'C5r@r4'),('Guide',.004,'C5t@r7')]:
        row=scene_s(a,name,dt,case,item='s2/sceneS_default');srows.append(row)
        old=refs[name,dt,case];diff=differences(row['metrics'],old['metrics'])
        old_trace=np.load(root/old['raw_trace']);new_trace=np.load(a.output/row['raw_trace'])
        for key in old_trace.files:
            if not np.allclose(new_trace[key],old_trace[key],rtol=1e-9,atol=1e-12,equal_nan=True):
                diff.append(dict(path='raw_trace.'+key,reason='array differs'))
        checks.append(dict(scene='S',button=name,dt=dt,case=case,pass_gate=not diff,differences=diff))
        save(a.output/'s2/sceneS_index.json',srows);save(a.output/'s2/comparisons.json',checks)
        print('S2 S',dt,name,case,'match',not diff,flush=True)
        if diff:raise RuntimeError('S2 critical fixture reproduction failure')
    save(a.output/'s2/summary.json',dict(pass_gate=True,P_cases=30,S_cases=2,launch=launch()))


def matrix(a):
    if not json.loads((a.output/'s2/summary.json').read_text())['pass_gate']:
        raise RuntimeError('S2 must pass before matrix')
    spec=json.loads(Path('experiments/common/snap_prototype/sphere_press_v1.json').read_text())
    names=spec['buttons'];index=a.output/'matrix_index.json'
    rows=json.loads(index.read_text()) if index.exists() else json.loads((a.output/'s2/production_index.json').read_text())
    done={r['raw_trace']:r for r in rows if r.get('raw_trace')}
    receipt={}
    def record(row):
        rows.append(row);done[row['raw_trace']]=row;save(a.output/'matrix_index.json',rows)
        print('S3',row['item'],row['dt'],row['button'],row['position'],row.get('radius_m'),
            row.get('passed'),row.get('target_min'),row.get('max_raw_q_over_T'),flush=True)
    def smaller(original):
        if not original.get('fallback_trigger') or 'fallback_of' in original or original['item'] not in ('item1','item2P'):return
        for radius in (.002,.001):
            key=str(case_path(original['item'],original['dt'],original['button'],original['position'],radius,original['cfm']))+'.npz'
            row=done.get(key)
            if row is None:
                row=production(a,original['button'],original['position'],original['dt'],original['cfm'],radius,original['item'])
                row['fallback_of']=original['raw_trace'];record(row)
                save((a.output/row['raw_trace']).with_suffix('.json'),row)
            if not row['fallback_trigger']:break
    try:
        with pad_binding(a.resources,receipt):
            for row in list(rows):smaller(row)
            for item,cfm in [('item1','default'),('item2P','0')]:
                for dt in (.001,.004):
                    for name in names:
                        for position in ('centre','plus_u1','minus_u1','plus_u2','minus_u2'):
                            if item=='item1' and position=='centre':continue
                            key=str(case_path(item,dt,name,position,.004,cfm))+'.npz'
                            row=done.get(key)
                            if row is None:
                                row=production(a,name,position,dt,cfm,item=item);record(row)
                            smaller(row)
            for dt in (.001,.004):
                for name in names:
                    for position in ('centre','plus_u1','minus_u1','plus_u2','minus_u2'):
                        key=str(case_path('item3',dt,name,position,.004,'default'))+'.npz'
                        if key not in done:record(production(a,name,position,dt,item='item3',point=True))
    finally:save(a.output/'matrix_native_cone_allowlist_exception.json',receipt)
    for dt in (.001,.004):
        for name in protocol.BUTTONS:
            for case in protocol.PROBE_CASES:
                key=str(Path('sceneS')/'baseline'/f'dt{round(dt*1000)}'/name/case)+'.npz'
                row=done.get(key)
                if row is None:
                    row=scene_s(a,name,dt,case,'0');record(row)
                if row['fallback_trigger']:
                    for radius in (.002,.001):
                        key=str(Path(f'fallbackS/r{round(radius*1000)}')/'baseline'/f'dt{round(dt*1000)}'/name/case)+'.npz'
                        diagnostic=done.get(key)
                        if diagnostic is None:
                            diagnostic=scene_s(a,name,dt,case,'0',radius,item=f'fallbackS/r{round(radius*1000)}')
                            diagnostic['fallback_of']=row['raw_trace'];record(diagnostic)
                            save((a.output/diagnostic['raw_trace']).with_suffix('.json'),diagnostic)
                        if not diagnostic['fallback_trigger']:break
    save(a.output/'matrix_summary.json',dict(completed=True,cases=len(rows),primary_cases=sum('fallback_of' not in r for r in rows),
        failures=sum(r.get('passed') is False and 'fallback_of' not in r for r in rows),launch=launch()))


def main():
    p=argparse.ArgumentParser();p.add_argument('--stage',choices=('controls','matrix','one'),required=True)
    for name in ('resources','urdf','library','output','base'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--plans-from',type=Path)
    p.add_argument('--item',choices=('item1','item2P','item3','sceneS'))
    p.add_argument('--button');p.add_argument('--position',default='centre');p.add_argument('--dt',type=float,default=.001)
    p.add_argument('--cfm',choices=('default','0'),default='default');p.add_argument('--radius',type=float,default=.004)
    p.add_argument('--case',default='C5r@r4')
    a=p.parse_args()
    save(a.output/(a.stage+'_launch.json'),launch())
    save(a.output/(a.stage+'_sources.json'),{str(f):hashlib.sha256(f.read_bytes()).hexdigest() for top in ('src','tests/acceptance','experiments/common/snap_prototype','experiments/robotwin/snap_prototype') for f in Path(top).rglob('*') if f.is_file() and f.suffix in ('.py','.json','.cpp','.md')})
    try:
        if a.stage=='controls':controls(a)
        elif a.stage=='matrix':matrix(a)
        else:
            receipt={}
            with pad_binding(a.resources,receipt):
                if a.item=='sceneS':scene_s(a,a.button,a.dt,a.case,a.cfm,a.radius)
                else:production(a,a.button,a.position,a.dt,a.cfm,a.radius,a.item,point=a.item=='item3')
            save(a.output/'one_allowlist.json',receipt)
    except Exception as exc:
        save(a.output/(a.stage+'_stop.json'),dict(type=type(exc).__name__,message=str(exc),launch=launch()))
        raise


if __name__=='__main__':main()
