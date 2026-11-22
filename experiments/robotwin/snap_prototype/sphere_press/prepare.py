"""Registered sphere-press S0/S1 execution; no model or protocol edits."""
import argparse
from contextlib import contextmanager
from dataclasses import asdict, replace
import gc
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import time
from unittest.mock import patch

import numpy as np
import sapien

from experiments.common.snap_prototype import protocol
from experiments.robotwin.snap_prototype.rc.pad_suite import L2_VERSION, L2_CONE_JUSTIFICATION
from experiments.robotwin.snap_prototype.rc.run import Native
from experiments.robotwin.snap_prototype.v3.presser import FingertipModel, scalar_close, configuration_readback, policy
from tests.acceptance import load_suite
from tests.acceptance.robotwin import executor, probe, run_suite
from xbox_gamepad_physics.robotwin import physical


def save(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')


def launch():
    return dict(time_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
                loadavg=list(os.getloadavg()), CUDA_VISIBLE_DEVICES=os.environ.get('CUDA_VISIBLE_DEVICES'),
                DISPLAY=os.environ.get('DISPLAY'))


def scene(*, timestep, **kwargs):
    sapien.physx.set_scene_config(cpu_workers=0, enable_tgs=True,
        enable_external_forces_every_iteration=True)
    return run_suite.cpu_scene(timestep=timestep, **kwargs)


@contextmanager
def pad_binding(resources, receipt):
    before = physical.NATIVE_D6_COMPATIBLE_VERSIONS
    after = before if L2_VERSION in before else (*before, L2_VERSION)
    receipt.update(before=list(before), after=list(after), justification=L2_CONE_JUSTIFICATION,
                   installed_sapien=importlib.metadata.version('sapien'))
    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(resources.resolve())
    os.environ['XGP_ACCEPTANCE_PUBLIC_RESOURCES'] = '1'
    try:
        with patch('xbox_gamepad_physics.resources.resource_root', return_value=resources.resolve()), \
             patch.object(physical, 'NATIVE_D6_COMPATIBLE_VERSIONS', after), \
             patch.object(executor, 'create_scene', scene):
            yield
    finally:
        receipt['restored'] = list(physical.NATIVE_D6_COMPATIBLE_VERSIONS)
        receipt['restored_to_before'] = physical.NATIVE_D6_COMPATIBLE_VERSIONS == before


def cfm_zero_restore(links):
    before = {l.name:float(l.get_cfm_scale()) for l in links}
    for l in links:
        l.set_cfm_scale(0.)
    zero = {l.name:float(l.get_cfm_scale()) for l in links}
    for l in links:
        l.set_cfm_scale(before[l.name])
    restored = {l.name:float(l.get_cfm_scale()) for l in links}
    return dict(default=before, zero=zero, restored=restored,
                pass_gate=all(scalar_close(v,.025) for v in before.values()) and
                all(scalar_close(v,0.) for v in zero.values()) and before == restored)


def inputs(a):
    ref = json.loads((a.output/'reference/input_receipt.json').read_text())
    entries = [('urdf', ref['urdf'], ref['urdf_sha256']),
               ('native_adapter', ref['native_library'], ref['native_library_sha256'])]
    v4 = json.loads((a.output/'reference/revision1/v4_inputs.json').read_text())
    entries += [('S7/'+str(i), r['current'], r['expected']) for i,r in enumerate(v4['checks'])]
    entries.append(('S7_manifest', str(a.resources/'robotwin/full_controls/manifest.json'), v4['expected_manifest_sha256']))
    rows = [dict(name=n,path=p,expected=h,actual=hashlib.sha256(Path(p).read_bytes()).hexdigest()) for n,p,h in entries]
    result = dict(files=rows, pass_gate=all(r['actual']==r['expected'] for r in rows),
                  wheel=importlib.metadata.version('sapien'), package_version=importlib.metadata.version('xbox-gamepad-physics'))
    result['pass_gate'] &= result['wheel'] == L2_VERSION
    save(a.output/'s0/inputs.json', result)
    if not result['pass_gate']:
        raise RuntimeError('S0 critical input hash/version failure')


def s0(a):
    inputs(a)
    rows=[]
    suite=load_suite()
    exception={}
    try:
        with pad_binding(a.resources, exception):
            for dt in (.001,.004):
                e=executor.RobotwinPressExecutor()
                e.setup([*suite.cases[0].root_pose.position_m,*suite.cases[0].root_pose.orientation_wxyz],dt)
                api=getattr(e.links['a'],'add_force_at_point',None)
                row=dict(scene='P',dt=dt,iterations=[e.art.get_solver_position_iterations(),e.art.get_solver_velocity_iterations()],
                         policy=asdict(e.gamepad.solver_policy),flag=bool(e.scene.physx_system.get_enable_external_forces_every_iteration()),
                         cfm=cfm_zero_restore(e.art.get_links()), point_force_api='PhysxArticulationLinkComponent.add_force_at_point',
                         api_exists=callable(api),api_doc=getattr(api,'__doc__',None), launch=launch())
                row['pass_gate']=(row['api_exists'] and row['flag'] and row['iterations']==list(policy(dt)) and row['cfm']['pass_gate'])
                rows.append(row);save(a.output/'s0/readbacks.json',rows)
                if not row['pass_gate']:raise RuntimeError('S0 P critical readback failure')
                del e;gc.collect()
    finally:
        save(a.output/'s0/native_cone_allowlist_exception.json',exception)
    adapter=Native(a.library)
    for dt in (.001,.004):
        for name in protocol.BUTTONS:
            for radius in (.004,.007):
                m=FingertipModel(protocol.button(name,a.urdf),dt,'baseline',a.urdf,adapter)
                m.create_probe(radius)
                row=dict(scene='S',dt=dt,button=name,radius_m=radius,
                         configuration=configuration_readback(m,m.finger),
                         cfm=cfm_zero_restore([m.link,m.finger.link]),launch=launch())
                row['pass_gate']=row['configuration']['pass_gate'] and row['cfm']['pass_gate']
                rows.append(row);save(a.output/'s0/readbacks.json',rows)
                m.close();del m;gc.collect()
                if not row['pass_gate']:raise RuntimeError('S0 S critical readback failure')
    save(a.output/'s0/summary.json',dict(pass_gate=True,cells=len(rows),launch=launch()))


def plans(e,name,center):
    center=dict(center)
    link=e.links[center['link']]
    hulls=probe.cooked_vertices(link)
    vertices=np.concatenate(hulls)
    d=np.asarray(center['direction'],dtype=float)
    normal=d/np.linalg.norm(d)
    if center['kind']=='dpad':
        joint=e.joints[center['joint']]
        frame=(joint.get_child_link().pose*joint.get_pose_in_child()).to_transformation_matrix()
        u1=np.cross(d,frame[:3,0]);u1/=np.linalg.norm(u1)
        u2=np.cross(normal,u1);h1=h2=.004
    else:
        projected=vertices-np.outer(vertices@normal,normal)
        _,_,axes=np.linalg.svd(projected-projected.mean(0),full_matrices=False)
        u1,u2=axes[:2]
        # PCA signs are indeterminate. Fix each largest-magnitude coordinate positive.
        u1*=1 if u1[np.argmax(abs(u1))]>=0 else -1
        u2*=1 if u2[np.argmax(abs(u2))]>=0 else -1
        h1=float(np.ptp(projected@u1)/2);h2=float(np.ptp(projected@u2)/2)
    offsets=[('centre',np.zeros(3)),('plus_u1',.5*h1*u1),('minus_u1',-.5*h1*u1),
             ('plus_u2',.5*h2*u2),('minus_u2',-.5*h2*u2)]
    rows=[]
    for position,offset in offsets:
        row=dict(button=name,position=position,u1=u1.tolist(),u2=u2.tolist(),h1_m=h1,h2_m=h2,offset_m=offset.tolist())
        try:
            plan=dict(center)
            if position!='centre':
                point=probe.ray_surface(hulls,np.asarray(center['point_m'])+offset,-d)
                plan.update(point_m=point.tolist(),start_m=(point-d*(probe.SETTINGS['radius_m']+probe.SETTINGS['approach_clearance_m'])).tolist())
            row.update(status='planned',plan=plan)
        except ValueError as exc:
            row.update(status='position off cap',reason=str(exc),plan=None)
        rows.append(row)
    return rows,hulls


def frozen_plan_bytes(name):
    text=Path('tests/acceptance/data/ruling20_sdf303_v1.json').read_text()
    i=text.index('"case_id": "'+name+'"')
    start=text.index('{',text.index('"plan":',i))
    _,length=json.JSONDecoder().raw_decode(text[start:])
    return text[start:start+length].encode()


def s1(a):
    spec=json.loads(Path('experiments/common/snap_prototype/sphere_press_v1.json').read_text())
    suite=load_suite();by_name={c.case_id:c for c in suite.cases}
    rows=[];geometries={};comparisons=[];exception={}
    try:
        with pad_binding(a.resources,exception):
            for dt in (.001,.004):
                clock=replace(suite,fixture={**suite.fixture,'dt_s':dt})
                for name in spec['buttons']:
                    c=by_name[name];e=executor.RobotwinPressExecutor()
                    e.reset_case(clock,c)
                    raw=frozen_plan_bytes(name)
                    dest=a.output/'s1/frozen_plans'/f'dt{round(dt*1000)}_{name}.json'
                    dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(raw)
                    frozen=json.loads(dest.read_bytes())
                    current,hulls=plans(e,name,frozen)
                    encoded=json.dumps(current[0]['plan'],separators=(',',':')).encode()
                    expected=json.dumps(c.plan,separators=(',',':')).encode()
                    comparison=dict(button=name,dt=dt,pass_gate=dest.read_bytes()==raw and encoded==expected,
                        source_plan_sha256=hashlib.sha256(raw).hexdigest(),
                        executed_plan_sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),
                        decoded_every_field_equal=current[0]['plan']==c.plan)
                    comparisons.append(comparison)
                    if not comparison['pass_gate']:raise RuntimeError('S1 critical frozen center byte mismatch')
                    for r in current:r['dt']=dt
                    rows.extend(current)
                    if dt==.001:geometries[name]=[v.tolist() for v in hulls]
                    e.scene.clear();del e;gc.collect()
        save(a.output/'s1/plans.json',rows);save(a.output/'s1/cap_hulls.json',geometries)
        save(a.output/'s1/center_comparison.json',comparisons)
        save(a.output/'s1/summary.json',dict(pass_gate=True,plans=len(rows),
            off_cap=sum(r['status']=='position off cap' for r in rows),launch=launch(),physics_steps=0))
        from .deliver import figures
        (a.output/'figures').mkdir(exist_ok=True)
        figures(a.output,rows,geometries,{n:dict(c.plan) for n,c in by_name.items()})
    finally:
        save(a.output/'s1/native_cone_allowlist_exception.json',exception)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--stage',choices=('s0','s1'),required=True)
    for name in ('resources','urdf','library','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args()
    save(a.output/(a.stage+'/launch.json'),launch())
    try:globals()[a.stage](a)
    except Exception as exc:
        save(a.output/(a.stage+'/stop.json'),dict(type=type(exc).__name__,message=str(exc)))
        raise


if __name__=='__main__':main()
