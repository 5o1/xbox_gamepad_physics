"""Run existing frozen executor with an explicit CPU-only scene and snapshot."""
import argparse,json,os
from pathlib import Path
from unittest.mock import patch
from tests.acceptance.robotwin import executor

SCENE_CONFIGURATIONS=json.loads((Path(__file__).with_name('data')/'scene_configurations.json').read_text())
scene_config=SCENE_CONFIGURATIONS['default']  # registered run configuration; runners may select another

def cpu_scene(*,timestep,**kwargs):
 """CPU-only scene for the frozen executors, created under the selected run configuration."""
 import copy,sapien
 physx=sapien.physx
 if scene_config not in SCENE_CONFIGURATIONS['configurations']:raise ValueError(f'unregistered scene configuration {scene_config!r}')
 if scene_config=='physx_default':
  scene=sapien.Scene([physx.PhysxCpuSystem()])
 else:
  from xbox_gamepad_physics.robotwin import recommended_scene_config
  recommended=recommended_scene_config(timestep)
  previous=copy.copy(physx.get_scene_config());creation=copy.copy(previous)
  creation.enable_tgs=recommended['enable_tgs']
  if hasattr(type(creation),'enable_external_forces_every_iteration'):
   creation.enable_external_forces_every_iteration=recommended['enable_external_forces_every_iteration']
  physx.set_scene_config(creation)
  try:scene=sapien.Scene([physx.PhysxCpuSystem()])
  finally:physx.set_scene_config(previous)
 scene.set_timestep(timestep);return scene

def scene_readback(scene):
 """Native flags of a created scene; the external-force option is null where SAPIEN does not bind it."""
 system=scene.physx_system;getter=getattr(system,'get_enable_external_forces_every_iteration',None)
 return {'scene_config':scene_config,'enable_tgs':bool(system.config.enable_tgs),
         'enable_external_forces_every_iteration':None if getter is None else bool(getter())}

def run(resources,out,cases=None,iterations=None,idle_steps=0,collect_all=False,*,suite=None):
 import sapien
 from importlib.metadata import version
 os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES']=str(resources.resolve())
 import hashlib,numpy as np
 from tests.acceptance.runner import ball_force
 original_reset=executor.RobotwinPressExecutor.reset_case
 receipts=[]
 def observed_reset(e,suite,case):
  original_reset(e,suite,case)
  probe=getattr(e,'probe_art',None) or e.ball  # v2: the probe articulation owns the iterations
  before=[e.art.get_solver_position_iterations(),e.art.get_solver_velocity_iterations(),probe.get_solver_position_iterations(),probe.get_solver_velocity_iterations()]
  if iterations:
   for body in [e.art,probe]:
    body.set_solver_position_iterations(iterations[0]);body.set_solver_velocity_iterations(iterations[1])
  flags=e.scene.physx_system.config
  rec={'case':case.case_id,'root_pose':[float(x) for x in (*e.art.get_root_pose().p,*e.art.get_root_pose().q)],'iterations_before':before,'art_iterations':[e.art.get_solver_position_iterations(),e.art.get_solver_velocity_iterations()],'ball_iterations':[probe.get_solver_position_iterations(),probe.get_solver_velocity_iterations()],**({'probe_actuation':'v2 implicit joint drive'} if suite.probe_actuation else {}),'scene_flags':{k:getattr(flags,k) for k in ['enable_tgs','enable_pcm','enable_ccd','enable_enhanced_determinism','enable_friction_every_iteration']},'scene_readback':scene_readback(e.scene),'gravity':flags.gravity.tolist(),'dt':e.scene.get_timestep(),'sphere_mass':e.ball.mass,'sphere_inertia':e.ball.inertia.tolist(),'frozen_settings':dict(suite.settings),'frozen_fixture':dict(suite.fixture),'plan':dict(case.plan),'idle_steps':idle_steps,'joints':{j.name:{'K':j.stiffness,'D':j.damping,'target':j.get_drive_target().tolist(),'friction':j.get_friction(),'effort':j.force_limit} for j in e.art.get_active_joints()}}
  target=np.asarray(case.plan['start_m'])-np.asarray(case.plan['direction'])*.015
  for _ in range(idle_steps):
   if suite.probe_actuation:e.command_probe_target(target);e.scene.step();continue
   state=e.ball_state();force=ball_force(suite.settings,target,state['position_m'],state['velocity_m_s'],suite.fixture['gravity_m_s2']);e.apply_ball_force(force);e.scene.step()
  rec['post_idle_probe']=e.ball_state();rec['post_idle_q']=e.gamepad.joint_positions();receipts.append(rec)
 with patch.object(executor,'create_scene',side_effect=cpu_scene),patch.object(executor.RobotwinPressExecutor,'reset_case',observed_reset):result=executor.execute_suite(out,case_ids=cases,stop_on_regression=not collect_all,suite=suite)
 receipt={'sapien':version('sapien'),'resources':str(resources.resolve()),'scene':'CPU-only, no renderer','scene_config':scene_config,'scene_readbacks':sorted({json.dumps(r['scene_readback'],sort_keys=True) for r in receipts}),'selected_cases':cases,'collect_all_diagnostic_records':collect_all,'summary':result['summary'],'regressions':result['regressions']}
 (out/'runtime.json').write_text(json.dumps(receipt,indent=2)+'\n');print(json.dumps(receipt))
 manifest=json.loads((resources/'robotwin/full_controls/manifest.json').read_text());paths=[resources/'robotwin/full_controls'/p for p in manifest['required_files']]+[resources/'robotwin/full_controls/manifest.json',resources/manifest['motion_contract'],Path(__file__),Path(executor.__file__),Path(__file__).parent.parent/'data/ruling20_sdf303_v1.json']+([Path(__file__).parent.parent/'data/ruling20_sdf303_v2.json'] if suite is not None and suite.probe_actuation else [])
 (out/'input_receipt.json').write_text(json.dumps({'cases':receipts,'sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}},indent=2)+'\n')
 return bool(result['regressions'])
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--resources',type=Path,required=True);p.add_argument('--scene-config',choices=sorted(SCENE_CONFIGURATIONS['configurations']),default=SCENE_CONFIGURATIONS['default'],help='registered run configuration (data/scene_configurations.json)');p.add_argument('--output',type=Path,required=True);p.add_argument('--case',action='append',dest='cases');p.add_argument('--diagnostic-iterations',nargs=2,type=int);p.add_argument('--diagnostic-idle-steps',type=int,default=0);p.add_argument('--collect-all',action='store_true',help='Archive every frozen result without hiding any regression; candidate fails if any original pass regresses.');p.add_argument('--suite',type=Path,help='Press suite record (default: frozen ruling20 v1).');p.add_argument('--timestep',type=float,choices=[.001,.004],help='Resample the suite clock (timestep_protocol); default: the record dt.');a=p.parse_args()
 scene_config=a.scene_config
 suite=None
 if a.suite or a.timestep:
  from tests.acceptance import load_suite
  from tests.acceptance.robotwin.timestep_protocol import resample_suite
  suite=load_suite(a.suite)
  if a.timestep:suite=resample_suite(a.timestep,suite)
 raise SystemExit(run(a.resources,a.output,a.cases,a.diagnostic_iterations,a.diagnostic_idle_steps,a.collect_all,suite=suite))
