"""Checkout-only single-prismatic threshold probe; launch through run_remote.sh."""
import argparse
import csv
import hashlib
import importlib.metadata as metadata
import inspect
import json
import os
from pathlib import Path
import sys
import time
import traceback

parser = argparse.ArgumentParser()
parser.add_argument('--dt', type=float, required=True)
parser.add_argument('--position-iterations', type=int, choices=[4,16], required=True)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--protocol', type=Path, required=True)
parser.add_argument('--metrics-dir', type=Path, required=True)
from isaaclab.app import AppLauncher
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import numpy as np
import torch
import omni.usd
import omni.physx
from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema, Gf
from isaaclab.sim import SimulationContext, SimulationCfg, PhysxCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg

sys.path.insert(0, str(args.metrics_dir))
from metrics import score
protocol = json.loads(args.protocol.read_text())
args.output.mkdir(parents=True, exist_ok=True)
result = {'versions': {x: metadata.version(x) for x in ('isaacsim','isaaclab','torch')},
          'dt_s': args.dt, 'position_iterations': args.position_iterations,
          'protocol_sha256': hashlib.sha256(args.protocol.read_bytes()).hexdigest(),
          'mass_kg': .004, 'stiffness_N_m': 1000., 'damping_N_s_m': 2.8,
          'force_limit_N': protocol['force_limit_N'], 'cases': []}

def save():
    (args.output/'result.json').write_text(json.dumps(result, indent=2))

def body(stage, path, mass):
    prim = UsdGeom.Xform.Define(stage,path).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    rigid = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    rigid.CreateDisableGravityAttr(True)
    rigid.CreateLinearDampingAttr(0.)
    rigid.CreateAngularDampingAttr(0.)
    a = UsdPhysics.MassAPI.Apply(prim)
    a.CreateMassAttr(mass)
    a.CreateCenterOfMassAttr(Gf.Vec3f(0))
    a.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-7))
    a.CreatePrincipalAxesAttr(Gf.Quatf(1))
    return prim

try:
    # All USD work occurs after AppLauncher, as required by the installed SDK.
    cfg = SimulationCfg(dt=args.dt, device=args.device, gravity=(0.,0.,0.),
        physx=PhysxCfg(solver_type=1, min_position_iteration_count=args.position_iterations,
                      max_position_iteration_count=args.position_iterations, min_velocity_iteration_count=1,
                      max_velocity_iteration_count=1))
    sim = SimulationContext(cfg)
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdPhysics.SetStageKilogramsPerUnit(stage,1.)
    modes = ['offset', 'effort_once', 'effort_every', 'lab_buffer_once', 'usd_force']
    arts = {}
    for group, mode in enumerate(modes):
        for row, iterations in enumerate((args.position_iterations,)):
            path = f'/World/{mode}_{row}'
            root = UsdGeom.Xform.Define(stage,path)
            root.AddTranslateOp().Set(Gf.Vec3d(group*.1,row*.1,0))
            UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
            ar = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim())
            ar.CreateEnabledSelfCollisionsAttr(False)
            ar.CreateSolverPositionIterationCountAttr(iterations)
            ar.CreateSolverVelocityIterationCountAttr(1)
            body(stage,path+'/base',.2)
            cap = body(stage,path+'/cap',.004)
            fixed = UsdPhysics.FixedJoint.Define(stage,path+'/fixed')
            fixed.CreateBody1Rel().SetTargets([path+'/base'])
            fixed.CreateLocalPos0Attr(Gf.Vec3f(group*.1,row*.1,0))
            joint = UsdPhysics.PrismaticJoint.Define(stage,path+'/press')
            joint.CreateBody0Rel().SetTargets([path+'/base'])
            joint.CreateBody1Rel().SetTargets([path+'/cap'])
            joint.CreateAxisAttr('Z')
            joint.CreateLocalPos0Attr(Gf.Vec3f(0))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0))
            joint.CreateLowerLimitAttr(0.)
            joint.CreateUpperLimitAttr(.0004)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(),'linear')
            drive.CreateTypeAttr('force')
            drive.CreateStiffnessAttr(1000.)
            drive.CreateDampingAttr(2.8)
            drive.CreateMaxForceAttr(protocol['force_limit_N'])
            drive.CreateTargetPositionAttr(-.0074 if mode=='offset' else 0.)
            drive.CreateTargetVelocityAttr(0.)
            if mode=='usd_force':
                force = PhysxSchema.PhysxForceAPI.Apply(cap)
                force.CreateForceEnabledAttr(True)
                force.CreateWorldFrameEnabledAttr(False)
                force.CreateModeAttr('force')
                force.CreateForceAttr(Gf.Vec3f(0,0,-7.4))
                force.CreateTorqueAttr(Gf.Vec3f(0))
        arts[mode] = Articulation(ArticulationCfg(prim_path=f'/World/{mode}_.*',spawn=None,
            actuators={'press':ImplicitActuatorCfg(joint_names_expr=['press'],stiffness=1000.,
                damping=2.8,effort_limit_sim=protocol['force_limit_N'],velocity_limit_sim=10.)}))
    stage.GetRootLayer().Export(str(args.output/'single_joint.usda'))
    sim.reset()
    for art in arts.values(): art.update(args.dt)
    indices = torch.arange(1,device=args.device,dtype=torch.int32)
    for mode, art in arts.items():
        target = torch.full((1,1),-.0074 if mode=='offset' else 0.,device=args.device)
        art.set_joint_position_target(target)
        art.write_data_to_sim()
        if mode=='lab_buffer_once':
            art.set_joint_effort_target(torch.full((1,1),-7.4,device=args.device))
        if mode=='effort_once':
            art.root_physx_view.set_dof_actuation_forces(torch.full((1,1),-7.4,device=args.device),indices)
    result['configuration']={x:getattr(cfg.physx,x) for x in (
        'solver_type','min_position_iteration_count','max_position_iteration_count',
        'min_velocity_iteration_count','max_velocity_iteration_count','enable_external_forces_every_iteration')}
    result['native_readback']={}
    for mode,art in arts.items():
        result['native_readback'][mode]={'joint_names':art.joint_names,'body_names':art.body_names,
            'stiffness':art.root_physx_view.get_dof_stiffnesses().cpu().tolist(),
            'damping':art.root_physx_view.get_dof_dampings().cpu().tolist(),
            'limits':art.root_physx_view.get_dof_limits().cpu().tolist()}
    interface = omni.physx.get_physx_interface()
    result['physx_version_interface_names']=[x for x in dir(interface) if 'version' in x.lower()]
    result['physx_module_version_names']=[x for x in dir(omni.physx) if 'version' in x.lower()]
    result['loaded_physx_libraries']=sorted(set(line.split()[-1] for line in
        Path('/proc/self/maps').read_text().splitlines() if 'physx' in line.lower() and '.so' in line))
    for name in result['physx_version_interface_names']:
        try: result['physx_'+name]=str(getattr(interface,name)())
        except Exception as e: result['physx_'+name]=str(e)
    source=Path(inspect.getsourcefile(Articulation))
    result['lab_articulation_source_sha256']=hashlib.sha256(source.read_bytes()).hexdigest()
    (args.output/'lab_effort_source.txt').write_text('\n\n'.join(
        inspect.getsource(getattr(Articulation,name)) for name in (
            'write_data_to_sim','set_joint_effort_target','_apply_actuator_model')))
    forces={mode:torch.zeros((1,art.num_bodies,3),device=args.device) for mode,art in arts.items()}
    torques={mode:torch.zeros_like(forces[mode]) for mode in modes}
    positions={mode:torch.zeros_like(forces[mode]) for mode in modes}
    efforts=torch.full((1,1),-7.4,device=args.device)
    traces={mode:[[]] for mode in modes}
    began=time.perf_counter()
    steps=round(8/args.dt)
    for tick in range(steps):
        t=(tick+1)*args.dt-1.
        load=0. if t<=0 or t>6 else 4*t if t<=3 else 4*(6-t)
        for mode,art in arts.items():
            # Native once-only efforts deliberately receive no further effort/target calls.
            if mode=='lab_buffer_once': art.write_data_to_sim()
            if mode=='effort_every': art.root_physx_view.set_dof_actuation_forces(efforts,indices)
            forces[mode][:]=0
            forces[mode][:,art.body_names.index('cap'),2]=load
            positions[mode][:]=art.data.body_pos_w
            art.root_physx_view.apply_forces_and_torques_at_position(
                forces[mode],torques[mode],positions[mode],indices,True)
        sim.step(render=False)
        for mode,art in arts.items():
            art.update(args.dt)
            q=art.data.joint_pos[:,0].cpu().tolist()
            v=art.data.joint_vel[:,0].cpu().tolist()
            if t>=-1e-10:
                for row in range(1):
                    traces[mode][row].append({'t_s':max(0.,t),'force_N':load,'q_m':q[row],'v_m_s':v[row]})
        if tick and tick%1000==0: print('THRESHOLD_PROGRESS',args.dt,tick,steps,flush=True)
    result['wall_s']=time.perf_counter()-began
    for mode in modes:
        for row,iterations in enumerate((args.position_iterations,)):
            rows=traces[mode][row]
            case={'mode':mode,'position_iterations':iterations,'velocity_iterations':1,
                  'metrics':score(rows,protocol)}
            result['cases'].append(case)
            with (args.output/f'{mode}_pos{iterations}.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    result['status']='completed'
    save()
    print('THRESHOLD_DONE',args.dt,json.dumps(result['cases']),flush=True)
except BaseException as e:
    result.update(status='execution_error',error=repr(e));save()
    (args.output/'failure.txt').write_text(traceback.format_exc())
    raise
finally:
    app.close(skip_cleanup=True)
