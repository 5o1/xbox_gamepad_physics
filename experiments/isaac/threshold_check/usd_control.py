"""USD force isolated from tensor force calls, and from drives/nearby stops."""
import argparse
import json
from pathlib import Path
parser=argparse.ArgumentParser()
parser.add_argument('--output',type=Path,required=True)
from isaaclab.app import AppLauncher
AppLauncher.add_app_launcher_args(parser)
args=parser.parse_args()
app=AppLauncher(args).app
import omni.usd
from pxr import UsdGeom,UsdPhysics,PhysxSchema,Gf
from isaaclab.sim import SimulationContext,SimulationCfg,PhysxCfg
from isaaclab.assets import Articulation,ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg
sim=SimulationContext(SimulationCfg(dt=.001,device=args.device,gravity=(0.,0.,0.),
    physx=PhysxCfg(solver_type=1,min_position_iteration_count=4,max_position_iteration_count=4)))
stage=omni.usd.get_context().get_stage()
UsdGeom.SetStageMetersPerUnit(stage,1.)
UsdPhysics.SetStageKilogramsPerUnit(stage,1.)
for i,enabled in enumerate((False,True)):
    path=f'/World/control_{i}'
    prim=UsdGeom.Xform.Define(stage,path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(prim)
    for name,mass in [('base',.2),('cap',.004)]:
        body=UsdGeom.Xform.Define(stage,path+'/'+name).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(body)
        rigid=PhysxSchema.PhysxRigidBodyAPI.Apply(body)
        rigid.CreateDisableGravityAttr(True)
        rigid.CreateLinearDampingAttr(0.)
        ma=UsdPhysics.MassAPI.Apply(body)
        ma.CreateMassAttr(mass)
        ma.CreateCenterOfMassAttr(Gf.Vec3f(0))
        ma.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-7))
    j=UsdPhysics.FixedJoint.Define(stage,path+'/fixed')
    j.CreateBody1Rel().SetTargets([path+'/base'])
    j=UsdPhysics.PrismaticJoint.Define(stage,path+'/press')
    j.CreateBody0Rel().SetTargets([path+'/base'])
    j.CreateBody1Rel().SetTargets([path+'/cap'])
    j.CreateAxisAttr('Z')
    j.CreateLowerLimitAttr(-1.)
    j.CreateUpperLimitAttr(1.)
    force=PhysxSchema.PhysxForceAPI.Apply(stage.GetPrimAtPath(path+'/cap'))
    force.CreateForceEnabledAttr(enabled)
    force.CreateModeAttr('force')
    force.CreateForceAttr(Gf.Vec3f(0,0,-7.4))
    force.CreateTorqueAttr(Gf.Vec3f(0))
    force.CreateWorldFrameEnabledAttr(False)
art=Articulation(ArticulationCfg(prim_path='/World/control_.*',spawn=None,
    actuators={'press':ImplicitActuatorCfg(joint_names_expr=['press'],stiffness=0.,damping=0.,effort_limit_sim=10.4)}))
args.output.mkdir(parents=True,exist_ok=True)
stage.GetRootLayer().Export(str(args.output/'control.usda'))
sim.reset()
art.update(.001)
out={'description':'Only USD force; no tensor force calls, no drive, +/-1m range, mass .004kg; disabled/enabled rows',
     'trace':[]}
for render in (False,True):
    for tick in range(10):
        sim.step(render=render)
        art.update(.001)
        out['trace'].append({'render':render,'tick':tick+1,'q_m':art.data.joint_pos.cpu().tolist(),
                             'v_m_s':art.data.joint_vel.cpu().tolist()})
(args.output/'result.json').write_text(json.dumps(out,indent=2))
print('USD_CONTROL_DONE',json.dumps(out),flush=True)
app.close(skip_cleanup=True)
