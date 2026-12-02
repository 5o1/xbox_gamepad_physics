"""Synthetic single-DOF PhysX diagnostic. No production imports or assets."""
import argparse, json, hashlib, os
from pathlib import Path
import numpy as np
import sapien
import sapien.physx as px

def model(v, limited=True, upper=.0004):
    cfg=px.PhysxSceneConfig(); cfg.gravity=[0,0,0]; cfg.enable_tgs=v['tgs']
    px.set_scene_config(cfg)
    scene=sapien.Scene([px.PhysxCpuSystem()]); scene.set_timestep(v['dt'])
    b=scene.create_articulation_builder(); root=b.create_link_builder(); root.set_name('root')
    child=b.create_link_builder(root); child.set_name('slider'); child.set_mass_and_inertia(.01,sapien.Pose(),[1e-6]*3)
    child.set_joint_name('press'); child.set_joint_properties('prismatic',limits=[[0,upper]] if limited else [[-100,100]],pose_in_parent=sapien.Pose(),pose_in_child=sapien.Pose(),friction=0,damping=0)
    art=b.build(fix_root_link=True); art.set_sleep_threshold(0)
    art.set_solver_position_iterations(v['pos']); art.set_solver_velocity_iterations(v['vel'])
    joint=art.get_active_joints()[0]; joint.set_max_velocity(100)
    return scene,art,joint

def main(out):
    out.mkdir(parents=True,exist_ok=True); p=Path(__file__).with_name('protocol.json'); reg=json.loads(p.read_text())
    (out/'registration.json').write_text(json.dumps({'protocol':reg,'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'sapien':sapien.__version__,'cuda_visible_devices':os.environ.get('CUDA_VISIBLE_DEVICES')},indent=2))
    results=[]
    for v in reg['variants']:
      for mm in reg['offsets_mm']:
        scene,a,j=model(v); k=7.4/(mm*.001); j.set_drive_properties(k,2.8,force_limit=10.4,mode='force'); j.set_drive_target(-mm*.001)
        for _ in range(round(reg['settle_s']/v['dt'])): scene.step()
        n=round(reg['scan_s']/v['dt']); rows=[]; onset=None; streak=0
        for i in range(n+1):
          f=12*i/n; a.set_qf([f]); scene.step(); q=float(a.get_qpos()[0]); vel=float(a.get_qvel()[0]); rows.append([i*v['dt'],f,q,vel,float(a.get_qf()[0])])
          streak=streak+1 if q>1e-7 else 0
          if streak==5 and onset is None: onset=rows[-5][1]
        label=v['name']+'_'+str(mm); np.savetxt(out/(label+'.csv'),rows,delimiter=',',header='time_s,external_N,q_m,qvel_m_s,user_qf_N',comments='')
        r={'variant':v,'offset_mm':mm,'k_N_m':k,'onset_N':onset,'final_q_m':rows[-1][2],'max_q_m':max(x[2] for x in rows),'native_target':j.get_drive_target().tolist(),'position_iterations':a.get_solver_position_iterations(),'velocity_iterations':a.get_solver_velocity_iterations()};results.append(r)
        print(json.dumps(r),flush=True); (out/'results.json').write_text(json.dumps(results,indent=2))
    lifetimes={}
    for mode in ['once','every','zero_after_first']:
      scene,a,j=model(reg['variants'][0],False); j.set_drive_properties(0,0); a.set_qf([1]); rows=[]
      for i in range(5):
        if mode=='every': a.set_qf([1])
        if mode=='zero_after_first' and i>0: a.set_qf([0])
        before=a.get_qf().tolist(); scene.step(); rows.append({'step':i,'before_qf':before,'after_qf':a.get_qf().tolist(),'qvel':a.get_qvel().tolist(),'qpos':a.get_qpos().tolist()})
      lifetimes[mode]=rows
    (out/'qf_cpu.json').write_text(json.dumps(lifetimes,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--output',type=Path,required=True); main(p.parse_args().output)
