"""Index-only P1 collision geometry export and placement preparation, no stepping."""
import argparse
from dataclasses import asdict
import importlib.metadata
import json
from pathlib import Path
from unittest.mock import patch
import numpy as np
import sapien
from xbox_gamepad_physics.robotwin import load_into_scene, physical
from ..run_sapien import save_json
from ..v3.run import launch_receipt


def export(scene, art, output):
    rows=[]
    for link in art.get_links():
        for i,s in enumerate(link.get_collision_shapes()):
            if not hasattr(s,'vertices'):
                raise RuntimeError(f'Unsupported geometry: {link.name} {type(s)}')
            v=np.asarray(s.vertices,dtype=float)*s.scale
            pose=(link.entity.pose*s.local_pose).to_transformation_matrix()
            v=v@pose[:3,:3].T+pose[:3,3]
            f=np.asarray(s.triangles)
            stem=f'{link.name}_{i}'
            np.savez_compressed(output/f'{stem}.npz',vertices=v,faces=f)
            rows.append(dict(link=link.name,shape=i,type=type(s).__name__,file=f'{stem}.npz',
                vertices=len(v),triangles=len(f),contact_offset=float(s.get_contact_offset()),rest_offset=float(s.get_rest_offset())))
    save_json(output/'shapes.json',rows)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    save_json(a.output/'launch.json',launch_receipt())
    before=physical.NATIVE_D6_COMPATIBLE_VERSIONS
    installed=importlib.metadata.version('sapien')
    if installed!='3.0.3+concon.physx5.6.1.a3.l2dev1':raise RuntimeError('Wheel mismatch')
    after=(*before,installed) if installed not in before else before
    rec=dict(before=list(before),during=list(after),applied=True,reason='RP protocol S7 test-only exact l2dev1 exception')
    try:
        with patch('xbox_gamepad_physics.resources.resource_root',return_value=a.resources.resolve()),patch.object(physical,'NATIVE_D6_COMPATIBLE_VERSIONS',after):
            for dt in (.001,.004):
                sapien.physx.set_scene_config(cpu_workers=0,enable_tgs=True,gravity=[0,0,-9.81],enable_external_forces_every_iteration=True)
                scene=sapien.Scene([sapien.physx.PhysxCpuSystem()]);scene.set_timestep(dt)
                pad=load_into_scene(scene,sapien.Pose(),fixed_root=True,attach_visual=False,collision='sdf')
                art=pad.articulation
                row=dict(dt=dt,flag=bool(scene.physx_system.get_enable_external_forces_every_iteration()),policy=asdict(pad.solver_policy),
                    iterations=[art.get_solver_position_iterations(),art.get_solver_velocity_iterations()],
                    links=[dict(name=l.name,pose=l.entity.pose.to_transformation_matrix().tolist(),cfm=float(l.get_cfm_scale())) for l in art.get_links()],
                    joints=[dict(name=j.name,type=j.type,limits=j.get_limits().tolist(),K=float(j.stiffness),D=float(j.damping),force_limit=float(j.force_limit),
                        parent=j.parent_link.name,child=j.child_link.name,pose_parent=j.pose_in_parent.to_transformation_matrix().tolist(),pose_child=j.pose_in_child.to_transformation_matrix().tolist()) for j in art.get_active_joints()])
                save_json(a.output/f'production_dt{round(dt*1000)}.json',row)
                if dt==.001:export(scene,art,a.output)
                scene.clear()
    finally:
        rec['restored_to_before']=physical.NATIVE_D6_COMPATIBLE_VERSIONS==before
        save_json(a.output/'native_cone_exception.json',rec)

if __name__=='__main__':main()
