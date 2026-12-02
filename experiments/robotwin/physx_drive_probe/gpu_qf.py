"""Five-step GPU joint-force persistence experiment; CUDA mask must select GPU 3."""
import json,sys
from pathlib import Path
import torch,numpy as np,sapien,sapien.physx as px
import ctypes
ctypes.CDLL('libcuda.so',ctypes.RTLD_GLOBAL)
ctypes.CDLL(sys.argv[2],ctypes.RTLD_LOCAL)
from sapien.pysapien.physx import _enable_gpu
_enable_gpu()
cfg=px.PhysxSceneConfig(); cfg.gravity=[0,0,0]; px.set_scene_config(cfg)
sysgpu=px.PhysxGpuSystem('cuda:0'); scene=sapien.Scene([sysgpu]); scene.set_timestep(.004)
b=scene.create_articulation_builder(); r=b.create_link_builder(); c=b.create_link_builder(r); c.set_mass_and_inertia(.01,sapien.Pose(),[1e-6]*3)
c.set_joint_properties('prismatic',limits=[[-100,100]],pose_in_parent=sapien.Pose(),pose_in_child=sapien.Pose(),friction=0,damping=0)
a=b.build(fix_root_link=True); a.set_sleep_threshold(0); a.get_active_joints()[0].set_drive_properties(0,0)
sysgpu.gpu_init(); sysgpu.gpu_fetch_articulation_qpos(); sysgpu.gpu_fetch_articulation_qvel()
qf=sysgpu.cuda_articulation_qf.torch(); qp=sysgpu.cuda_articulation_qpos.torch(); qv=sysgpu.cuda_articulation_qvel.torch()
result={'torch':torch.__version__,'device':torch.cuda.get_device_name(0),'shape':list(qf.shape),'cases':{}}
try:a.set_qf([1]); result['ordinary_set_qf']='accepted'
except Exception as e:result['ordinary_set_qf']=str(e)
for mode in ['apply_once','apply_every','zero_after_first']:
  qp.zero_(); qv.zero_(); sysgpu.gpu_apply_articulation_qpos(); sysgpu.gpu_apply_articulation_qvel()
  qf.fill_(1); sysgpu.gpu_apply_articulation_qf(); rows=[]
  for i in range(5):
    if mode=='apply_every': sysgpu.gpu_apply_articulation_qf()
    if mode=='zero_after_first' and i==1:qf.zero_(); sysgpu.gpu_apply_articulation_qf()
    scene.step(); sysgpu.gpu_fetch_articulation_qvel(); sysgpu.gpu_fetch_articulation_qpos(); torch.cuda.synchronize()
    rows.append({'step':i,'qf_buffer':qf.cpu().tolist(),'qvel':qv.cpu().tolist(),'qpos':qp.cpu().tolist()})
  result['cases'][mode]=rows
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))
