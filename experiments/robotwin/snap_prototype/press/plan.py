"""RP-3 index placements and geometric reaches from loaded shape surfaces."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation
import trimesh
from experiments.common.snap_prototype import protocol
from ..rc.full_v2 import V2Model
from ..rc.run import Native
from ..run_sapien import save_json
from .reach import sweep,distance


def surface(vertices,faces,press,xy=None):
    t=vertices[faces];n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);area=np.linalg.norm(n,axis=1)/2
    use=(n@(-press))>=np.linalg.norm(n,axis=1)*np.cos(np.pi/6)
    top=t[use];weights=area[use]
    if len(top)==0:raise RuntimeError('Empty cap top surface')
    c=np.average(top.mean(axis=1),axis=0,weights=weights)
    if xy is not None:c=xy
    # Orthogonal projection along press onto top triangles, choosing first
    # outward-facing intersection from well above the mesh.
    mesh=trimesh.Trimesh(vertices=top.reshape(-1,3),faces=np.arange(len(top)*3).reshape(-1,3),process=False)
    origins=c[None,:]-press*.2
    # Ray/triangle intersection without optional rtree dependency.
    edge1=top[:,1]-top[:,0];edge2=top[:,2]-top[:,0]
    h=np.cross(press,edge2);det=np.einsum('ij,ij->i',edge1,h)
    inv=1/np.where(np.abs(det)>1e-14,det,np.inf)
    s=origins-top[:,0];u=inv*np.einsum('ij,ij->i',s,h)
    q=np.cross(s,edge1);v=inv*(q@press);depth=inv*np.einsum('ij,ij->i',edge2,q)
    valid=(u>=-1e-9)&(v>=-1e-9)&(u+v<=1+1e-9)&(depth>=0)&(np.abs(det)>1e-14)
    if not valid.any():raise RuntimeError('Cap centroid projection misses top surface')
    return (origins[0]+press*depth[valid].min()),top.reshape(-1,3)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('geometry','frames','hulls','v3','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    frame=json.loads(a.frames.read_text())[0]
    h=np.load(a.hulls/'index_distal_0.npz');hv=h['vertices']*h['scale'];hf=h['triangles']
    c=np.asarray(frame['c_m']);normal=np.asarray(frame['p']);long=np.asarray(frame['l'])
    rec=json.loads((a.v3/'input_receipt.json').read_text());adapter=Native(Path(rec['native_library']))
    shapes=json.loads((a.geometry/'shapes.json').read_text())
    data=[]
    for r in shapes:
        z=np.load(a.geometry/r['file']);data.append(dict(**r,vertices_array=z['vertices'],faces_array=z['faces']))
    prod=json.loads((a.geometry/'production_dt1.json').read_text())
    frozen=json.loads(Path('tests/acceptance/data/ruling20_sdf303_v1.json').read_text())
    dcase=next(r for r in frozen['cases'] if r['case_id']=='Dpad_up')
    names={'A':('a_press','a'),'Guide':('guide_press','guide'),'LB':('left_shoulder_press','left_shoulder'),'Dpad_up':('dpad_vertical','dpad'),'View':('view_press','view'),'Menu':('menu_press','menu')}
    rows=[]
    for scene in ('S','P'):
      for name in (list(names)[:4] if scene=='S' else names):
        joint_name,link_name=names[name]
        if scene=='S':
            btn=protocol.button(name,Path(rec['urdf']))
            m=V2Model(btn,.001,'main',Path(rec['urdf']),adapter,scene_options={'enable_external_forces_every_iteration':True})
            shape=m.link.get_collision_shapes()[0]
            mesh=trimesh.creation.box(extents=2*np.asarray(shape.half_size))
            pose=(m.link.entity.pose*shape.local_pose).to_transformation_matrix()
            vertices=mesh.vertices@pose[:3,:3].T+pose[:3,3]
            current=[dict(link=name,shape=0,vertices_array=vertices,faces_array=mesh.faces)]
            cap=current[0];press=m.press;centre=m.load_point
            axis=np.asarray(m.inertial['source_axis']);helper=np.eye(3)[np.argmin(np.abs(axis))]
            ey=helper-axis*(helper@axis);ey/=np.linalg.norm(ey)
            basis=np.column_stack([axis,ey,np.cross(axis,ey)])
            top=basis.T@np.array([0.,1,0]);lateral=basis.T@np.array([-1.,0,0])
            Tdepth=btn.T if btn.kind=='prismatic' else .01*np.sin(btn.T)
            topverts=vertices;h1=h2=.003;m.close()
        else:
            j=next(j for j in prod['joints'] if j['name']==joint_name)
            parent=next(l for l in prod['links'] if l['name']==j['parent'])
            jp=np.asarray(parent['pose'])@np.asarray(j['pose_parent'])
            press=jp[:3,0].copy();travel=j['limits'][0][1]
            if name=='Dpad_up':press=np.array([0.,0,-1.]);travel=abs(j['limits'][0][0])
            current=data;cap=next(r for r in data if r['link']==link_name)
            xy=None
            if name=='Dpad_up':xy=np.asarray(dcase['plan']['point_m'])-np.asarray(dcase['root_pose'][:3])
            centre,topverts=surface(cap['vertices_array'],cap['faces_array'],press,xy)
            top=np.array([0.,1,0]);lateral=np.array([-1.,0,0])
            Tdepth=travel
            if name=='Dpad_up':
                end=jp[:3,3]+Rotation.from_rotvec(-jp[:3,0]*travel).apply(centre-jp[:3,3])
                Tdepth=float((end-centre)@press)
        press=press/np.linalg.norm(press)
        projection=top-(top@press)*press
        fallback=bool(np.linalg.norm(projection)<.3)
        if fallback:projection=lateral-(lateral@press)*press
        u1=projection/np.linalg.norm(projection);u2=np.cross(press,u1)
        R=np.column_stack([press,u1,u2])@np.column_stack([normal,long,np.cross(normal,long)]).T
        if scene=='P':h1=np.ptp(topverts@u1)/2;h2=np.ptp(topverts@u2)/2
        triangles=[r['vertices_array'][r['faces_array']] for r in current]
        alltri=np.concatenate(triangles)
        for position,offset in [('centre',np.zeros(3)),('off_u1',.5*h1*u1),('off_u2',.5*h2*u2)]:
            point=centre+offset;far=point-press*.2;v=(hv-c)@R.T+far
            hits=np.asarray([sweep(v,hf,t,press) for t in triangles]);first=float(hits.min())
            capidx=next(i for i,r in enumerate(current) if r is cap)
            if not np.isfinite(hits[capidx]):raise RuntimeError('No pressed-cap hit')
            def clearance(t):return distance(v+press*t,hf,alltri)-.0001
            start=brentq(clearance,max(0,first-.01),first-1e-9,xtol=1e-12)
            dcap=float(hits[capidx]-start)
            other=hits.copy();other[capidx]=np.inf;oi=int(other.argmin());dother=float(other[oi]-start)
            row=dict(scene=scene,button=name,position=position,finger='index_distal',press=press.tolist(),u1=u1.tolist(),u2=u2.tolist(),
                fallback=fallback,centre_m=centre.tolist(),target_point_m=point.tolist(),h1_m=float(h1),h2_m=float(h2),
                rotation=R.tolist(),start_origin_m=(far+press*start-R@c).tolist(),start_c_m=(far+press*start).tolist(),
                start_clearance_m=distance(v+press*start,hf,alltri),q_T_depth_m=float(Tdepth),d_cap_m=dcap,
                d_other_m=dother if np.isfinite(dother) else None,
                first_other=dict(link=current[oi]['link'],shape=current[oi]['shape']) if np.isfinite(dother) else None,
                geometric_reach=min(1.,(dother-dcap)/Tdepth),
                start_s_m=-dcap,orientation_error=float(max(np.linalg.norm(R@normal-press),np.linalg.norm(R@long-u1))))
            rows.append(row);save_json(a.output/'placements.json',rows)
            print(scene,name,position,'reach',row['geometric_reach'],'gap',row['start_clearance_m'],flush=True)
    save_json(a.output/'summary.json',dict(placements=len(rows),reach_rows=sum(r['scene']=='P' for r in rows),simulation_steps=0))

if __name__=='__main__':main()
