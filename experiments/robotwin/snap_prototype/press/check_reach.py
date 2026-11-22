"""Independent LP comparison of P1 surface sweep distances; no stepping."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from ..run_sapien import save_json
p=argparse.ArgumentParser(description=__doc__)
for k in ('geometry','placements','hull','frames','output'):p.add_argument('--'+k,type=Path,required=True)
a=p.parse_args();rows=json.loads(a.placements.read_text());h=np.load(a.hull);hv=h['vertices']*h['scale'];faces=h['triangles'];results=[]
links={'A':'a','Guide':'guide','LB':'left_shoulder','Dpad_up':'dpad','View':'view','Menu':'menu'}
for row in rows:
 if row['scene']=='S':
  results.append(dict(scene='S',button=row['button'],position=row['position'],analytic_box_cap_distance_m=.0001,observed_m=row['d_cap_m'],error_m=abs(row['d_cap_m']-.0001)));continue
 R=np.asarray(row['rotation']);v=hv@R.T+row['start_origin_m'];direction=np.asarray(row['press'])
 for role,link,shape,expected in [('cap',links[row['button']],0,row['d_cap_m']),('other',row['first_other']['link'],row['first_other']['shape'],row['d_other_m'])]:
  z=np.load(a.geometry/f'{link}_{shape}.npz');tri=z['vertices'][z['faces']]
  contact=v+expected*direction;eps=.001
  keep=np.all(tri.max(axis=1)>=contact.min(axis=0)-eps,axis=1)&np.all(tri.min(axis=1)<=contact.max(axis=0)+eps,axis=1)
  best=np.inf
  for x in tri[keep]:
   # Convex combinations of the original returned hull vertices, with
   # triangle barycentric coordinates. No triangulated hull-plane assumption.
   nv=len(v);matrix=np.column_stack([v.T,-(x[1]-x[0]),-(x[2]-x[0]),direction/1000])*1000
   eq=np.vstack([matrix,np.r_[np.ones(nv),0,0,0]])
   target=np.r_[x[0]*1000,1]
   inequality=np.zeros((1,nv+3));inequality[0,nv:nv+2]=1
   cost=np.zeros(nv+3);cost[-1]=1
   res=linprog(cost,A_ub=inequality,b_ub=[1],A_eq=eq,b_eq=target,
       bounds=[(0,None)]*nv+[(0,1),(0,1),(0,100)],method='highs',
       options={'primal_feasibility_tolerance':1e-10,'dual_feasibility_tolerance':1e-10})
   if res.success:best=min(best,res.x[-1]/1000)
  results.append(dict(scene='P',button=row['button'],position=row['position'],role=role,triangle_candidates=int(keep.sum()),sat_m=expected,lp_m=best,error_m=abs(best-expected)))
save_json(a.output,dict(results=results,max_error_m=max(r['error_m'] for r in results)))
