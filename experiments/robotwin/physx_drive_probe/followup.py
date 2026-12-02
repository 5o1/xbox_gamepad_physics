import json,sys
from pathlib import Path
import numpy as np
from probe import model
out=Path(sys.argv[1]); results=[]
base={'dt':.004,'pos':4,'vel':1,'tgs':True}
cases=[]
for dt,tgs in [(.004,True),(.002,True),(.001,True),(.004,False)]: cases.append((f'split_{dt}_{tgs}',dict(base,dt=dt,tgs=tgs),7.4,1000,0,6,10.4))
for mm in [.2,.4,.8,1.6,3.2,7.4]:cases.append((f'slowPGS_{mm}',dict(base,tgs=False),0,7.4/(mm*.001),-mm*.001,24,10.4))
cases.append(('wide_cap',base,0,1000,-.0074,6,100000))
for name,v,pre,k,target,seconds,cap in cases:
 s,a,j=model(v);j.set_drive_properties(k,2.8,force_limit=cap,mode='force');j.set_drive_target(target);a.set_qf([-pre])
 for _ in range(round(1/v['dt'])):s.step()
 n=round(seconds/v['dt']); rows=[];onset=None; streak=0
 for i in range(n+1):
  f=12*i/n;a.set_qf([f-pre]);s.step();q=float(a.get_qpos()[0]); rows.append([i*v['dt'],f,q,float(a.get_qvel()[0])]);streak=streak+1 if q>1e-7 else 0
  if streak==5 and onset is None:onset=rows[-5][1]
 r={'name':name,'variant':v,'preload_N':pre,'k':k,'target':target,'cap':cap,'scan_s':seconds,'onset_N':onset,'final_q':rows[-1][2]};results.append(r);print(json.dumps(r),flush=True)
 np.savetxt(out/(name+'.csv'),rows,delimiter=',',header='time_s,external_N,q_m,qvel_m_s',comments='')
(out/'followup.json').write_text(json.dumps(results,indent=2))
