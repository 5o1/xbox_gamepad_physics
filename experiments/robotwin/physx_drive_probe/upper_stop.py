"""Source-informed discriminator; registration written before stepping."""
import json,sys
from pathlib import Path
from probe import model
out=Path(sys.argv[1]); protocol={'hypothesis':'internal upper-stop clipping contributes to TGS lock; increasing upper limit alone unlocks if supported','uppers_m':[.0004,.004,.04],'same':'TGS dt.004 pos4 vel1 mass.01 k1000 target-.0074 cap10.4 damping2.8; settle1s, scan6s0..12N','onset':'q>1e-7 m 5 consecutive samples'}
(out/'upper_stop_registration.json').write_text(json.dumps(protocol,indent=2));results=[]
for upper in protocol['uppers_m']:
 s,a,j=model({'dt':.004,'pos':4,'vel':1,'tgs':True},upper=upper);j.set_drive_properties(1000,2.8,force_limit=10.4);j.set_drive_target(-.0074)
 for _ in range(250):s.step()
 rows=[];onset=None;streak=0
 for i in range(1501):
  f=12*i/1500;a.set_qf([f]);s.step();q=float(a.get_qpos()[0]);rows.append({'f':f,'q':q,'v':float(a.get_qvel()[0])});streak=streak+1 if q>1e-7 else 0
  if streak==5 and onset is None:onset=rows[-5]['f']
 results.append({'upper_m':upper,'onset_N':onset,'final':rows[-1],'max_q':max(r['q'] for r in rows)})
(out/'upper_stop.json').write_text(json.dumps(results,indent=2));print(json.dumps(results,indent=2))
