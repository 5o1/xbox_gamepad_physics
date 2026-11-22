"""P1 two-view collision-surface figures, CPU rasterization, no physics."""
import argparse,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
p=argparse.ArgumentParser(description=__doc__)
for k in ('geometry','placements','pad','frames','output'):p.add_argument('--'+k,type=Path,required=True)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
rows=json.loads(a.placements.read_text());frame=json.loads(a.frames.read_text())[0]
pad=np.load(a.pad);rubber=pad['vertices'];rubberfaces=pad['faces'];hull=pad['hull_vertices'];hullfaces=pad['hull_faces']
shapes=json.loads((a.geometry/'shapes.json').read_text());data=[]
for s in shapes:
 z=np.load(a.geometry/s['file']);data.append((s['link'],z['vertices'][z['faces']]))
links={'A':'a','Guide':'guide','LB':'left_shoulder','Dpad_up':'dpad','View':'view','Menu':'menu'}
for row in rows:
 if row['scene']!='P' or row['position']!='centre':continue
 R=np.asarray(row['rotation']);origin=np.asarray(row['start_origin_m']);c=np.asarray(row['start_c_m']);target=np.asarray(row['target_point_m'])
 press=np.asarray(row['press']);u1=np.asarray(row['u1']);u2=np.asarray(row['u2'])
 rv=rubber@R.T+origin;hv=hull@R.T+origin
 image=Image.new('RGB',(1600,900),'white');d=ImageDraw.Draw(image)
 d.text((20,12),f"Scene P / {row['button']} / index / centre / start pose; collision surfaces",fill='black')
 d.text((20,32),f"clearance {row['start_clearance_m']*1000:.9f} mm; reach {row['geometric_reach']:.9g}; no dynamics",fill='black')
 for col,(x,y,z,label) in enumerate([(u2,u1,-press,'Along press (pad plane)'),(u2,-press,u1,'Perpendicular to press')]):
  basis=np.column_stack([x,y]);centre=(target+rv.mean(axis=0))/2
  # Same 60 mm square field in both orthogonal panels.
  scale=11000
  def point(v):
   q=(v-centre)@basis*scale
   return (float(400+col*800+q[0]),float(440-q[1]))
  d.text((25+col*800,70),label,fill='black')
  entries=[]
  for link,triangles in data:
   close=np.linalg.norm(triangles.mean(axis=1)-target,axis=1)<.048
   color=(90,180,130) if link==links[row['button']] else (190,197,207) if link=='controller_body' else (155,185,215)
   for tri in triangles[close]:entries.append((float(tri.mean(axis=0)@z),tri,color))
  for tri in rv[rubberfaces]:entries.append((float(tri.mean(axis=0)@z),tri,(230,171,95)))
  for _,tri,color in sorted(entries,key=lambda e:e[0]):
   pts=[point(v) for v in tri]
   if any(45<q[1]<810 and col*800+10<q[0]<col*800+790 for q in pts):d.polygon(pts,fill=color)
  for face in hullfaces:
   pts=[point(v) for v in hv[face]];d.line(pts+[pts[0]],fill=(105,85,70),width=1)
  cp=point(c);d.ellipse((cp[0]-5,cp[1]-5,cp[0]+5,cp[1]+5),fill='red');d.text((cp[0]+9,cp[1]),'c',fill='red')
  base=target-u2*.018+press*.004
  for vec,name,color in [(press,'p = press','red'),(u1,'l = u1','purple')]:
   start=point(base);end=point(base+vec*.009);d.line([start,end],fill=color,width=3);d.text(end,name,fill=color)
  ruler=centre+x*(-.025)+y*(-.03);r0=point(ruler);r1=point(ruler+x*.01);d.line([r0,r1],fill='black',width=2);d.text((r0[0],r0[1]+5),'10 mm',fill='black')
 d.text((20,845),'Orange: rubber pad. Brown wire: loaded index hull. Green: pressed cap. Gray: shell. Blue: other controls.',fill='black')
 d.text((20,867),'Orthographic CPU projections of read-back collision geometry; static review figures, not dynamics or appearance validation.',fill='black')
 image.save(a.output/f"{row['button']}_index_centre.png")
