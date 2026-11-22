"""Two-view projection of the failed thumb support-point gate; no physics."""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--data',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
rows=json.loads((a.data/'pad_frames.json').read_text())
a.output.mkdir(parents=True,exist_ok=True)
for row in rows:
    name=row['finger']; data=np.load(a.data/f'{name}_pad.npz')
    normal=np.asarray(row['p']); long=np.asarray(row['l']); side=np.cross(normal,long)
    image=Image.new('RGB',(1200,660),'white'); d=ImageDraw.Draw(image)
    d.text((20,12),f"{name}: support-to-rubber distance {row['pad_distance_m']*1000:.6f} mm; limit 0.5 mm",fill='black')
    for col,(x,y,label) in enumerate([(side,long,'Along p (pad plane)'),(normal,long,'Perpendicular to p')]):
        basis=np.column_stack([x,y]); verts=data['vertices']@basis*1000; hull=data['hull_vertices']@basis*1000
        low=np.minimum(verts.min(axis=0),hull.min(axis=0)); high=np.maximum(verts.max(axis=0),hull.max(axis=0))
        scale=450/max(high-low); center=(low+high)/2
        def screen(v):
            z=(v-center)*scale
            return (float(300+col*600+z[0]),float(335-z[1]))
        d.text((30+col*600,50),label,fill='black')
        for face in data['faces']:
            points=[screen(v) for v in verts[face]]
            d.polygon(points,fill=(185,215,190))
        for face in data['hull_faces']:
            points=[screen(v) for v in hull[face]]
            d.line(points+[points[0]],fill=(130,140,155),width=1)
        for key,color in [('c_m','red'),('closest_pad_m','blue')]:
            pt=screen(np.asarray(row[key])@basis*1000)
            d.ellipse((pt[0]-5,pt[1]-5,pt[0]+5,pt[1]+5),fill=color)
            d.text((pt[0]+8,pt[1]),key,fill=color)
        for key,color in [('p','red'),('l','purple')]:
            origin=np.asarray(row['area_centroid_m']); tip=origin+np.asarray(row[key])*.008
            start=screen(origin@basis*1000); end=screen(tip@basis*1000)
            d.line([start,end],fill=color,width=3); d.text(end,key,fill=color)
    d.text((20,625),'Green: rubber triangles. Gray: read-back collision hull. Diagnostic only; no cap, placement or reach claim.',fill='black')
    image.save(a.output/f'{name}_gate.png')
