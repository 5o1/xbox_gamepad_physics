"""Plot Y's exact cap clearance and the first shell contact along its move."""

import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from inner_translation import get_primitives, read_glb, triangle_distances

run = Path(sys.argv[1])
out = run / "r4/output"
facts = json.loads((run/"r3/output/geometry_analysis.json").read_text())
motion = json.loads((out/"inner_translation.json").read_text())["per_key"]["Y"]
doc, binary = read_glb(Path(facts["source_glb"]))
model = next(m for m in doc["meshes"] if m["name"].startswith("Y Button_"))
g = get_primitives(doc,binary,model)
opaque, cap = (g[k]["vertices"][g[k]["faces"]]*facts["mm_per_native_unit"] for k in ("OPAQUE","BLEND"))
axis=np.asarray(motion["press_axis_gltf"])
stop=motion["translation_mm"]
first=motion["conflict_verification"]["first_contact_mm"]
x=np.linspace(0,stop,120)
f=[triangle_distances(opaque+t*axis,cap).min() for t in x]
im=Image.new("RGB",(1120,550),"#f6f8fc")
d=ImageDraw.Draw(im)
fonts=Path("/usr/share/fonts/truetype/dejavu")
title=ImageFont.truetype(str(fonts/"DejaVuSans-Bold.ttf"),28)
body=ImageFont.truetype(str(fonts/"DejaVuSans.ttf"),19)
d.text((42,21),"Y button | Shell contact precedes cap clearance",font=title,fill="#17263d")
d.text((42,65),"Exact distance from the complete opaque inner part to the fixed cap",font=body,fill="#405372")
left,right,top,bottom=112,1040,130,438
px=lambda t:left+(right-left)*t/stop
py=lambda t:bottom-(bottom-top)*t/1.14
d.rectangle([px(first),top,right,bottom],fill="#ffebe9")
d.rectangle([left,top,right,bottom],outline="#aab9cc",width=2)
d.line([left,py(1.01),right,py(1.01)],fill="#47546e",width=2)
d.text((left+16,top-27),"1.01 mm clearance target",font=body,fill="#47546e")
d.line([px(first),top,px(first),bottom],fill="#a93225",width=3)
d.text((left+300,top+8),f"First shell contact at {first:.3f} mm of travel",font=body,fill="#a93225")
d.line([(px(t),py(value)) for t,value in zip(x,f)],fill="#1862a1",width=4,joint="curve")
d.ellipse([right-5,py(f[-1])-5,right+5,py(f[-1])+5],fill="#1862a1")
d.text((right-380,py(f[-1])+62),f"Target reached at {stop:.3f} mm of travel",font=body,fill="#1862a1")
d.text((left,bottom+13),"0 mm",font=body,fill="#405372")
d.text((486,bottom+13),"Inward travel",font=body,fill="#405372")
d.text((right-98,bottom+13),f"{stop:.3f} mm",font=body,fill="#405372")
d.text((42,502),"Red shading marks offsets whose path has crossed the shell-contact gate.",font=body,fill="#405372")
im.save(out/"Y_shell_gate.png")
