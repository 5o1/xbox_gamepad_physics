"""Compare B's bench and example frames with their stock controls."""

from pathlib import Path
import json
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

root=Path(sys.argv[1])/"r7/output/bench"
font=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",19)
bold=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",24)
names=("example_1m","example_3m","bench_1m","bench_3m")
scale=32.
report={}
panel=Image.new("RGB",(2436,4*505+65),"#242a32")
draw=ImageDraw.Draw(panel)
draw.text((16,12),"Candidate B | Stock, shorter secondary cutoff, maximum RGB difference (0–32)",font=bold,fill="white")


def stats(d):
    if not d.size:
        return None
    peak=d.max(axis=1)
    return {"pixels":len(d),"mae_per_rgb_level":float(d.mean()),"p95_max_channel":float(np.percentile(peak,95)),
            "max_channel_difference":int(peak.max()),"pixels_max_diff_gt_8":int((peak>8).sum()),
            "pixels_max_diff_gt_16":int((peak>16).sum())}


for row,name in enumerate(names):
    images=[Image.open(root/f"{name}_{suffix}.png").convert("RGB") for suffix in ("stock","B")]
    a,b=(np.asarray(x,dtype=np.int16) for x in images)
    delta=np.abs(a-b)
    maximum=delta.max(axis=2)
    heat=np.clip(maximum/scale,0,1)[...,None]*np.array([255,120,40])[None,None,:]
    image=Image.fromarray(np.rint(heat).astype(np.uint8))
    image.save(root/f"{name}_difference.png")
    record={"frame":stats(delta.reshape(-1,3))}
    if name.startswith("bench"):
        codes=np.asarray(Image.open(root/f"{name}_surface_mask.png"))
        for value,surface in ((1,"table"),(2,"box")):
            exact=codes==value
            sums=np.pad(exact.astype(np.int32),((1,0),(1,0))).cumsum(0).cumsum(1)
            k=11
            area=sums[k:,k:]-sums[:-k,k:]-sums[k:,:-k]+sums[:-k,:-k]
            record[surface+"_interior"]=stats(delta[5:-5,5:-5][area==k*k])
    report[name]=record
    for column,(label,comparison) in enumerate(zip(("Stock 1 mm","B 0.01 mm","Difference"),[*images,image])):
        x,y=12+column*808,65+row*505
        draw.text((x,y+7),f"{name.replace('_',' ')} | {label}",font=font,fill="white")
        panel.paste(comparison.resize((800,450),Image.Resampling.LANCZOS),(x,y+38))
panel.save(root/"comparison.png")
(root/"diff_metrics.json").write_text(json.dumps({"heatmap_max_rgb_level":scale,"metrics":report},indent=2)+"\n")
print(json.dumps(report,indent=2))
