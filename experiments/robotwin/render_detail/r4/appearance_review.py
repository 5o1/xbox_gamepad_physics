"""Compare and assemble the R-4 exposure and chroma candidates."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

here = Path(__file__).resolve()
sys.path[:0] = [str(here.parents[1] / "r2"), str(here.parents[1] / "r3"),
                str(here.parents[2] / "r2/scripts"), str(here.parents[2] / "r3/scripts")]
from analyze_shell import (CENTER, FONT_DIR, LABELS, LUMA, SIZE,
                           crop, equivalent_patches, get_primitives, measure,
                           polygon_pixels, project, project_shell_pixel, read_glb)
from appearance import VIEWS
from assemble_r2 import button_crop

ROWS = {"C1a":"Native warm HDRI", "a":"Matched exposure", "b":"Neutral HDRI", "c":"Matched exposure + neutral HDRI"}


def controller_controls(run, view_data):
    ref = json.loads((run/"r3/output/geometry_analysis.json").read_text())
    doc, data = read_glb(Path(ref["source_glb"]))
    cameras = {k:np.asarray(m) for k,m in view_data["blender_camera_world"].items()}
    out = {}
    anchors = {"left_stick":((563,332),"Stick_L_"), "dpad":((679,506),"D-Pad_")}
    for channel, (pixel, part) in anchors.items():
        group = next(m for m in doc["meshes"] if m["name"].startswith(part))
        opaque = get_primitives(doc,data,group)["OPAQUE"]
        source = opaque["vertices"][:,[0,2,1]]*[1,-1,1]
        at = project_shell_pixel(pixel,cameras["front"],source[opaque["faces"]])
        out[channel] = {view:project(at[None],cameras[view])[0].tolist() for view in VIEWS}
    return out


def control_luma(array, point):
    x,y=np.rint(point).astype(int)
    return float((array[y-5:y+6,x-5:x+6] @ LUMA).mean())


def save_sheet(view, loaded, directory):
    w,h=SIZE
    margin, label_h, stride, start = 12,54,963,60
    base=Image.new("RGB",(w*3+4*margin,start+stride*len(ROWS)),"#23272b")
    d=ImageDraw.Draw(base)
    regular=ImageFont.truetype(str(FONT_DIR/"DejaVuSans.ttf"),24)
    bold=ImageFont.truetype(str(FONT_DIR/"DejaVuSans-Bold.ttf"),30)
    d.text((22,11),f"{LABELS[view]} | Exposure and HDRI chroma | 1600 × 900 per tile",font=bold,fill="white")
    verified=[]
    for i,(key,desc) in enumerate(ROWS.items()):
        y=start+i*stride
        for j,engine in enumerate(("cycles","raster","rt")):
            x=margin+j*(w+margin)
            if engine=="cycles":
                label="Cycles R7 | Dark reference background"
                tile=loaded["ref","cycles"]
            else:
                name="Raster default" if engine=="raster" else "RT 4 spp + OIDN"
                label=f"{key} | {name} | {desc} | HDRI background"
                tile=loaded[key,engine]
            assert d.textlength(label,font=regular)<w-24
            d.text((x+8,y+10),label,font=regular,fill="white")
            base.paste(tile,(x,y+label_h))
            verified.append((tile,(x,y+label_h,x+w,y+label_h+h)))
    full=directory/f"{view}_sheet.png"
    base.save(full)
    base.resize((1440, round(base.height*1440/base.width)),Image.Resampling.LANCZOS).save(
        directory/f"{view}_preview.png")
    with Image.open(full) as final:
        assert all(final.crop(box).tobytes()==tile.tobytes() for tile,box in verified)
    return {"size":list(base.size),"native_tile_rectangles":len(verified)}


def reference_path(run, view):
    return (run/"inputs/boiler_room_vertical_fov35_strength_1p0_r7.png" if view=="front"
            else run/"r2/output/tiles"/f"{view}_cycles.png")


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    args=cli.parse_args()
    root=args.run
    folder=root/"r4/output/appearance_authored"
    views=json.loads((root/"r2/work/views.json").read_text())
    controls=controller_controls(root,views)
    patches=equivalent_patches(root)
    result={"metrics":{},"projected_shell_polygons":patches,"dark_control_centers_xy":controls,
            "tile_sha256":{},"sheets":{},"front_baseline_matches_R_png_bytes":{}}
    pw,ph=246,215
    leg=Image.new("RGB",(pw*(1+2*len(ROWS)),ph*len(VIEWS)),"#23272b")
    note=ImageDraw.Draw(leg)
    font=ImageFont.truetype(str(FONT_DIR/"DejaVuSans.ttf"),15)
    for i,view in enumerate(VIEWS):
        references=reference_path(root,view)
        locators={("ref","cycles"):references}
        locators.update({(row,s):folder/f"{view}_{row}_{s}.png" for row in ROWS for s in ("raster","rt")})
        result["metrics"][view]={}
        loaded={}
        for j,((row,shader),file) in enumerate(locators.items()):
            pic=Image.open(file).convert("RGB")
            assert pic.size==SIZE
            loaded[row,shader]=pic
            values=np.asarray(pic,dtype=float)
            stats=measure(values,view,patches[view])
            region=(crop(values,CENTER).reshape(-1,3) if view=="front"
                    else values[polygon_pixels(patches[view][0])])
            n=int(np.count_nonzero(np.all(region==255,axis=1)))
            stats["pure_white_count"]=n
            stats["pure_white_fraction"]=n/len(region)
            stats.update({key+"_encoded_luma":control_luma(values, xy[view]) for key,xy in controls.items()})
            result["metrics"][view][f"{row}_{shader}"]=stats
            result["tile_sha256"][file.name]=hashlib.sha256(file.read_bytes()).hexdigest()
            if row=="C1a" and view=="front":
                previous_shader = "rt4" if shader=="rt" else shader
                earlier=root/"output/tiles"/f"B_C1a_{previous_shader}.png"
                result["front_baseline_matches_R_png_bytes"][shader]=file.read_bytes()==earlier.read_bytes()
            btn=pic.crop(button_crop(views["button_boxes_xy"][view]))
            btn.thumbnail((pw-14,ph-28),Image.Resampling.LANCZOS)
            note.text((j*pw+5,i*ph+5),f"{LABELS[view]} | {row} {shader}",font=font,fill="white")
            leg.paste(btn,(j*pw+(pw-btn.width)//2, i*ph+22))
        result["sheets"][view]=save_sheet(view,loaded,folder)
    leg.save(folder/"ABXY_review.png")
    (folder/"metrics.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__=="__main__":
    main()
