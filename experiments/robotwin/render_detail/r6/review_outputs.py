"""Assemble seven comparison sheets, save native button crops and measure parallax."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image,ImageDraw,ImageFont

here=Path(__file__).resolve()
sys.path[:0]=[str(here.parents[1]/"r2"),str(here.parents[2]/"r2/scripts")]
from assemble_r2 import button_crop
from bake_cap import KEYS, MOTION, Projection, get_primitives, read_glb
from render_sapien import VIEWS

CHANNELS=("cycles","C3_raster","C3_rt","c_raster","c_rt")
TITLES={"cycles":"Cycles | R6 candidate", "C3_raster":"Raster | C3 warm HDRI background",
        "C3_rt":"RT | C3 warm HDRI background", "c_raster":"Raster | c neutral HDRI background",
        "c_rt":"RT | c neutral HDRI background"}
NAMES={"front":"Camera B","yaw_p30":"Yaw +30°","yaw_m30":"Yaw −30°",
       "pitch_p25":"Pitch +25°","pitch_m15":"Pitch −15°",
       "abxy_front":"ABXY close-up | Front","abxy_yaw_p30":"ABXY close-up | Yaw +30°"}
CHECK_VIEWS=("yaw_p30","yaw_m30","pitch_p25","abxy_front","abxy_yaw_p30")
FONT=Path("/usr/share/fonts/truetype/dejavu")
FOCAL=450/np.tan(np.radians(35/2))


def font(size,bold=False):
    return ImageFont.truetype(str(FONT/("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")),size)


def read(path):
    with Image.open(path) as image:
        assert image.size==(1600,900),(path,image.size)
        return image.convert("RGB")


def view_point(points,matrix):
    points=points[:,[0,2,1]]*[1,-1,1]
    p=(points-matrix[:3,3])@matrix[:3,:3]
    return p[:,:2]*[1,-1]*FOCAL/-p[:,2:]+[800,450]


def parallax(run, work_views):
    geometry=json.loads((run/"r3/output/geometry_analysis.json").read_text())
    doc,b=read_glb(Path(geometry["source_glb"]))
    axes={j["name"]:j["axis"] for j in json.loads(MOTION.read_text())["joints"]}
    result={}
    for key in KEYS:
        mesh=next(m for m in doc["meshes"] if m["name"].startswith(f"{key} Button_"))
        parts=get_primitives(doc,b,mesh)
        g,c=parts["OPAQUE"],parts["BLEND"]
        indices=next(p["colored_up_facing_ids"] for p in geometry["buttons"][key]["opaque_components"]
                     if p["colored_face_ids"])
        glyph=g["vertices"][g["faces"][indices]].mean(axis=1).astype(float)
        x,y,z=axes[key.lower()+"_press"]
        out=-np.array([x,z,-y])
        out/=np.linalg.norm(out)
        u=np.cross(out,[0.,0.,1.])
        u/=np.linalg.norm(u)
        frame=np.column_stack((u,np.cross(out,u),out))
        cap=Projection(c["vertices"][c["faces"]].astype(float),c["uv"][c["faces"]].astype(float),frame)
        _,_,h=cap.frontmost(glyph@frame[:,:2])
        assert np.isfinite(h).all()
        depth=h-glyph@out
        mapped=glyph+depth[:,None]*out
        row={"press_axis_depth_mm":(np.quantile(depth,[0,.5,1])*geometry["mm_per_native_unit"]).tolist(),
             "samples":len(depth),"screen_separation_px":{}}
        for view in CHECK_VIEWS:
            m=np.array(work_views["blender_camera_world"][view])
            pixels=np.linalg.norm(view_point(glyph,m)-view_point(mapped,m),axis=1)
            row["screen_separation_px"][view]=np.quantile(pixels,[0,.5,1]).tolist()
        result[key]=row
    return result


def make_panel(header, entries, destination, columns=3, tile_size=(800,450), enlarge=False):
    tw,th=tile_size
    pad,header_h,label_h,gap=10,52,40,10
    rows=(len(entries)+columns-1)//columns
    display=Image.new("RGB",(columns*tw+(columns+1)*pad,header_h+rows*(th+label_h+gap)),"#23282f")
    draw=ImageDraw.Draw(display)
    draw.text((pad+7,10),header,font=font(22,True),fill="white")
    for i,(label,img) in enumerate(entries):
        col,row=i%columns,i//columns
        x=pad+col*(tw+pad)
        y=header_h+row*(th+label_h+gap)
        assert draw.textlength(label,font=font(17))<tw-10,label
        draw.text((x+6,y+7),label,font=font(17),fill="white")
        img=img.copy()
        if enlarge and img.width<tw and img.height<th:
            factor=min(tw/img.width,th/img.height)
            img=img.resize((round(img.width*factor),round(img.height*factor)),Image.Resampling.LANCZOS)
        else:
            img.thumbnail((tw,th),Image.Resampling.LANCZOS)
        display.paste(img,(x+(tw-img.width)//2,y+label_h+(th-img.height)//2))
    display.save(destination)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    args=cli.parse_args()
    run=args.run.resolve()
    root=run/"r6/output"
    tiles=root/"tiles"
    panels=root/"view_sheets"
    crops=root/"crops"
    panels.mkdir(exist_ok=True)
    crops.mkdir(exist_ok=True)
    views=json.loads((run/"r2/work/views.json").read_text())
    results={}
    legibility=[]
    for view in VIEWS:
        entries=[]
        for channel in CHANNELS:
            path=tiles/f"{view}_{channel}.png"
            tile=read(path)
            label=TITLES[channel]
            entries.append((label,tile))
            results[path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
        # Reference first, then the four candidate lighting/shader comparisons
        # using two rows with matching columns.
        reference=read(run/"r2/output/tiles"/f"{view}_cycles.png")
        box=button_crop(views["button_boxes_xy"][view])
        short=NAMES[view].replace("ABXY close-up | ","Close ")
        legibility.extend([(f"{short} | R7",reference.crop(box))]+[
            ({"cycles":"Cycles R6","C3_raster":"C3 raster","C3_rt":"C3 RT",
              "c_raster":"c raster","c_rt":"c RT"}[channel],tile.crop(box))
            for channel,(_,tile) in zip(CHANNELS,entries)])
        make_panel(f"{NAMES[view]} | ABXY decal candidate",
                   [("Cycles | R7 reference",reference),entries[0],entries[1],entries[2],entries[3],entries[4]],
                   panels/f"{view}_sheet.png")
        if view in CHECK_VIEWS:
            crop_entries=[("Cycles | R7 reference",reference.crop(box))]
            for channel,(label,tile) in zip(CHANNELS,entries):
                crop=tile.crop(box)
                crop.save(crops/f"{view}_{channel}.png")
                crop_entries.append((label,crop))
            make_panel(f"{NAMES[view]} | ABXY detail",crop_entries,crops/f"{view}_sheet.png",
                       tile_size=(370,310),enlarge=True)
    assert len(results)==35
    make_panel("ABXY legibility across the seven R-2 views",legibility,root/"legibility_overview.png",
               columns=6,tile_size=(240,184),enlarge=True)
    manifest={"native_size":[1600,900],"tile_sha256":results,
              "native_crop_boxes_xyxy":{v:list(map(int,button_crop(views["button_boxes_xy"][v]))) for v in CHECK_VIEWS},
              "parallax":parallax(run,views)}
    (root/"render_verification.json").write_text(json.dumps(manifest,indent=2)+"\n")


if __name__=="__main__":
    main()
