"""Assemble review sheets and verify parallax for the camera-scoped candidates."""

import argparse
import hashlib
import json
from pathlib import Path
import runpy
import sys

import numpy as np
from PIL import Image

here=Path(__file__).resolve()
sys.path[:0]=[str(here.parents[1]/"r2"),str(here.parents[1]/"r3"),str(here.parents[1]/"r6"),
              str(here.parents[2]/"r2/scripts"),str(here.parents[2]/"r3/scripts"),str(here.parents[2]/"r6/scripts")]
from assemble_r2 import button_crop
from bake_cap import Projection
from inspect_glyphs import KEYS,get_primitives,read_glb
from render_review import VIEWS
previous=here.parents[2]/"r6/scripts/review_outputs.py"
if not previous.is_file():
    previous=here.parents[1]/"r6/review_outputs.py"
make_panel=runpy.run_path(str(previous))["make_panel"]

NAMES={"front":"Camera B","yaw_p30":"Yaw +30°","yaw_m30":"Yaw −30°","pitch_p25":"Pitch +25°",
       "pitch_m15":"Pitch −15°","abxy_front":"ABXY close-up | Front",
       "abxy_yaw_p30":"ABXY close-up | Yaw +30°","whole":"Whole pad | Camera A"}


def read(path):
    with Image.open(path) as im:
        assert im.size==(1600,900),(path,im.size)
        return im.convert("RGB")


def project(points,camera,fov=35):
    zup=points[:,[0,2,1]]*[1,-1,1]
    local=(zup-camera[:3,3])@camera[:3,:3]
    f=450/np.tan(np.radians(fov/2))
    return local[:,:2]*[1,-1]*f/-local[:,2:]+[800,450]


def whole_camera(scale):
    eye=np.asarray([0,-.30,.17])/scale
    forward=-eye/np.linalg.norm(eye)
    right=np.cross(forward,[0,0,1.])
    right/=np.linalg.norm(right)
    up=np.cross(right,forward)
    m=np.eye(4)
    m[:3,:3]=np.column_stack((right,up,-forward))
    m[:3,3]=eye
    return m


def geometry(run,view_info):
    src=json.loads((run/"r3/output/geometry_analysis.json").read_text())
    layers=json.loads((run/"r7/output/A_assets/layers.json").read_text())
    doc,binary=read_glb(Path(src["source_glb"]))
    cameras={k:np.asarray(x) for k,x in view_info["blender_camera_world"].items()}
    boxes={**view_info["button_boxes_xy"],"whole":{}}
    report={}
    for key in KEYS:
        mesh=next(m for m in doc["meshes"] if m["name"].startswith(f"{key} Button_"))
        g=get_primitives(doc,binary,mesh)
        whole=whole_camera(src["mm_per_native_unit"]/1000)
        cap_part=g["BLEND"]
        p=project(cap_part["vertices"][cap_part["faces"]].reshape(-1,3),whole,40)
        boxes["whole"][key]=[p.min(axis=0).tolist(),p.max(axis=0).tolist()]
        record=layers[key]
        top=next(v["colored_up_facing_ids"] for v in src["buttons"][key]["opaque_components"] if v["colored_face_ids"])
        mat=np.column_stack([record["u"],record["v"],record["axis"]])
        opaque,cap=g["OPAQUE"],g["BLEND"]
        origins=opaque["vertices"][opaque["faces"][top]].mean(axis=1).astype(float)
        ray=Projection(cap["vertices"][cap["faces"]],cap["uv"][cap["faces"]],mat)
        xy=origins@mat[:,:2]
        _,_,h=ray.frontmost(xy)
        assert np.isfinite(h).all()
        real=origins
        surface=np.c_[xy,h]@mat.T
        layer=np.c_[xy,np.full(len(xy),record["plane"])]@mat.T
        evidence={}
        for name in ("yaw_p30","yaw_m30"):
            p_surface=project(surface,cameras[name])
            measurement={}
            for label,loc in (("original",real),("virtual_A",layer)):
                delta=project(loc,cameras[name])-p_surface
                measurement[label]={"signed_x_median_px":float(np.median(delta[:,0])),
                                     "distance_median_px":float(np.median(np.linalg.norm(delta,axis=1)))}
            evidence[name]=measurement
        report[key]=evidence
    return boxes,report


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    args=cli.parse_args()
    run=args.run.resolve()
    root=run/"r7/output"
    tiles=root/"tiles"
    views=json.loads((run/"r2/work/views.json").read_text())
    boxes,parallax=geometry(run,views)
    sheets=root/"view_sheets"
    crops=root/"crops"
    sheets.mkdir(exist_ok=True)
    crops.mkdir(exist_ok=True)
    over={"A":[],"B":[]}
    hashes={}
    crop_boxes={}
    for view in VIEWS:
        coords=button_crop(boxes[view])
        crop_boxes[view]=list(map(int,coords))
        ref_path=tiles/f"{view}_cycles.png"
        ref=read(ref_path)
        hashes[ref_path.name]=hashlib.sha256(ref_path.read_bytes()).hexdigest()
        ref_crop=ref.crop(coords)
        ref_crop.save(crops/f"{view}_cycles.png")
        sheet_entries=[]
        crop_entries=[]
        for candidate in ("A","B"):
            short=NAMES[view].replace("ABXY close-up | ","Close ").replace("Whole pad | Camera A","Whole pad")
            over[candidate].append((f"{short} | Cycles",ref_crop))
            for row in ("C3","c"):
                sheet_entries.append(("Cycles | Original R7 · dark background",ref))
                crop_entries.append(("Cycles | Original R7",ref_crop))
                for shader in ("raster","rt"):
                    filename=f"{view}_{candidate}_{row}_{shader}.png"
                    source=tiles/filename
                    tile=read(source)
                    hashes[filename]=hashlib.sha256(source.read_bytes()).hexdigest()
                    short_label=f"{candidate} | {row} | {'RT 4 spp + OIDN' if shader=='rt' else 'Raster'}"
                    label=short_label+" | "+("Warm HDRI background" if row=="C3" else "Neutral HDRI background")
                    sheet_entries.append((label,tile))
                    crop=tile.crop(coords)
                    crop.save(crops/filename)
                    over[candidate].append((short_label,crop))
                    crop_entries.append((short_label,crop))
        make_panel(f"{NAMES[view]} | R-7 camera shader candidates",sheet_entries,sheets/f"{view}_sheet.png",
                   columns=3,tile_size=(640,360))
        if view in {"yaw_m30","yaw_p30","abxy_front","abxy_yaw_p30"}:
            make_panel(f"{NAMES[view]} | ABXY detail",crop_entries,crops/f"{view}_sheet.png",
                       columns=3,tile_size=(330,260),enlarge=True)
    for candidate,entries in over.items():
        make_panel(f"Candidate {candidate} | ABXY across eight views",entries,root/f"overview_{candidate}.png",
                   columns=5,tile_size=(238,196),enlarge=True)
    assert len(hashes)==72
    (root/"render_verification.json").write_text(json.dumps({
        "native_dimensions":[1600,900],"tile_sha256":hashes,"crop_boxes":crop_boxes,
        "parallax_from_surface_projection":parallax},indent=2)+"\n")


if __name__=="__main__":
    main()
