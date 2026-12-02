"""Render the ABXY cap atlas under R-2 C3 and R-4 appearance c."""

import argparse
import hashlib
from importlib import metadata
import json
import os
from pathlib import Path
import sys

import numpy as np
from PIL import Image

here=Path(__file__).resolve()
sys.path[:0]=[str(here.parents[1]),str(here.parents[1]/"r2"),
              str(here.parents[2]/"scripts"),str(here.parents[2]/"r2/scripts")]
from render_tile import camera_b, inspect_visual, recheck_gpu
from sapien_views import camera_from_matrix, find_materials

VIEWS=("front","yaw_p30","yaw_m30","pitch_p25","pitch_m15","abxy_front","abxy_yaw_p30")


def bind_cap_atlas(sapien, pad, candidate):
    caps,_=find_materials(pad,sapien)
    material=caps[0][2].parts[0].material
    cap_paths={shape.filename for _,_,shape in caps}
    seen=set()
    for link in pad.articulation.get_links():
        for body in link.entity.components:
            if isinstance(body,sapien.render.RenderBodyComponent):
                for shape in body.render_shapes:
                    for part in shape.parts:
                        if part.material==material:
                            assert shape.filename in cap_paths, shape.filename
                            seen.add(shape.filename)
    assert seen==cap_paths and len(caps)==4
    src=material.base_color_texture
    assert np.isclose(material.base_color[3],64/255)
    assert material.transmission==0
    original_slots={k:getattr(material,k).filename for k in ("normal_texture","roughness_texture",
                    "metallic_texture","emission_texture")}
    material.base_color_texture=sapien.render.RenderTexture2D(
        str(candidate),mipmap_levels=src.mipmap_levels,filter_mode=src.filter_mode,
        address_mode=src.address_mode,srgb=True)
    assert Path(material.base_color_texture.filename)==candidate
    for k,name in original_slots.items():
        assert getattr(material,k).filename==name
    return {"cap_files":[Path(p).name for p in sorted(seen)],"decal":str(candidate),
            "scalar_alpha":material.base_color[3],"scalar_specular":material.specular,
            "transmission":material.transmission,"original_slots":original_slots}


def capture(scene,camera,shader,exposure):
    camera.set_property("exposure",float(exposure))
    scene.update_render()
    camera.take_picture()
    rgba=camera.get_picture("Color")
    assert np.isfinite(rgba).all()
    rgb=np.clip(rgba[...,:3],0,1)*255
    if shader=="rt":
        rgb=np.rint(rgb)
    return Image.fromarray(rgb.astype(np.uint8))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--shader",choices=("default","rt"),required=True)
    parser.add_argument("--rows",choices=("C3","c"),nargs="+",default=["C3","c"])
    parser.add_argument("--views",choices=VIEWS,nargs="+",default=list(VIEWS))
    args=parser.parse_args()
    run=args.run.resolve()
    pci=recheck_gpu()
    assert metadata.version("sapien")=="3.0.3+concon.physx5.6.1.a5"
    assert metadata.version("xbox-gamepad-physics")=="0.5.0"
    import sapien
    from xbox_gamepad_physics.robotwin import apply_review_rendering,create_scene,load_into_scene
    from xbox_gamepad_physics.resources import load_json_resource

    shader="rt" if args.shader=="rt" else "raster"
    opts=json.loads((run/"r4/output/appearance_authored"/f"{shader}_exposure.json").read_text())
    assets=load_json_resource("common","xbox_one_s","visual/manifest.json")
    root=run/"r6/output"
    candidate=root/"candidate_visual_meshbase/ABXY_cap_decal.png"
    record=json.loads((candidate.parent/"manifest.json").read_text())
    assert hashlib.sha256(candidate.read_bytes()).hexdigest()==record["atlas_sha256"]
    reference=json.loads((run/"work/reference.json").read_text())
    approved=json.loads((run/"inputs/approved_render.json").read_text())
    views=json.loads((run/"r2/work/views.json").read_text())["blender_camera_world"]
    apply_review_rendering(shader=args.shader,samples_per_pixel=4,denoiser="oidn")
    engine=sapien.render.RenderSystem("cuda:0")
    assert engine.device.pci_string.lower()==pci
    result={}
    for row in args.rows:
        scene=create_scene(timestep=1/240,lighting=False)
        scene.set_ambient_light([0.]*3)
        if row=="C3":
            hdri=run/"work/boiler_room_4k.exr"
            expected=approved["hdri_sha256"]
            exposure=1.
        else:
            hdri=run/"r4/work/boiler_room_luminance.exr"
            expected="c463bed9335f03fb6bc401d3eacd664656b64b7d0477afc284d12270a74a695c"
            exposure=opts["exposure"]
        assert hashlib.sha256(hdri.read_bytes()).hexdigest()==expected
        scene.set_environment_map(str(hdri))
        pad=load_into_scene(scene,sapien.Pose(),fixed_root=True)
        entity,shape,_=inspect_visual(pad,assets,sapien.render,run/"output",bake=row=="C3")
        first,placed=camera_b(scene,entity,shape,assets,reference,approved)
        scene.remove_camera(first)
        world=np.asarray(placed["world_from_packed_blender"])
        result[row]={**bind_cap_atlas(sapien,pad,candidate),"exposure":exposure,"hdri_sha256":expected,"pci":pci}
        for _ in range(240):
            scene.step()
        tiles=root/"tiles"
        tiles.mkdir(exist_ok=True)
        for view in args.views:
            camera=camera_from_matrix(sapien,scene,view,np.asarray(views[view]),world)
            output=tiles/f"{view}_{row}_{shader}.png"
            capture(scene,camera,args.shader,exposure).save(output)
            scene.remove_camera(camera)
            print(output,flush=True)
        del pad, scene
    (root/f"{shader}_readback.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__=="__main__":
    main()
