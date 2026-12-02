"""Render the a5 R-7 camera-scoped candidates and B's stock controls."""

import argparse
from importlib import metadata
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

here=Path(__file__).resolve()
sys.path[:0]=[str(here.parents[1]),str(here.parents[1]/"r2"),
              str(here.parents[2]/"scripts"),str(here.parents[2]/"r2/scripts")]
from render_tile import camera_b, inspect_visual, recheck_gpu

VIEWS=("front","yaw_p30","yaw_m30","pitch_p25","pitch_m15","abxy_front","abxy_yaw_p30","whole")


def take(scene,camera,shader,exposure):
    camera.set_property("exposure",float(exposure))
    scene.update_render()
    camera.take_picture()
    rgb=np.clip(camera.get_picture("Color")[...,:3],0,1)*255
    assert np.isfinite(rgb).all()
    if shader=="rt":
        rgb=np.rint(rgb)
    return Image.fromarray(rgb.astype(np.uint8))


def make_shape(sapien,scene,name,pos,half,color,roughness):
    entity=sapien.Entity()
    entity.name=name
    mat=sapien.render.RenderMaterial(base_color=[*color,1],roughness=roughness,specular=.5)
    entity.add_component(sapien.render.RenderBodyComponent().attach(sapien.render.RenderShapeBox(half,mat)))
    entity.pose=sapien.Pose(pos)
    scene.add_entity(entity)
    return entity


def add_camera(scene,name,size,fov,pack):
    if pack is None:
        return scene.add_camera(name,*size,np.radians(fov),.001,10)
    import sapien
    mount=sapien.Entity()
    camera=sapien.render.RenderCameraComponent(*size,str(pack))
    camera.set_fovy(np.radians(fov),compute_x=True)
    camera.near=.001
    camera.far=10
    mount.add_component(camera)
    scene.add_entity(mount)
    mount.name=name
    camera.name=name
    return camera


def bench(sapien,root,pack):
    from xbox_gamepad_physics.examples.scene import look_at
    from xbox_gamepad_physics.robotwin import create_scene,load_into_scene

    out=root/"bench"
    out.mkdir(exist_ok=True)
    then={}
    for fixture in ("example","bench"):
        scene=create_scene(timestep=1/240)
        surfaces={}
        offset=[0,0,0]
        if fixture=="bench":
            surfaces["table"]=make_shape(sapien,scene,"table",[0,0,-.035],[.70,.49,.035],[.53,.55,.57],.43)
            surfaces["box"]=make_shape(sapien,scene,"box",[.28,.21,.20],[.22,.18,.20],[.67,.63,.56],.29)
            offset=[-.12,-.11,.035]
        pad=load_into_scene(scene,sapien.Pose(offset),fixed_root=True)
        for _ in range(240): scene.step()
        target=np.array([0.,0.,0. if fixture=="example" else .10])
        v=np.array([0.,-.30,.17])
        v/=np.linalg.norm(v)
        for distance in (1,3):
            frame=f"{fixture}_{distance}m"
            for setting,shader_pack in (("stock",None),("B",pack)):
                camera=add_camera(scene,frame,(1280,720),40,shader_pack)
                camera.entity.set_pose(look_at(target+v*distance,target))
                take(scene,camera,"rt",1).save(out/f"{frame}_{setting}.png")
                if setting=="stock" and surfaces:
                    seg=camera.get_picture("Segmentation")
                    assert seg.shape[-1]>=2
                    i=np.zeros(seg.shape[:2],np.uint8)
                    for code,surface in enumerate(surfaces.values(),1):
                        i[seg[...,1]==surface.get_per_scene_id()]=code
                    Image.fromarray(i).save(out/f"{frame}_surface_mask.png")
                    then[frame]={n:int((i==j).sum()) for j,n in enumerate(surfaces,1)}
                scene.remove_camera(camera)
                print(frame,setting,flush=True)
        del pad,scene
    (out/"surface_pixels.json").write_text(json.dumps(then,indent=2)+"\n")


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    cli.add_argument("--candidate",choices=("A","B"),required=True)
    cli.add_argument("--shader",choices=("default","rt"),required=True)
    cli.add_argument("--views",nargs="+",choices=VIEWS,default=list(VIEWS))
    cli.add_argument("--rows",nargs="+",choices=("C3","c"),default=["C3","c"])
    cli.add_argument("--bench-only",action="store_true")
    args=cli.parse_args()
    run=args.run.resolve()
    pci=recheck_gpu()
    assert metadata.version("sapien")=="3.0.3+concon.physx5.6.1.a5"
    assert metadata.version("xbox-gamepad-physics")=="0.5.0"
    import sapien
    from xbox_gamepad_physics.examples.scene import look_at
    from xbox_gamepad_physics.robotwin import apply_review_rendering,create_scene,load_into_scene
    from xbox_gamepad_physics.resources import load_json_resource
    apply_review_rendering(shader=args.shader,samples_per_pixel=4,denoiser="oidn")
    pinned=sapien.render.RenderSystem("cuda:0")
    assert pinned.device.pci_string.lower()==pci
    engine="rt" if args.shader=="rt" else "raster"
    root=run/"r7/output"
    pack=root/"shader_packs"/f"{args.candidate}_{engine}"
    if args.candidate=="B" and engine=="raster":
        pack=None
    if args.bench_only:
        assert args.candidate=="B" and engine=="rt"
        bench(sapien,root,pack)
        return
    views=json.loads((run/"r2/work/views.json").read_text())["blender_camera_world"]
    attrs=load_json_resource("common","xbox_one_s","visual/manifest.json")
    approvals=json.loads((run/"inputs/approved_render.json").read_text())
    reference=json.loads((run/"work/reference.json").read_text())
    r4=json.loads((run/"r4/output/appearance_authored"/f"{engine}_exposure.json").read_text())
    tiles=root/"tiles"
    tiles.mkdir(exist_ok=True)
    records={}
    for row in args.rows:
        scene=create_scene(timestep=1/240,lighting=False)
        scene.set_ambient_light([0,0,0])
        env=run/("work/boiler_room_4k.exr" if row=="C3" else "r4/work/boiler_room_luminance.exr")
        scene.set_environment_map(str(env))
        exposure=1. if row=="C3" else r4["exposure"]
        pad=load_into_scene(scene,sapien.Pose(),fixed_root=True)
        link,shape,_=inspect_visual(pad,attrs,sapien.render,run/"output",bake=row=="C3")
        c0,geometry=camera_b(scene,link,shape,attrs,reference,approvals)
        scene.remove_camera(c0)
        world=np.asarray(geometry["world_from_packed_blender"])
        if args.candidate=="A":
            from layer_assets import attach_layers
            records[row]=attach_layers(sapien,pad,run)
        for _ in range(240): scene.step()
        for view in args.views:
            camera=add_camera(scene,view,(1600,900),40 if view=="whole" else 35,pack)
            if view=="whole":
                pose=look_at([0,-.30,.17],[0,0,0])
            else:
                m=world@np.asarray(views[view])
                directions=m[:3,[2,0,1]]*[-1,-1,1]
                pose_form=np.eye(4)
                pose_form[:3,:3]=directions/np.linalg.norm(directions,axis=0)
                pose_form[:3,3]=m[:3,3]
                pose=sapien.Pose(pose_form)
            camera.entity.set_pose(pose)
            path=tiles/f"{view}_{args.candidate}_{row}_{engine}.png"
            take(scene,camera,args.shader,exposure).save(path)
            scene.remove_camera(camera)
            print(path,flush=True)
        del pad,scene
    (root/f"{args.candidate}_{engine}_readback.json").write_text(json.dumps({
        "custom_directory":str(pack) if pack else None,"physical_pci":pci,"layers":records},indent=2)+"\n")


if __name__=="__main__":
    main()
