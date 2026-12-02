"""Prove absolute-path raster/RT shader loading and cap-local flags on each wheel."""

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import sapien


def replace(path, old, new):
    text=path.read_text()
    assert text.count(old)==1,(path,old,text.count(old))
    path.write_text(text.replace(old,new))


def packs(folder):
    stock=Path(sapien.__file__).parent/"vulkan_shader"
    shutil.copytree(stock/"common",folder/"common",dirs_exist_ok=True)
    for name,source in (("raster", "default"),("rgen","rt"),("rt","rt")):
        shutil.copytree(stock/source,folder/name,dirs_exist_ok=True)
    frag=folder/"raster/gbuffer1.frag"
    replace(frag,"outLighting = vec4(color, albedo.a);",
            "outLighting = materialBuffer.emission.a < -2.0 ? vec4(1,0,1,1) : vec4(color, albedo.a);")
    for name in ("rt","rgen"):
        replace(folder/name/"camera.rgen","radiance /= spp;",
                "radiance /= spp;\n  radiance.r += 0.125;")
    replace(folder/"rt/camera.rchit","ray.attenuation = attenuation;",
            """ray.attenuation = attenuation;
  if (mat.emission.a < -2.0) {
    ray.radiance = vec3(1,0,1);
    ray.attenuation = vec3(0);
  }""")
    replace(folder/"rt/camera.rmiss","ray.albedo = ray.radiance;",
            "ray.radiance = vec3(0.03,0.4,0.04);\n  ray.albedo = ray.radiance;")


def capture(engine, shader):
    sapien.render.set_camera_shader_dir(str(shader))
    scene=sapien.Scene([sapien.physx.PhysxCpuSystem(),sapien.render.RenderSystem()])
    scene.set_ambient_light([.2,.2,.2])
    for y,flag in ((.65,False),(-.65,True)):
        entity=sapien.Entity()
        m=sapien.render.RenderMaterial(base_color=[.4,.4,.4,.66],roughness=.6,
                                      emission=[0,0,0,-3 if flag else 0])
        assert m.emission[3]==(-3 if flag else 0)
        shape=sapien.render.RenderShapeBox([.2,.31,.31],m)
        entity.add_component(sapien.render.RenderBodyComponent().attach(shape))
        entity.pose=sapien.Pose([2,y,0])
        scene.add_entity(entity)
    camera=scene.add_camera("probe",256,128,np.radians(50),.001,10)
    assert engine.device.pci_string==scene.render_system.device.pci_string
    scene.update_render()
    camera.take_picture()
    color=np.clip(camera.get_picture("Color")[...,:3],0,1)
    assert np.isfinite(color).all()
    def mean(x,y):
        return color[y-3:y+4,x-3:x+4].mean(axis=(0,1)).tolist()
    return {"background":mean(128,24),"unmarked":mean(82,64),"flagged":mean(174,64)}


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    cli.add_argument("tag")
    args=cli.parse_args()
    folder=args.output/args.tag
    folder.mkdir(parents=True,exist_ok=True)
    gpu,=ET.fromstring(subprocess.check_output(
        ["nvidia-smi","-i",os.environ["CUDA_VISIBLE_DEVICES"],"-q","-x"],text=True)).findall("gpu")
    assert all(p.findtext("type")=="G" and p.findtext("process_name")=="/usr/lib/xorg/Xorg"
               for p in gpu.findall("processes/process_info"))
    pci=gpu.findtext("pci/pci_bus_id").lower().replace("00000000:","0000:")
    packs(folder)
    sapien.render.set_ray_tracing_samples_per_pixel(4)
    sapien.render.set_ray_tracing_denoiser("none")
    engine=sapien.render.RenderSystem("cuda:0")
    assert engine.device.pci_string.lower()==pci
    probes={}
    for label,shader in (("stock_raster","default"),("custom_raster",folder/"raster"),
                         ("stock_rt","rt"),("rgen_only",folder/"rgen"),("custom_rt",folder/"rt")):
        probes[label]=capture(engine,shader)
        print(label,probes[label],flush=True)
    raster=probes["custom_raster"]
    stock=probes["stock_raster"]
    assert np.allclose(raster["unmarked"],stock["unmarked"],atol=.006)
    assert raster["flagged"][0]>.9 and raster["flagged"][2]>.9 and raster["flagged"][1]<.08
    for region in ("background","unmarked","flagged"):
        before,after=probes["stock_rt"][region],probes["rgen_only"][region]
        assert after[0]>before[0]+.04 and np.allclose(before[1:],after[1:],atol=.015),(region,before,after)
    full=probes["custom_rt"]
    assert full["background"][1]>full["background"][0]+.12 and full["background"][1]>full["background"][2]+.25
    assert full["flagged"][0]>.9 and full["flagged"][2]>.9 and full["flagged"][1]<.08
    assert full["unmarked"][1]>.08 and full["unmarked"][2]<.9
    evidence={"version":sapien.__version__,"package_file":sapien.__file__,"pci":pci,
              "marker":"negative emission strength, read by custom shader only","probes":probes,"passed":True}
    (args.output/f"{args.tag}.json").write_text(json.dumps(evidence,indent=2)+"\n")


if __name__=="__main__":
    main()
