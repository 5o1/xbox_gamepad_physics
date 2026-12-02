"""Render individual Task R tiles with the installed v0.5.0 RoboTwin adapter."""

import argparse
import hashlib
from importlib import metadata
import json
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image

VARIANTS = ("C0", "C1a", "C1b", "C2", "C3", "C4")
ENVIRONMENT = {"C1a", "C1b", "C3", "C4"}
AO = {"C2", "C3", "C4"}
CAMERA_A = {"width": 1280, "height": 720, "fovy_degrees": 40, "near": .001,
            "far": 10, "position": [0, -.30, .17], "target": [0, 0, 0]}


def png_name(camera, variant, shader, samples):
    renderer = "raster" if shader == "default" else f"rt{samples}"
    return f"{camera}_{variant}_{renderer}.png"



def camera_b(scene, root_entity, shell_shape, assets, reference, approved):
    """Transfer the Cycles optical axes and center through the actual shell binding."""
    from sapien import Pose

    shell = next(p for p in assets["parts"] if p["source_name"] == "Controller Body")
    assert shell["source_object"] == reference["controller"]["name"]
    world_packed = np.asarray(reference["controller"]["matrix_world"])
    world_exported = np.asarray(shell["source_matrix_world"])
    gltf_from_blender = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
    scale = np.asarray(shell_shape.scale, dtype=np.float64)
    assert np.allclose(scale, assets["meters_per_native_unit"], rtol=3e-7, atol=0)
    root_pose = np.asarray(root_entity.pose.to_transformation_matrix(), dtype=np.float64)
    shape_pose = np.asarray(shell_shape.local_pose.to_transformation_matrix(), dtype=np.float64)
    world_from_packed = (root_pose @ shape_pose @ np.diag([*scale, 1.0])
                         @ gltf_from_blender @ world_exported @ np.linalg.inv(world_packed))
    blender_camera = np.asarray(reference["camera_matrix_world"])
    world_camera = world_from_packed @ blender_camera
    # SAPIEN camera local axes are +X forward, +Y left, +Z up.
    # Blender camera local axes are -Z forward, +X right, +Y up.
    sapien_camera = np.eye(4)
    sapien_camera[:3, 3] = world_camera[:3, 3]
    axes = world_camera[:3, [2, 0, 1]] * [-1, -1, 1]
    sapien_camera[:3, :3] = axes / np.linalg.norm(axes, axis=0)
    assert np.allclose(sapien_camera[:3, :3].T @ sapien_camera[:3, :3], np.eye(3), atol=5e-7)
    assert np.allclose(blender_camera[:3, 3], approved["camera"]["position"], atol=1e-7)
    assert abs(reference["camera_angle_y_degrees"] - 35) < 1e-5
    assert (reference["camera_data"]["shift_x"], reference["camera_data"]["shift_y"]) == (0, 0)
    target = world_from_packed @ [*approved["camera"]["target"], 1]
    assert np.allclose((target[:3] - sapien_camera[:3, 3]) / np.linalg.norm(target[:3] - sapien_camera[:3, 3]),
                       sapien_camera[:3, 0], atol=3e-7)
    camera = scene.add_camera("approved", 1600, 900, math.radians(35), .001, 10.)
    camera.entity.set_pose(Pose(sapien_camera))
    matrices = {"root_pose": root_pose.tolist(), "shell_shape_pose": shape_pose.tolist(),
                "meters_per_native_unit": scale.tolist(), "gltf_from_blender": gltf_from_blender.tolist(),
                "exported_controller_matrix": world_exported.tolist(),
                "world_from_packed_blender": world_from_packed.tolist(),
                "sapien_camera_matrix": sapien_camera.tolist(), "target_confirmation": target[:3].tolist()}
    return camera, matrices


def inspect_visual(pad, manifest, render, output, bake):
    """Verify actual renderer parts against the manifest and optionally edit their texture slots."""
    groups = {group["file"]: group["material"] for part in manifest["parts"] for group in part["groups"]}
    shell = next(part["groups"][0]["file"] for part in manifest["parts"]
                 if part["source_name"] == "Controller Body")
    records = json.loads((output / "materials.json").read_text())["materials"] if bake else None
    textures = {}
    counts = {}
    values = {}
    baked_counts = {}
    shell_shape = None
    root_entity = None
    for link in pad.articulation.get_links():
        for comp in link.entity.components:
            if not isinstance(comp, render.RenderBodyComponent):
                continue
            for shape in comp.render_shapes:
                filename = Path(shape.filename).name
                name = groups.pop(filename)
                if filename == shell:
                    assert link.name == "controller_body"
                    root_entity, shell_shape = link.entity, shape
                for part in shape.parts:
                    material = part.material
                    counts[name] = counts.get(name, 0) + 1
                    values.setdefault(name, set()).add(float(material.specular))
                    if bake:
                        source = material.base_color_texture
                        set_name = records[name]["set"]
                        native = manifest["material_sets"][set_name]["sapien_material"]
                        baked_path = output / records[name]["baked"]
                        if Path(source.filename) != baked_path:
                            original = Path(native["textures"]["base_color_texture"]).name
                            assert Path(source.filename).name == original, (name, source.filename, original)
                            if set_name not in textures:
                                textures[set_name] = render.RenderTexture2D(
                                    str(baked_path), mipmap_levels=source.mipmap_levels,
                                    filter_mode=source.filter_mode, address_mode=source.address_mode, srgb=True)
                            material.base_color_texture = textures[set_name]
                        assert Path(material.base_color_texture.filename) == baked_path
                        baked_counts[name] = baked_counts.get(name, 0) + 1
    assert not groups and shell_shape is not None and root_entity is not None
    return root_entity, shell_shape, {"shapes_by_material": counts,
                                      "baked_shapes_by_material": baked_counts,
                                      "live_specular_by_material": {k: sorted(v) for k, v in values.items()}}


def recheck_gpu():
    import subprocess
    import xml.etree.ElementTree as ET

    smi = ["nvidia-smi", "-i", os.environ["CUDA_VISIBLE_DEVICES"]]
    snapshot = ET.fromstring(subprocess.check_output([*smi, "-q", "-x"], text=True))
    gpu, = snapshot.findall("gpu")
    expected_pci = gpu.findtext("pci/pci_bus_id").lower()
    for process in gpu.findall("processes/process_info"):
        if (os.environ.get("TASK_R_ALLOW_SYSTEM_XORG") == "1"
                and process.findtext("type") == "G"
                and process.findtext("process_name") == "/usr/lib/xorg/Xorg"):
            continue
        raise SystemExit(f"Selected GPU has a listed process: {ET.tostring(process, encoding='unicode')}")
    return expected_pci.replace("00000000:", "0000:")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument("--variant", choices=VARIANTS, required=True)
    parser.add_argument("--shader", choices=("default", "rt"), required=True)
    parser.add_argument("--camera", choices=("A", "B"), nargs="+", required=True)
    parser.add_argument("--spp", type=int, default=4)
    args = parser.parse_args()
    assert args.spp == 4 or (args.spp == 64 and (args.variant, args.shader, args.camera) == ("C3", "rt", ["B"]))
    assert metadata.version("xbox-gamepad-physics") == "0.5.0"
    version = metadata.version("sapien")
    if version != "3.0.3+concon.physx5.6.1.a5":
        raise SystemExit(f"CRITICAL GATE 2: imported SAPIEN distribution version {version}")
    root = args.run.resolve()
    reference = json.loads((root / "work/reference.json").read_text())
    approved = json.loads((root / "inputs/approved_render.json").read_text())
    hdri = root / "work" / reference["hdri"]["name"]
    if hashlib.sha256(hdri.read_bytes()).hexdigest() != approved["hdri_sha256"]:
        raise SystemExit("CRITICAL GATE 1: packed HDRI hash changed")
    expected_pci = recheck_gpu()

    import sapien
    from xbox_gamepad_physics.examples.scene import create_camera, take_picture
    from xbox_gamepad_physics.resources import load_json_resource
    from xbox_gamepad_physics.robotwin import apply_review_rendering, create_scene, load_into_scene

    assert sapien.__version__ == version
    assets = load_json_resource("common", "xbox_one_s", "visual/manifest.json")
    apply_review_rendering(shader=args.shader, samples_per_pixel=args.spp, denoiser="oidn")
    # Pin the process-wide renderer before create_scene obtains the same engine.
    pinned_renderer = sapien.render.RenderSystem("cuda:0")
    lights = args.variant not in {"C1a", "C3"}
    scene = create_scene(timestep=1/240, lighting=lights)
    device = scene.render_system.device
    assert device.pci_string.lower() == expected_pci and device.cuda_id == 0, (device, expected_pci)
    assert pinned_renderer.device.pci_string == device.pci_string
    if args.variant in ENVIRONMENT:
        scene.set_ambient_light([0, 0, 0])
        scene.set_environment_map(str(hdri))
    pad = load_into_scene(scene, sapien.Pose([0, 0, 0], [1, 0, 0, 0]), fixed_root=True)
    output = root / "output"
    root_entity, shell_shape, materials = inspect_visual(
        pad, assets, sapien.render, output, args.variant in AO)
    cameras = {}
    matrices = None
    if "A" in args.camera:
        cameras["A"] = create_camera(scene, CAMERA_A)
    if "B" in args.camera:
        cameras["B"], matrices = camera_b(scene, root_entity, shell_shape, assets, reference, approved)
    for _ in range(240):
        scene.step()
    (output / "tiles").mkdir(exist_ok=True)
    for label, camera in cameras.items():
        filename = png_name(label, args.variant, args.shader, args.spp)
        path = output / "tiles" / filename
        if args.shader == "default":
            # Exact RGB quantization of the reviewer raster probe.
            scene.update_render()
            camera.take_picture()
            rgba = camera.get_picture("Color")
            assert np.all(np.isfinite(rgba)), "Non-finite raster output"
            rgb = (np.clip(rgba[..., :3], 0, 1) * 255).astype(np.uint8)
            Image.fromarray(rgb).save(path)
        else:
            take_picture(scene, camera, path)
        print(f"Saved {path}", flush=True)
    evidence = {"variant": args.variant, "shader": args.shader, "spp": args.spp, "sapien": version,
                "gpu": {"visible": os.environ["CUDA_VISIBLE_DEVICES"], "pci": device.pci_string},
                "ambient": scene.render_system.ambient_light.tolist(),
                "lights": [type(light).__name__ for light in scene.render_system.lights],
                "environment": args.variant in ENVIRONMENT, "camera_B": matrices, **materials}
    (root / "work" / f"{args.variant}_{args.shader}_{args.spp}_{''.join(args.camera)}.json").write_text(
        json.dumps(evidence, indent=2) + "\n")
    print(json.dumps(evidence, indent=2), flush=True)


if __name__ == "__main__":
    main()
