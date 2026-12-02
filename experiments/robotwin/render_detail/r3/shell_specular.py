"""Render the four shell specular scalars with the Task R-2 C3 setup."""

import argparse
from importlib import metadata
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

base = Path(__file__).resolve()
sys.path[:0] = [str(base.parents[1]), str(base.parents[1] / "r2"),
                str(base.parents[2] / "scripts"), str(base.parents[2] / "r2/scripts")]
from render_tile import camera_b, inspect_visual, recheck_gpu
from sapien_views import camera_from_matrix, find_materials

VIEWS = ("front", "yaw_m30", "pitch_p25")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--shader", choices=("default", "rt"), required=True)
    args = parser.parse_args()
    root = args.run.resolve()
    pci = recheck_gpu()
    assert metadata.version("xbox-gamepad-physics") == "0.5.0"
    assert metadata.version("sapien") == "3.0.3+concon.physx5.6.1.a5"
    import sapien
    from xbox_gamepad_physics.resources import load_json_resource
    from xbox_gamepad_physics.robotwin import apply_review_rendering, create_scene, load_into_scene

    shell = json.loads((root / "r3/output/geometry_analysis.json").read_text())["shell_texture_readback"]
    options = {"current": .5, "median": shell["shell_specular_median"],
               "mean": shell["shell_specular_mean"], "zero": 0.}
    reference = json.loads((root / "work/reference.json").read_text())
    approved = json.loads((root / "inputs/approved_render.json").read_text())
    views = json.loads((root / "r2/work/views.json").read_text())["blender_camera_world"]
    manifest = load_json_resource("common", "xbox_one_s", "visual/manifest.json")
    output = root / "r3/output/shell_specular"
    output.mkdir(exist_ok=True)
    apply_review_rendering(shader=args.shader, samples_per_pixel=4, denoiser="oidn")
    pinned = sapien.render.RenderSystem("cuda:0")
    assert pinned.device.pci_string.lower() == pci
    name = "raster" if args.shader == "default" else "rt"
    readbacks = {}
    for label, value in options.items():
        scene = create_scene(timestep=1/240, lighting=False)
        scene.set_ambient_light([0.] * 3)
        scene.set_environment_map(str(root / "work/boiler_room_4k.exr"))
        pad = load_into_scene(scene, sapien.Pose(), fixed_root=True)
        entity, shell_shape, _ = inspect_visual(pad, manifest, sapien.render, root / "output", bake=True)
        front, placement = camera_b(scene, entity, shell_shape, manifest, reference, approved)
        world = np.asarray(placement["world_from_packed_blender"])
        _, material = find_materials(pad, sapien)
        roughness = material.roughness_texture
        assert roughness is not None and not roughness.is_srgb
        assert material.specular == .5
        material.specular = value
        readbacks[label] = {"specular": material.specular, "roughness_scalar": material.roughness,
                            "roughness_texture": roughness.filename, "roughness_texture_srgb": roughness.is_srgb,
                            "metallic_texture": material.metallic_texture.filename, "pci": pci}
        for _ in range(240):
            scene.step()
        for view in VIEWS:
            camera = (front if view == "front" else camera_from_matrix(
                sapien, scene, view, np.asarray(views[view]), world))
            scene.update_render()
            camera.take_picture()
            rgba = camera.get_picture("Color")
            assert np.isfinite(rgba).all()
            rgb = np.clip(rgba[..., :3], 0, 1) * 255
            if name == "rt":
                rgb = np.rint(rgb)
            path = output / f"{view}_{label}_{name}.png"
            Image.fromarray(rgb.astype(np.uint8)).save(path)
            print(path, flush=True)
            if camera is not front:
                scene.remove_camera(camera)
        del front, camera, pad, scene
    assert len({row["roughness_texture"] for row in readbacks.values()}) == 1
    assert len({row["roughness_scalar"] for row in readbacks.values()}) == 1
    (output / f"{name}_material_readbacks.json").write_text(json.dumps(readbacks, indent=2) + "\n")


if __name__ == "__main__":
    main()
