"""Fit native per-shader exposure to the approved Camera B saturation count."""

import argparse
import hashlib
from importlib import metadata
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

here = Path(__file__).resolve()
sys.path[:0] = [str(here.parents[1]), str(here.parents[1] / "r2"), str(here.parents[1] / "r3"),
                str(here.parents[2] / "scripts"), str(here.parents[2] / "r2/scripts"),
                str(here.parents[2] / "r3/scripts")]
from render_tile import camera_b, inspect_visual, recheck_gpu
from sapien_views import camera_from_matrix, find_materials
from shell_specular import VIEWS
from analyze_probes import CENTER


def saturation(pixels):
    x0,y0,x1,y1 = CENTER
    return int(np.all(pixels[y0:y1,x0:x1] == 255, axis=2).sum())


def capture(scene, camera, shader, exposure):
    camera.set_property("exposure", float(exposure))
    scene.update_render()
    camera.take_picture()
    rgba = camera.get_picture("Color")
    assert np.all(np.isfinite(rgba))
    rgb = np.clip(rgba[..., :3], 0, 1) * 255
    if shader == "rt":
        rgb = np.rint(rgb)
    return rgb.astype(np.uint8)


def fit(probe, target):
    tries = []
    def sample(gain):
        observed = probe(gain)
        tries.append({"exposure": gain, "pure_white_pixels": observed})
        return observed

    base = sample(1.)
    if base == target:
        return 1., tries
    lo = hi = 1.
    if base < target:
        while True:
            hi *= 2
            if sample(hi) >= target:
                break
            if hi >= 16:
                raise RuntimeError(f"Native exposure could not bracket target above 1: {tries}")
    else:
        while True:
            lo /= 2
            if sample(lo) <= target:
                break
            if lo <= 1/16:
                raise RuntimeError(f"Native exposure could not bracket target below 1: {tries}")
    for _ in range(18):
        middle = (lo+hi)/2
        n = sample(middle)
        if n == target:
            return middle, tries
        if n > target:
            hi = middle
        else:
            lo = middle
    best = min(tries, key=lambda item: (abs(item["pure_white_pixels"]-target), abs(item["exposure"]-1)))
    return best["exposure"], tries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--shader", choices=("default","rt"), required=True)
    args = parser.parse_args()
    root = args.run.resolve()
    pci = recheck_gpu()
    assert metadata.version("xbox-gamepad-physics") == "0.5.0"
    assert metadata.version("sapien") == "3.0.3+concon.physx5.6.1.a5"
    import sapien
    from xbox_gamepad_physics.resources import load_json_resource
    from xbox_gamepad_physics.robotwin import apply_review_rendering, create_scene, load_into_scene

    out = root / "r4/output/appearance_authored"
    out.mkdir(exist_ok=True)
    reference = json.loads((root / "work/reference.json").read_text())
    approved = json.loads((root / "inputs/approved_render.json").read_text())
    ref = root / "inputs/boiler_room_vertical_fov35_strength_1p0_r7.png"
    hdri = root / "work/boiler_room_4k.exr"
    assert hashlib.sha256(ref.read_bytes()).hexdigest() == approved["current_reference"]["sha256"]
    assert hashlib.sha256(hdri.read_bytes()).hexdigest() == approved["hdri_sha256"]
    target = saturation(np.asarray(Image.open(ref).convert("RGB")))
    views = json.loads((root / "r2/work/views.json").read_text())["blender_camera_world"]
    manifest = load_json_resource("common","xbox_one_s","visual/manifest.json")
    apply_review_rendering(shader=args.shader, samples_per_pixel=4, denoiser="oidn")
    pinned = sapien.render.RenderSystem("cuda:0")
    assert pinned.device.pci_string.lower() == pci
    engine = "raster" if args.shader == "default" else "rt"
    records = {}
    for environment in ("warm","neutral"):
        scene = create_scene(timestep=1/240, lighting=False)
        scene.set_ambient_light([0.]*3)
        scene.set_environment_map(str(hdri if environment == "warm" else root/"r4/work/boiler_room_luminance.exr"))
        pad = load_into_scene(scene, sapien.Pose(), fixed_root=True)
        entity, shape, _ = inspect_visual(pad, manifest, sapien.render, root/"output", bake=False)
        camera, position = camera_b(scene, entity, shape, manifest, reference, approved)
        scene.remove_camera(camera)
        transform = np.asarray(position["world_from_packed_blender"])
        _, mat = find_materials(pad, sapien)
        assert mat.specular == .5 and mat.roughness == 1 and not mat.roughness_texture.is_srgb
        for _ in range(240):
            scene.step()

        def draw(view, gain):
            camera = camera_from_matrix(sapien, scene, view, np.asarray(views[view]), transform)
            img = capture(scene, camera, args.shader, gain)
            scene.remove_camera(camera)
            return img
        if environment == "warm":
            gain, log = fit(lambda exposure: saturation(draw("front",exposure)), target)
            records = {"shader": args.shader,"device_pci": pci,"target_count":target,"exposure":gain,
                       "target_pixels":(CENTER[3]-CENTER[1])*(CENTER[2]-CENTER[0]),"attempts":log}
            print(engine,"calibrated",gain,log, flush=True)
        labels = ("C1a","a") if environment == "warm" else ("b","c")
        for label, g in zip(labels,(1.,gain)):
            for view in VIEWS:
                image = draw(view, g)
                if label == "a" and view == "front":
                    records["verified_count"] = saturation(image)
                dest = out / f"{view}_{label}_{engine}.png"
                Image.fromarray(image).save(dest)
                print(dest,flush=True)
        del pad, scene
    (out / f"{engine}_exposure.json").write_text(json.dumps(records,indent=2)+"\n")


if __name__ == "__main__":
    main()
