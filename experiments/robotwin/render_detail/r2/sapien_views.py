"""Render R-2 baselines, single-factor probes and source-based candidates."""

import argparse
import hashlib
from importlib import metadata
import json
import math
import os
from pathlib import Path
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from render_tile import camera_b, inspect_visual, recheck_gpu

MASK = 64 / 255
CAP_SPECULAR = .5 * (21 / 255)
FACE_IDS = ("px", "nx", "py", "ny", "pz", "nz")
ABXY_STEMS = ("A_Button", "B_Button", "X_Button", "Y_Button")
CAP_PROBES = {"ior_min", "roughness_zero", "cap_spec", "alpha_one", "no_cap", "coverage",
              "coverage_spec", "cap_ao_off", "scaled", "coverage_scaled", "raw", "coverage_raw",
              "raw64", "coverage_raw64"}
ENV_PROBES = {"hdr_faces", "neutral_faces", "unit_exr", "unit_png", "unit_ktx"}
SHELL_PROBES = {"shell_no_normal", "shell_flat_rough"}
CANDIDATES = {"F1", "F2", "F3", "H1"}
VARIANTS = {"C0", "C3", *CAP_PROBES, *ENV_PROBES, *SHELL_PROBES, *CANDIDATES}


def find_materials(pad, sapien):
    caps = []
    shell = None
    for link in pad.articulation.get_links():
        for body in link.entity.components:
            if not isinstance(body, sapien.render.RenderBodyComponent):
                continue
            for shape in body.render_shapes:
                name = Path(shape.filename).name
                if name[3:].startswith("Controller_Body"):
                    shell = shape.parts[0].material
                if name[3:].startswith(ABXY_STEMS) and name.endswith("material_0_BLEND.gltf"):
                    caps.append((link.entity, body, shape))
    assert len(caps) == 4 and shell is not None
    return caps, shell


def read_material(material):
    return {
        "base_color": list(material.base_color),
        "base_color_texture": material.base_color_texture.filename,
        "transmission": material.transmission,
        "ior": material.ior,
        "roughness_constant": material.roughness,
        "roughness_texture": material.roughness_texture.filename if material.roughness_texture is not None else None,
        "specular": material.specular,
    }


def split_caps(sapien, caps, visibility):
    for entity, original, cap in caps:
        assert len(original.render_shapes) == 2
        replacement = sapien.render.RenderBodyComponent()
        cap_body = sapien.render.RenderBodyComponent()
        for shape in original.render_shapes:
            target = cap_body if shape == cap else replacement
            target.attach(shape.clone())
        assert len(replacement.render_shapes) == len(cap_body.render_shapes) == 1
        entity.remove_component(original)
        cap_body.visibility = visibility
        entity.add_component(replacement)
        entity.add_component(cap_body)
        assert math.isclose(cap_body.visibility, visibility, abs_tol=1e-7)


def opaque_cap_texture(sapien, material, dst):
    original = material.base_color_texture
    if not dst.exists():
        with Image.open(original.filename) as png:
            alpha_override = png.convert("RGBA")
        alpha_override.putalpha(255)
        alpha_override.save(dst)
    material.base_color_texture = sapien.render.RenderTexture2D(
        str(dst), mipmap_levels=original.mipmap_levels, filter_mode=original.filter_mode,
        address_mode=original.address_mode, srgb=True)


def inspect_patch(sapien, pad, variant, shader, run):
    work = run / "r2/work"
    caps, shell = find_materials(pad, sapien)
    material = caps[0][2].parts[0].material
    assert all(cap.parts[0].material == material for _, _, cap in caps)
    orig = read_material(material)
    assert orig["transmission"] == 0 and math.isclose(orig["base_color"][3], MASK, abs_tol=1e-7)
    if variant in {"cap_spec", "coverage_spec", "F1", "F3"}:
        material.specular = CAP_SPECULAR
    if variant == "ior_min":
        material.ior = 1.01
    if variant == "roughness_zero":
        material.roughness_texture = None
        material.roughness = 0
    if variant == "cap_ao_off":
        resources = Path(os.environ["XBOX_GAMEPAD_PHYSICS_RESOURCES"])
        rec = json.loads((resources / "common/xbox_one_s/visual/manifest.json").read_text())
        original = material.base_color_texture
        path = rec["material_sets"]["material_0"]["sapien_material"]["textures"]["base_color_texture"]
        material.base_color_texture = sapien.render.RenderTexture2D(
            str(resources / "common/xbox_one_s/visual" / path),
            mipmap_levels=original.mipmap_levels, filter_mode=original.filter_mode,
            address_mode=original.address_mode, srgb=True)
    coverage = variant in {"coverage", "coverage_spec", "coverage_scaled", "coverage_raw",
                           "coverage_raw64", "F2", "F3"} and shader == "rt"
    if variant == "alpha_one" or coverage:
        opaque_cap_texture(sapien, material, work / "cap_a255.png")
    if coverage:
        split_caps(sapien, caps, MASK)
    if variant == "no_cap":
        split_caps(sapien, caps, 0.)
    if variant == "shell_no_normal":
        shell.normal_texture = None
    if variant == "shell_flat_rough":
        atlas = np.asarray(Image.open(shell.roughness_texture.filename))
        if atlas.ndim > 2:
            atlas = atlas[..., 0]
        shell.roughness = float(np.median(atlas)) / 255
        shell.roughness_texture = None
    return {"cap_before": orig, "cap_after": read_material(material),
            "cap_visibility": MASK if coverage else (0 if variant == "no_cap" else 1),
            "shell_roughness_constant": shell.roughness,
            "shell_normal_texture": shell.normal_texture.filename if shell.normal_texture is not None else None}


def env(scene, run, variant, shader):
    root = run / "r2/work/env"
    if variant == "unit_ktx":
        scene.set_environment_map(str(root / "unit_gamma.ktx"))
    elif variant == "H1" and shader == "default":
        scene.set_environment_map(str(root / "boiler_room_footprint4.exr"))
    elif variant in ENV_PROBES:
        prefix, suffix = variant.split("_")
        if suffix == "faces":
            suffix = "exr"
        scene.set_environment_map_from_files(*(str(root / f"{prefix}_{face}.{suffix}") for face in FACE_IDS))
        if variant == "unit_png":
            scene.render_system.cubemap.export(str(root / "unit_raw.ktx"))
    else:
        scene.set_environment_map(str(run / "work/boiler_room_4k.exr"))


def camera_from_matrix(sapien, scene, view, matrix, world_from_blender):
    target = world_from_blender @ matrix
    axes = target[:3, [2, 0, 1]] * [-1, -1, 1]
    pose = np.eye(4)
    pose[:3, :3] = axes / np.linalg.norm(axes, axis=0)
    pose[:3, 3] = target[:3, 3]
    camera = scene.add_camera(view, 1600, 900, math.radians(35), .001, 10.)
    camera.entity.set_pose(sapien.Pose(pose))
    return camera


def scale_scene_geometry(sapien, scene, pad, factor):
    """Uniformly scale render geometry for the dimensionful RT ray cutoff probe."""
    for link in pad.articulation.get_links():
        pose = link.entity.pose
        entity = sapien.Entity()
        entity.pose = sapien.Pose(pose.p * factor, pose.q)
        for original in link.entity.components:
            if not isinstance(original, sapien.render.RenderBodyComponent):
                continue
            body = sapien.render.RenderBodyComponent()
            body.visibility = original.visibility
            for shape in original.render_shapes:
                shape_pose = shape.local_pose
                scaled = sapien.render.RenderShapeTriangleMesh(
                    shape.filename, scale=shape.scale * factor, material=shape.material)
                scaled.local_pose = sapien.Pose(shape_pose.p * factor, shape_pose.q)
                body.attach(scaled)
            entity.add_component(body)
            link.entity.remove_component(original)
        scene.add_entity(entity)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument("--variants", nargs="+", choices=sorted(VARIANTS), required=True)
    parser.add_argument("--shader", choices=("default", "rt"), required=True)
    parser.add_argument("--views", nargs="+", required=True)
    args = parser.parse_args()
    run = args.run.resolve()
    expected_pci = recheck_gpu()
    assert metadata.version("xbox-gamepad-physics") == "0.5.0"
    assert metadata.version("sapien") == "3.0.3+concon.physx5.6.1.a5"
    import sapien
    from xbox_gamepad_physics.resources import load_json_resource
    from xbox_gamepad_physics.robotwin import apply_review_rendering, create_scene, load_into_scene

    reference = json.loads((run / "work/reference.json").read_text())
    approved = json.loads((run / "inputs/approved_render.json").read_text())
    hdri = run / "work/boiler_room_4k.exr"
    assert hashlib.sha256(hdri.read_bytes()).hexdigest() == approved["hdri_sha256"]
    views = json.loads((run / "r2/work/views.json").read_text())["blender_camera_world"]
    assets = load_json_resource("common", "xbox_one_s", "visual/manifest.json")
    apply_review_rendering(shader=args.shader, samples_per_pixel=4, denoiser="oidn")
    pinned = sapien.render.RenderSystem("cuda:0")
    assert pinned.device.pci_string.lower() == expected_pci
    for variant in args.variants:
        raw = "raw" in variant and variant in CAP_PROBES
        apply_review_rendering(shader=args.shader, samples_per_pixel=64 if variant.endswith("raw64") else 4,
                               denoiser="none" if raw else "oidn")
        scene = create_scene(timestep=1/240, lighting=variant == "C0")
        if variant != "C0":
            scene.set_ambient_light([0, 0, 0])
            env(scene, run, variant, args.shader)
        pad = load_into_scene(scene, sapien.Pose(), fixed_root=True)
        root, shell_shape, _ = inspect_visual(pad, assets, sapien.render, run / "output", variant != "C0")
        front, matrices = camera_b(scene, root, shell_shape, assets, reference, approved)
        transform = np.asarray(matrices["world_from_packed_blender"])
        properties = inspect_patch(sapien, pad, variant, args.shader, run)
        for _ in range(240):
            scene.step()
        factor = 4 if variant in {"scaled", "coverage_scaled"} else 1
        if factor != 1:
            scale_scene_geometry(sapien, scene, pad, factor)
            transform[:3, :] *= factor
        directory = "tiles" if variant in {"C0", "C3", *CANDIDATES} else "diagnostics"
        out = run / "r2/output" / directory
        out.mkdir(exist_ok=True)
        suffix = "raster" if args.shader == "default" else "rt"
        for view in args.views:
            cam = (front if view == "front" and factor == 1
                   else camera_from_matrix(sapien, scene, view, np.asarray(views[view]), transform))
            scene.update_render()
            cam.take_picture()
            rgba = cam.get_picture("Color")
            assert np.all(np.isfinite(rgba))
            rgb = np.clip(rgba[..., :3], 0, 1) * 255
            if args.shader == "rt":
                rgb = np.rint(rgb)
            dest = out / f"{view}_{variant}_{suffix}.png"
            Image.fromarray(rgb.astype(np.uint8)).save(dest)
            print(f"Saved {dest}", flush=True)
            if cam is not front:
                scene.remove_camera(cam)
        (run / "r2/work" / f"{variant}_{suffix}.json").write_text(json.dumps(properties, indent=2) + "\n")
        del front, cam, pad, scene


if __name__ == "__main__":
    main()
