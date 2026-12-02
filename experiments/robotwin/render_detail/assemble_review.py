"""Assemble and verify native-size Task R contact sheets on the GPU node."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

LABELS = {
    "C0": "Package example",
    "C1a": "Boiler Room only",
    "C1b": "Boiler Room + direct lights",
    "C2": "Baked AO + example lights",
    "C3": "Boiler Room only + baked AO",
    "C4": "Boiler Room + direct lights + baked AO",
}
SHADERS = {"raster": "Raster default", "rt4": "RT 4 spp + OIDN"}
HDRI_VARIANTS = {"C1a", "C1b", "C3", "C4"}
CAMERAS = {"A": (1280, 720), "B": (1600, 900)}
APPROVED = "boiler_room_vertical_fov35_strength_1p0_r7.png"
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans"


def native(path, size):
    with Image.open(path) as image:
        assert image.size == size, (path, image.size, size)
        return image.convert("RGB")


def sheets(root):
    out = root / "output"
    bold = ImageFont.truetype(f"{FONT}-Bold.ttf", 30)
    regular = ImageFont.truetype(f"{FONT}.ttf", 23)
    check = {}
    for camera, size in CAMERAS.items():
        width, height = size
        label_height, gutter, border, header = 55, 12, 12, 64
        step = label_height + height + gutter
        rows = len(LABELS) + (camera == "B")
        canvas = Image.new("RGB", (width * 2 + gutter + 2 * border, header + rows * step), "#23272b")
        draw = ImageDraw.Draw(canvas)
        draw.text((border + 10, 13), f"Camera {camera}  |  {width} × {height} per tile", fill="white", font=bold)
        boxes = {}

        def tile(path, x, y, label):
            image = native(path, size)
            assert draw.textlength(label, font=regular) <= width - 20, label
            draw.text((x + 10, y + 12), label, fill="white", font=regular)
            y += label_height
            canvas.paste(image, (x, y))
            boxes[path] = (x, y, x + width, y + height)

        y = header
        if camera == "B":
            ref = root / "inputs" / APPROVED
            tile(ref, (canvas.width - width) // 2, y, "Approved R7 reference  |  Cycles 64 spp + denoising  |  Dark background")
            y += step
        for variant, description in LABELS.items():
            background = "HDRI background (reference is dark)" if variant in HDRI_VARIANTS else "Example background"
            for column, (shader, shader_name) in enumerate(SHADERS.items()):
                tile(out / "tiles" / f"{camera}_{variant}_{shader}.png", border + column * (width + gutter),
                     y, f"{variant}  |  {shader_name}  |  {description}  |  {background}")
            y += step
        path = out / f"camera_{camera}_sheet.png"
        canvas.save(path)
        preview = out / f"camera_{camera}_preview.png"
        canvas.resize((1080, round(canvas.height * 1080 / canvas.width)), Image.Resampling.LANCZOS).save(preview)
        with Image.open(path) as decoded:
            for original, box in boxes.items():
                assert decoded.crop(box).tobytes() == native(original, size).tobytes(), (original, box)
        check[path.name] = {"size": canvas.size, "native_tiles_checked": len(boxes), "preview": preview.name}
    native(out / "tiles/B_C3_rt64.png", CAMERAS["B"])
    return check


def pixel_comparisons(root):
    out = root / "output"
    comparisons = {}
    for camera, size in CAMERAS.items():
        for shader in SHADERS:
            arrays = {variant: np.asarray(native(out / "tiles" / f"{camera}_{variant}_{shader}.png", size))
                      for variant in LABELS}
            baseline = arrays["C0"]
            mask = np.max(np.abs(baseline.astype(np.int16) - baseline[0, 0]), axis=-1) > 5
            for before, after in (("C0", "C1a"), ("C1a", "C1b"), ("C0", "C2"),
                                  ("C1a", "C3"), ("C1b", "C4"), ("C3", "C4")):
                delta = np.abs(arrays[after][mask].astype(np.int16) - arrays[before][mask])
                comparisons[f"{camera} {shader} {before} to {after}"] = difference(delta)
            if camera == "B" and shader == "rt4":
                high = np.asarray(native(out / "tiles/B_C3_rt64.png", size))
                delta = np.abs(high[mask].astype(np.int16) - arrays["C3"][mask])
                comparisons["B C3 RT4 to RT64"] = difference(delta)
    return comparisons


def difference(delta):
    per_pixel = np.max(delta, axis=1)
    return {"baseline_foreground_pixels": len(delta), "mae_255": float(delta.mean()),
            "p95_max_channel_255": float(np.percentile(per_pixel, 95)),
            "pixels_with_max_channel_delta_gt_8": int(np.sum(per_pixel > 8)),
            "percent_with_max_channel_delta_gt_8": float(np.mean(per_pixel > 8) * 100)}


def baseline_station(root):
    station = np.asarray(native(root / "inputs/pkg_example_rt_vs_raster.png", (1450, 600)))
    comparisons = {}
    for shader, panel in (("raster", station[:, 730:]), ("rt4", station[:, :720])):
        tile = np.asarray(native(root / "output/tiles" / f"A_C0_{shader}.png", CAMERAS["A"]))
        center = tile[60:660, 280:1000]
        delta = np.abs(center.astype(np.int16) - panel)
        foreground = np.max(np.abs(panel.astype(np.int16) - panel[0, 0]), axis=-1) > 5
        comparisons[shader] = {
            "exact_rgb_pixel_percent": float(np.mean(np.max(delta, axis=-1) == 0) * 100),
            "full_crop_mae_255": float(delta.mean()),
            **difference(delta[foreground]),
        }
    return comparisons


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    root = args.run
    out = root / "output"
    check = {"sheets": sheets(root), "station_baseline": baseline_station(root),
             "comparisons": pixel_comparisons(root)}
    uploaded = sorted((out / "tiles").glob("*.png"))
    assert len(uploaded) == 25
    check["tile_sha256"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in uploaded}
    (out / "image_verification.json").write_text(json.dumps(check, indent=2) + "\n")


if __name__ == "__main__":
    main()
