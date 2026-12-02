"""Assemble native per-view grids and diagnostic figures on the GPU node."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SIZE = (1600, 900)
VIEWS = {
    "front": "Front | Camera B",
    "yaw_p30": "Yaw +30°",
    "yaw_m30": "Yaw −30°",
    "pitch_p25": "Pitch +25°",
    "pitch_m15": "Pitch −15°",
    "abxy_front": "ABXY close-up | Front",
    "abxy_yaw_p30": "ABXY close-up | Yaw +30°",
}
LABELS = {
    "C0": "Example lighting",
    "C3": "Boiler Room + AO",
    "F1": "Source cap specular",
    "F2": "Straight coverage",
    "F3": "Straight coverage + source cap specular",
    "H1": "HDR footprint averaging (raster only)",
}
CAP_PROBES = {
    "cycles": "Cycles | Approved material",
    "C0": "C0 | Example",
    "C3": "C3 | HDRI + AO",
    "cap_ao_off": "Cap AO off",
    "ior_min": "Cap IOR 1.01",
    "roughness_zero": "Cap roughness 0",
    "cap_spec": "Source cap specular 0.04118",
    "alpha_one": "Alpha 1 | Opaque control",
    "no_cap": "Cap hidden | Positive control",
    "coverage": "Straight coverage 64/255",
    "coverage_spec": "Straight coverage + source specular",
    "scaled": "Geometry ×4 | Stock alpha path",
    "coverage_scaled": "Geometry ×4 | Straight coverage",
    "raw": "Stock C3 | 4 spp, OIDN off",
    "coverage_raw": "Straight coverage | 4 spp, OIDN off",
    "raw64": "Stock C3 | 64 spp, OIDN off",
    "coverage_raw64": "Straight coverage | 64 spp, OIDN off",
}
RASTER_PROBES = {
    "C0": "C0 | Example",
    "C3": "C3 | Original HDR EXR",
    "hdr_faces": "HDR | Six half-float faces",
    "unit_exr": "Matched LDR | Half-float EXR",
    "unit_png": "Matched LDR | Raw bytes, sRGB view",
    "unit_ktx": "Matched LDR | UNORM prefilter + encoded KTX",
    "shell_no_normal": "C3 | Shell normal map off",
    "shell_flat_rough": "C3 | Shell roughness flattened",
    "neutral_faces": "HDR | Same face luminance, neutral chroma",
    "H1": "HDR | Solid-angle 4×4 footprint mean",
}

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans"


def font(size, bold=False):
    return ImageFont.truetype(FONT + ("-Bold" if bold else "") + ".ttf", size)


def read(path):
    with Image.open(path) as image:
        assert image.size == SIZE, (path, image.size)
        return image.convert("RGB")


def tile_path(out, view, variant, shader):
    directory = "tiles" if variant in LABELS else "diagnostics"
    return out / directory / f"{view}_{variant}_{shader}.png"


def button_crop(boxes):
    values = np.array(list(boxes.values()))
    margin = 16
    low = np.maximum(np.floor(values[:, 0].min(axis=0)) - margin, 0).astype(int)
    high = np.minimum(np.ceil(values[:, 1].max(axis=0)) + margin, SIZE).astype(int)
    return (*low, *high)


def diagnostics(out, boxes):
    cols = ("front", "abxy_front", "abxy_yaw_p30")
    width, height, head = 420, 286, 52
    panel = Image.new("RGB", (width * len(cols), head + height * len(CAP_PROBES)), "#26292d")
    draw = ImageDraw.Draw(panel)
    for column, view in enumerate(cols):
        draw.text((column * width + 8, 13), VIEWS[view], font=font(20, True), fill="white")
        crop = button_crop(boxes[view])
        for row, (variant, description) in enumerate(CAP_PROBES.items()):
            y = head + row * height
            path = out / "tiles" / f"{view}_cycles.png" if variant == "cycles" else tile_path(out, view, variant, "rt")
            image = read(path).crop(crop)
            image.thumbnail((width - 16, height - 37), Image.Resampling.LANCZOS)
            draw.text((column * width + 8, y + 5), description, font=font(16), fill="white")
            panel.paste(image, (column * width + (width - image.width) // 2, y + 30))
    panel.save(out / "abxy_diagnostics.png")

    width, height = 650, 483
    panel = Image.new("RGB", (width * 2, height * ((len(RASTER_PROBES) + 1) // 2)), "#26292d")
    draw = ImageDraw.Draw(panel)
    for i, (variant, description) in enumerate(RASTER_PROBES.items()):
        x, y = (i % 2) * width, (i // 2) * height
        image = read(tile_path(out, "front", variant, "raster")).crop((335, 165, 1285, 866))
        image.thumbnail((width - 20, height - 34), Image.Resampling.LANCZOS)
        draw.text((x + 10, y + 5), description, font=font(18), fill="white")
        panel.paste(image, (x + (width - image.width) // 2, y + 30))
    panel.save(out / "raster_diagnostics.png")


def make_sheets(out, variants, boxes):
    target = out / "sheets"
    target.mkdir(exist_ok=True)
    width, height = SIZE
    margin, label_h, gap, start = 10, 52, 10, 58
    sheet_width = width * 3 + margin * 2 + gap * 2
    stride = height + label_h + gap
    verification = {}
    for view, title in VIEWS.items():
        sheet = Image.new("RGB", (sheet_width, start + stride * len(variants)), "#26292d")
        draw = ImageDraw.Draw(sheet)
        draw.text((margin + 7, 13), title + "  |  1600 × 900 per tile", font=font(30, True), fill="white")
        tile_regions = []
        for i, variant in enumerate(variants):
            for j, shader in enumerate(("cycles", "raster", "rt")):
                if shader == "cycles":
                    path = out / "tiles" / f"{view}_cycles.png"
                    label = f"{variant}  |  Cycles 64 spp + denoising  |  Shared R7 reference  |  Dark background"
                else:
                    path = tile_path(out, view, variant, shader)
                    background = "Example background" if variant == "C0" else "HDRI background (reference is dark)"
                    renderer = "Raster default" if shader == "raster" else "RT 4 spp + OIDN"
                    description = "C3 control with original HDRI" if variant == "H1" and shader == "rt" else LABELS[variant]
                    label = f"{variant}  |  {renderer}  |  {description}  |  {background}"
                x, y = margin + j * (width + gap), start + i * stride
                image = read(path)
                assert draw.textlength(label, font=font(24)) <= width - 12, label
                draw.text((x + 6, y + 10), label, font=font(24), fill="white")
                sheet.paste(image, (x, y + label_h))
                tile_regions.append((path, (x, y + label_h, x + width, y + label_h + height)))
        full = target / f"{view}_sheet.png"
        preview = target / f"{view}_preview.png"
        sheet.save(full)
        sheet.resize((1440, round(sheet.height * 1440 / sheet.width)), Image.Resampling.LANCZOS).save(preview)
        with Image.open(full) as saved:
            for path, box in tile_regions:
                assert saved.crop(box).tobytes() == read(path).tobytes(), (path, box)
        verification[view] = {"sheet": full.name, "size": list(sheet.size), "native_tiles_checked": len(tile_regions),
                              "preview": preview.name}
    (out / "sheet_verification.json").write_text(json.dumps({
        "sheets": verification,
        "tile_sha256": {item.name: hashlib.sha256(item.read_bytes()).hexdigest()
                        for item in sorted((out / "tiles").glob("*.png"))},
    }, indent=2) + "\n")
    crop_rows = [(view, "cycles", "cycles") for view in VIEWS]
    for view in VIEWS:
        crop_rows.extend((view, v, s) for v in variants for s in ("raster", "rt"))
    width, height = 250, 225
    cols = 1 + 2 * len(variants)
    panel = Image.new("RGB", (width * cols, height * len(VIEWS)), "#26292d")
    draw = ImageDraw.Draw(panel)
    for i, (view, variant, shader) in enumerate(sorted(crop_rows, key=lambda row: (
            list(VIEWS).index(row[0]), -1 if row[1] == "cycles" else variants.index(row[1]), row[2]))):
        x, y = (i % cols) * width, (i // cols) * height
        source = out / "tiles" / f"{view}_cycles.png" if shader == "cycles" else tile_path(out, view, variant, shader)
        crop = read(source).crop(button_crop(boxes[view]))
        crop.thumbnail((width-14, height-32), Image.Resampling.LANCZOS)
        crop = crop.resize((crop.width * 2, crop.height * 2), Image.Resampling.LANCZOS) if crop.width < 105 and crop.height < 80 else crop
        draw.text((x + 7, y + 5), f"{view} | {variant} {shader if shader != 'cycles' else ''}",
                  font=font(15), fill="white")
        panel.paste(crop, (x+(width-crop.width)//2, y+30))
    panel.save(out / "legibility_review.png")


def cutoff_views(out, boxes):
    cols = ("Cycles reference", "Original C3 RT", "Straight coverage, geometry ×4")
    width, height, head = 320, 235, 42
    sheet = Image.new("RGB", (width * len(cols), head + height * len(VIEWS)), "#26292d")
    draw = ImageDraw.Draw(sheet)
    for index, column in enumerate(cols):
        draw.text((index * width + 8, 10), column, font=font(17, True), fill="white")
    for row, (view, title) in enumerate(VIEWS.items()):
        y = head + row * height
        source = [
            out / "tiles" / f"{view}_cycles.png",
            tile_path(out, view, "C3", "rt"),
            tile_path(out, view, "coverage_scaled", "rt"),
        ]
        for column, path in enumerate(source):
            x = width * column
            image = read(path).crop(button_crop(boxes[view]))
            image.thumbnail((width - 14, height - 31), Image.Resampling.LANCZOS)
            draw.text((x + 7, y + 4), title, font=font(15), fill="white")
            sheet.paste(image, (x + (width - image.width) // 2, y + 26))
    sheet.save(out / "cutoff_multiview.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--diagnostics", action="store_true")
    parser.add_argument("--cutoff-check", action="store_true")
    parser.add_argument("--variants", nargs="+", choices=list(LABELS))
    args = parser.parse_args()
    out = args.run / "r2/output"
    boxes = json.loads((args.run / "r2/work/views.json").read_text())["button_boxes_xy"]
    if args.diagnostics:
        diagnostics(out, boxes)
    if args.cutoff_check:
        cutoff_views(out, boxes)
    if args.variants:
        make_sheets(out, args.variants, boxes)


if __name__ == "__main__":
    main()
