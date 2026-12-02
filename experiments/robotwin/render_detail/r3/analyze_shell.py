"""Project the R-2 shell patches across views, measure the sweep and build sheets."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

base = Path(__file__).resolve()
sys.path[:0] = [str(base.parents[1] / "r2"), str(base.parents[2] / "r2/scripts")]
from analyze_probes import CENTER, GRIPS, LUMA, crop, residual
from inspect_glyphs import get_primitives, read_glb
from shell_specular import VIEWS

SIZE = (1600, 900)
OPTIONS = {"current": "Current 0.500000", "median": "Covered median 0.262745",
           "mean": "Covered mean 0.473670", "zero": "Zero 0.000000"}
LABELS = {"front": "Camera B", "yaw_m30": "Yaw −30°", "pitch_p25": "Pitch +25°"}
FONT_DIR = Path("/usr/share/fonts/truetype/dejavu")
FOCAL = 450 / np.tan(np.radians(35/2))


def project_shell_pixel(pixel, camera, triangles):
    # Blender local axes are +X right, +Y up, -Z forward.
    x, y = pixel
    v = camera[:3, :3] @ [(x-800)/FOCAL, (450-y)/FOCAL, -1]
    o = camera[:3, 3]
    a = triangles[:, 0]
    e1, e2 = triangles[:, 1] - a, triangles[:, 2] - a
    cross = np.cross(v, e2)
    det = np.sum(e1*cross, axis=1)
    valid = abs(det) > 1e-12
    inv = np.divide(1, det, out=np.zeros_like(det), where=valid)
    rel = o-a
    u = np.sum(rel*cross, axis=1) * inv
    q = np.cross(rel, e1)
    w = (q@v)*inv
    t = np.sum(e2*q, axis=1)*inv
    hits = t[valid & (u >= 0) & (w >= 0) & (u+w <= 1) & (t > 0)]
    assert hits.size, pixel
    return o + v * hits.min()


def patch_world(box, origin, shell):
    x0, y0, x1, y1 = box
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return np.stack([project_shell_pixel(p, origin, shell) for p in corners])


def project(points, camera):
    local = (points - camera[:3, 3]) @ camera[:3, :3]
    return local[:, :2] * [1, -1] * FOCAL / -local[:, 2:] + [800, 450]


def polygon_pixels(points):
    blank = Image.new("L", SIZE, 0)
    ImageDraw.Draw(blank).polygon([tuple(x) for x in points], fill=1)
    return np.asarray(blank, dtype=bool)


def equivalent_patches(run):
    summary = json.loads((run / "r3/output/geometry_analysis.json").read_text())
    doc, data = read_glb(Path(summary["source_glb"]))
    part = next(m for m in doc["meshes"] if m["name"].startswith("Controller Body_"))
    shell = get_primitives(doc, data, part)["OPAQUE"]
    zup = shell["vertices"][:, [0, 2, 1]] * [1, -1, 1]
    triangles = zup[shell["faces"]]
    cameras = {n: np.asarray(m) for n,m in json.loads((run / "r2/work/views.json").read_text())["blender_camera_world"].items()}
    anchors = [patch_world(box, cameras["front"], triangles) for box in (CENTER, *GRIPS)]
    return {view: [project(p, cameras[view]).tolist() for p in anchors] for view in VIEWS}


def mean_window(a, width):
    z = np.pad(a, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    s = z[width:, width:] - z[width:, :-width] - z[:-width, width:] + z[:-width, :-width]
    return s / width**2


def measure(array, view, polys):
    if view == "front":
        center = crop(array, CENTER).mean(axis=(0, 1))
        samples = np.concatenate([residual(crop(array, box)) for box in GRIPS])
        n = int(np.prod(crop(array, CENTER).shape[:2]))
    else:
        center_mask, *grip_masks = [polygon_pixels(p) for p in polys]
        center = array[center_mask].mean(axis=0)
        n = int(center_mask.sum())
        luma = array @ LUMA
        high = luma[5:-5, 5:-5] - mean_window(luma, 11)
        samples = np.concatenate([high[mean_window(mask.astype(np.float64), 11) == 1] for mask in grip_masks])
    assert n and len(samples) and np.all(np.isfinite(center))
    return {"center_rgb": center.tolist(), "red_minus_blue": float(center[0] - center[2]),
            "grip_residual_std": float(samples.std()), "center_pixels": n, "grip_pixels": len(samples)}


def render_sheet(view, images, path):
    w,h = SIZE
    bold = ImageFont.truetype(str(FONT_DIR / "DejaVuSans-Bold.ttf"), 30)
    label = ImageFont.truetype(str(FONT_DIR / "DejaVuSans.ttf"), 23)
    margin, header, stride, label_h = 12, 63, h+62, 51
    sheet = Image.new("RGB", (2*w + 3*margin, header + len(OPTIONS) * stride), "#23272b")
    draw = ImageDraw.Draw(sheet)
    draw.text((margin+8, 11), f"{LABELS[view]} | Shell specular | 1600 × 900 per tile", font=bold, fill="white")
    bounds = []
    for r, (tag, title) in enumerate(OPTIONS.items()):
        for c, engine in enumerate(("raster", "rt")):
            x,y = margin+c*(w+margin), header+r*stride
            tech = "Raster default" if engine == "raster" else "RT 4 spp + OIDN"
            draw.text((x+7, y+11), f"{title} | {tech} | HDRI background", font=label, fill="white")
            image = images[tag,engine]
            sheet.paste(image, (x,y+label_h))
            bounds.append((image,(x,y+label_h,x+w,y+label_h+h)))
    file = path / f"{view}_sheet.png"
    sheet.save(file)
    sheet.resize((1200, round(sheet.height*1200/sheet.width)), Image.Resampling.LANCZOS).save(
        path / f"{view}_preview.png")
    with Image.open(file) as check:
        for tile, box in bounds:
            assert tile.tobytes() == check.crop(box).tobytes()
    return list(sheet.size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    root = args.run
    path = root / "r3/output/shell_specular"
    polys = equivalent_patches(root)
    metrics, hashes, checks, repro = {}, {}, {}, {}
    for view in VIEWS:
        images = {}
        metrics[view] = {}
        for engine in ("raster", "rt"):
            metrics[view][engine] = {}
            for tag in OPTIONS:
                tile = path / f"{view}_{tag}_{engine}.png"
                img = Image.open(tile).convert("RGB")
                assert img.size == SIZE
                hashes[tile.name] = hashlib.sha256(tile.read_bytes()).hexdigest()
                images[tag,engine] = img
                metrics[view][engine][tag] = measure(np.asarray(img, dtype=np.float64), view, polys[view])
                if tag == "current":
                    earlier = root / "r2/output/tiles" / f"{view}_C3_{engine}.png"
                    repro[tile.name] = tile.read_bytes() == earlier.read_bytes()
        checks[view] = render_sheet(view, images, path)
    result = {"patches_xy": polys, "metrics": metrics, "tile_sha256": hashes,
              "baseline_reproduces_R2_png_bytes": repro, "native_sheet_dimensions": checks}
    (path / "metrics.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
