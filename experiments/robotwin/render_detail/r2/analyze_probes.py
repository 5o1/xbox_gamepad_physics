"""Measure fixed image regions for the R-2 single-factor controls."""

import argparse
import json
from pathlib import Path

import numpy as np

from assemble_r2 import CAP_PROBES, RASTER_PROBES, read, tile_path

LUMA = np.array([.2126, .7152, .0722])
GRIPS = ((420, 550, 480, 730), (1140, 545, 1200, 720))
CENTER = (780, 400, 835, 580)


def crop(array, box):
    x0, y0, x1, y1 = box
    return array[y0:y1, x0:x1]


def residual(pixels):
    luma = pixels @ LUMA
    radius = 5
    extended = np.pad(luma, radius, mode="reflect")
    integrated = np.pad(extended, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    edge = 2 * radius + 1
    local = (integrated[edge:, edge:] - integrated[edge:, :-edge]
             - integrated[:-edge, edge:] + integrated[:-edge, :-edge]) / edge**2
    return (luma - local)[radius:-radius, radius:-radius].ravel()


def raster_statistics(out):
    pixels = {name: np.asarray(read(tile_path(out, "front", name, "raster")), dtype=np.float32)
              for name in RASTER_PROBES}
    stats = {}
    for name, array in pixels.items():
        channel_means = crop(array, CENTER).mean(axis=(0, 1)).tolist()
        std = np.concatenate([residual(crop(array, box)) for box in GRIPS]).std()
        stats[name] = {"center_rgb": channel_means, "red_minus_blue": channel_means[0] - channel_means[2],
                       "grip_residual_std_255": float(std)}

    left, right = pixels["unit_exr"], pixels["unit_ktx"]
    image_difference = np.abs(left - right)
    stats["matched_pair"] = {
        "full_frame_rgb_mae": float(image_difference.mean()),
        "center_rgb_mae": float(crop(image_difference, CENTER).mean()),
        "grip_rgb_mae": float(np.concatenate([crop(image_difference, box).ravel() for box in GRIPS]).mean()),
        "full_frame_percent_max_channel_gt8": float((image_difference.max(axis=-1) > 8).mean() * 100),
    }
    baseline = pixels["C0"]
    object_pixels = np.max(np.abs(baseline - baseline[0, 0]), axis=2) > 5
    stats["matched_pair"]["object_rgb_mae"] = float(image_difference[object_pixels].mean())
    return stats


def cap_statistics(out, boxes):
    scores = {}
    for view in ("front", "abxy_front", "abxy_yaw_p30"):
        low, high = boxes[view]["A"]
        area = [*np.floor(low).astype(int), *np.ceil(high).astype(int)]
        scores[view] = {}
        for name in CAP_PROBES:
            p = out / "tiles" / f"{view}_cycles.png" if name == "cycles" else tile_path(out, view, name, "rt")
            values = crop(np.asarray(read(p), dtype=np.float32), area)
            green = np.maximum(values[..., 1] - np.maximum(values[..., 0], values[..., 2]), 0)
            scores[view][name] = float(green.mean())
    return scores


def cycles_gate(run, out):
    approved = run / "inputs/boiler_room_vertical_fov35_strength_1p0_r7.png"
    actual = out / "tiles/front_cycles.png"
    delta = np.abs(np.asarray(read(approved), dtype=np.int16) - np.asarray(read(actual), dtype=np.int16))
    maximum = delta.max(axis=2)
    evidence = {"shape": list(delta.shape), "mae_255": float(delta.mean()), "max_channel": int(maximum.max()),
                "pixels_gt8": int((maximum > 8).sum()), "exact_rgb_pixels": int((maximum == 0).sum())}
    (out / "cycles_gate.json").write_text(json.dumps(evidence, indent=2) + "\n")
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--gate-only", action="store_true")
    args = parser.parse_args()
    out = args.run / "r2/output"
    if args.gate_only:
        print(json.dumps(cycles_gate(args.run, out), indent=2))
        return
    boxes = json.loads((args.run / "r2/work/views.json").read_text())["button_boxes_xy"]
    result = {"raster_fixed_patches": raster_statistics(out), "A_green_excess_255": cap_statistics(out, boxes)}
    (out / "probe_metrics.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
