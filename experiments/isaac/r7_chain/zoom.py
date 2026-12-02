"""Zoomed baseline | R7 | diff strips of named regions of the review renders.

Regions are pixel boxes (left, top, right, bottom) in the native render resolution,
chosen by eye from the difference image; output is upscaled by --scale (nearest).
"""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

REGIONS = {
    'full': {'guide': (740, 180, 890, 300), 'lower_inner_edge': (560, 600, 1060, 720),
             'left_grip_edge': (330, 560, 560, 900), 'left_stick': (480, 250, 660, 420),
             'shell_face_right': (1000, 430, 1250, 640), 'top_edge_left': (480, 170, 760, 280)},
    'abxy': {'y_button': (380, 40, 840, 380), 'shell_lower_left': (0, 560, 600, 900)},
}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dir', type=Path, required=True, help='renders_compare directory')
    p.add_argument('--scale', type=int, default=3)
    p.add_argument('--gain', type=float, default=4.)
    a = p.parse_args()
    out = a.dir / 'zoom'
    out.mkdir(exist_ok=True)
    record = {}
    for view, regions in REGIONS.items():
        b = Image.open(a.dir / f'baseline_{view}.png').convert('RGB')
        r = Image.open(a.dir / f'r7_{view}.png').convert('RGB')
        rep = Image.open(a.dir / f'baseline_repeat_{view}.png').convert('RGB')
        for name, box in regions.items():
            cb, cr, cp = b.crop(box), r.crop(box), rep.crop(box)
            d = np.abs(np.asarray(cr, np.int16) - np.asarray(cb, np.int16)).max(-1)
            n = np.abs(np.asarray(cp, np.int16) - np.asarray(cb, np.int16)).max(-1)
            diff = Image.fromarray(np.clip(d * a.gain, 0, 255).astype(np.uint8)).convert('RGB')
            w, h = cb.size
            strip = Image.new('RGB', (3 * w + 8, h), (255, 0, 255))
            for i, im in enumerate((cb, cr, diff)):
                strip.paste(im, (i * (w + 4), 0))
            strip = strip.resize((strip.width * a.scale, strip.height * a.scale), Image.NEAREST)
            strip.save(out / f'{view}_{name}_baseline_r7_diffx{a.gain:g}.png')
            record[f'{view}/{name}'] = {'box': box, 'r7_vs_baseline_mean': float(d.mean()), 'r7_vs_baseline_max': int(d.max()),
                                        'repeat_vs_baseline_mean': float(n.mean()), 'repeat_vs_baseline_max': int(n.max())}
    (out / 'zoom.json').write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps(record, indent=1))


if __name__ == '__main__':
    main()
