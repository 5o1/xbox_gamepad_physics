"""Side-by-side, 4:3 gallery crops and difference images of the review renders.

Inputs are the sRGB PNGs written by render_r7.py. The difference images are
|a - b| in 8-bit sRGB levels, max over RGB, multiplied by --gain for visibility.
Repeat renders of the same tree give the renderer's own noise floor.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


def load(path):
    return np.asarray(Image.open(path).convert('RGB')).astype(np.int16)


def labelled(image, text):
    canvas = Image.new('RGB', (image.width, image.height + 40), (255, 255, 255))
    canvas.paste(image, (0, 40))
    ImageDraw.Draw(canvas).text((12, 12), text, fill=(0, 0, 0))
    return canvas


def crop43(image):
    w, h = image.size
    width = h * 4 // 3
    left = (w - width) // 2
    return image.crop((left, 0, left + width, h)).resize((960, 720), Image.LANCZOS)


def stats(a, b):
    d = np.abs(a - b).max(-1)
    return {'mean_abs_levels': float(d.mean()), 'p99_levels': float(np.percentile(d, 99)),
            'max_levels': int(d.max()), 'fraction_over_8_levels': float((d > 8).mean()),
            'fraction_over_24_levels': float((d > 24).mean())}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--gain', type=float, default=4.)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    out = a.root / 'output'
    src = {
        'baseline': out / 'baseline/render_PathTracing/baseline_PathTracing_{v}.png',
        'r7': out / 'r7/render_PathTracing/r7_PathTracing_{v}.png',
        'baseline_repeat': out / 'baseline/render_PathTracing_repeat/baseline_PathTracing_{v}.png',
        'r7_repeat': out / 'r7/render_PathTracing_repeat/r7_PathTracing_{v}.png',
    }
    record = {'gain': a.gain, 'pairs': {}}
    for view in ['full', 'abxy']:
        paths = {k: Path(str(v).format(v=view)) for k, v in src.items() if Path(str(v).format(v=view)).exists()}
        images = {k: Image.open(v).convert('RGB') for k, v in paths.items()}
        for k, image in images.items():
            image.save(a.out / f'{k}_{view}.png')
            crop43(image).save(a.out / f'{k}_{view}_crop43_960x720.png')
        b, r = images['baseline'], images['r7']
        pair = Image.new('RGB', (b.width * 2, b.height + 40), (255, 255, 255))
        pair.paste(labelled(b, 'baseline v0.4.3 assets (Isaac PathTracing)'), (0, 0))
        pair.paste(labelled(r, 'R7 corrected shell (Isaac PathTracing)'), (b.width, 0))
        pair.save(a.out / f'side_by_side_{view}.png')
        arrays = {k: load(v) for k, v in paths.items()}
        for name, (x, y) in {'r7_vs_baseline': ('r7', 'baseline'),
                             'baseline_repeat_vs_baseline': ('baseline_repeat', 'baseline'),
                             'r7_repeat_vs_r7': ('r7_repeat', 'r7')}.items():
            if x in arrays and y in arrays:
                record['pairs'].setdefault(view, {})[name] = stats(arrays[x], arrays[y])
                d = np.abs(arrays[x] - arrays[y]).max(-1).astype(np.float32) * a.gain
                Image.fromarray(np.clip(d, 0, 255).astype(np.uint8)).save(a.out / f'diff_{name}_{view}_x{a.gain:g}.png')
    (a.out / 'render_comparison.json').write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps(record, indent=1))


if __name__ == '__main__':
    main()
