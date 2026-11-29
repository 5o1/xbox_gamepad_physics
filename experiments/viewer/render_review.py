"""Viewer review frames through the real viewer server, bridge and Cycles worker.

Run from a checkout root with PYTHONPATH=src. ``render`` starts the viewer
factory for the checkout's selected asset versions and posts the browser's
request for the approved camera and rest part poses. ``compare`` writes a
side-by-side sheet and pixel-difference statistics for two frames.

  python3 experiments/viewer/render_review.py render --blender B --output DIR --name r7
  python3 experiments/viewer/render_review.py compare A.png B.png --labels a b --output S.png
"""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
import threading
import urllib.request

ROOT = Path.cwd()
ASSETS = ROOT / 'assets/xbox_one_s'
IDENTITY = [1., 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


def look_at(position, target, up=(0., 0., 1.)):
    """Quaternion [x, y, z, w] of Three.js camera.lookAt with the viewer's Z-up camera."""
    def normal(v):
        length = math.sqrt(sum(c * c for c in v))
        return [c / length for c in v]
    def cross(a, b):
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    z = normal([p - t for p, t in zip(position, target)])
    x = normal(cross(up, z))
    y = cross(z, x)
    m = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = .5 / math.sqrt(trace + 1)
        return [(m[2][1] - m[1][2]) * s, (m[0][2] - m[2][0]) * s, (m[1][0] - m[0][1]) * s, .25 / s]
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = 2 * math.sqrt(1 + m[0][0] - m[1][1] - m[2][2])
        return [.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s]
    if m[1][1] > m[2][2]:
        s = 2 * math.sqrt(1 + m[1][1] - m[0][0] - m[2][2])
        return [(m[0][1] + m[1][0]) / s, .25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s]
    s = 2 * math.sqrt(1 + m[2][2] - m[0][0] - m[1][1])
    return [(m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, .25 * s, (m[1][0] - m[0][1]) / s]


def render(args):
    from xbox_gamepad_physics.asset_versions import resolve_asset
    from xbox_gamepad_physics.web.server import create_viewer_server
    approved = json.loads((ASSETS / 'approved_render.json').read_text())
    inventory = json.loads((resolve_asset(ASSETS, 'static_visual') / 'inventory.json').read_text())
    camera = approved['camera']
    request = {'size': approved['resolution'],
               'camera': {'position': camera['position'],
                          'quaternion': look_at(camera['position'], camera['target']),
                          'fov': camera['fov_degrees']},
               'parts': {Path(item['file']).stem: IDENTITY for item in inventory['objects']}}
    args.output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as directory:
        server = create_viewer_server(resources=Path(directory) / 'resources', blender=args.blender,
                                      port=0, gpu=args.gpu)
        shell = None
        for line in server.cycles.process.stdout:
            if line.startswith('XGP_SHELL '):
                shell = json.loads(line[len('XGP_SHELL '):])
            if line.startswith('XGP_READY'):
                break
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        url = f'http://127.0.0.1:{server.server_port}'
        try:
            post = urllib.request.Request(url + '/cycles/frame', data=json.dumps(request).encode(),
                                          headers={'Content-Type': 'application/json'}, method='POST')
            with urllib.request.urlopen(post, timeout=1800) as response:
                frame = response.read()
            (args.output / f'{args.name}_approved_camera.png').write_bytes(frame)
            browser = None
            if args.browser_script:
                completed = subprocess.run(
                    ['node', str(args.browser_script), str(args.playwright), url + server.entry_path,
                     str(args.output / f'{args.name}_browser')], capture_output=True, text=True, timeout=1800)
                browser = {'returncode': completed.returncode, 'stdout': completed.stdout[-4000:],
                           'stderr': completed.stderr[-4000:]}
        finally:
            server.shutdown()
            server.server_close()
            server.cycles.close()
            thread.join()
    record = {'name': args.name, 'shell': shell, 'request': request, 'entry': server.entry_path,
              'resource_versions': json.loads((ASSETS / 'resource_versions.json').read_text()),
              'browser': browser}
    (args.output / f'{args.name}_record.json').write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps({'shell': shell, 'browser': browser and browser['returncode']}))


def compare(args):
    import numpy as np
    from PIL import Image, ImageDraw
    def load(path, crop):
        image = Image.open(path).convert('RGB')
        return image.crop(tuple(crop)) if crop else image
    first, second = load(args.first, args.first_crop), load(args.second, args.second_crop)
    if first.size != second.size:
        raise ValueError(f'frame sizes differ: {first.size} {second.size}')
    a, b = np.asarray(first, np.int16), np.asarray(second, np.int16)
    difference = np.abs(a - b).max(axis=2)
    statistics = {'size': list(first.size), 'mean_abs': float(np.abs(a - b).mean()),
                  'p99_max_channel': float(np.percentile(difference, 99)),
                  'fraction_over_8': float((difference > 8).mean()),
                  'fraction_over_32': float((difference > 32).mean())}
    heat = Image.fromarray(np.clip(difference * 4, 0, 255).astype(np.uint8)).convert('RGB')
    width, height = first.size
    sheet = Image.new('RGB', (width * 3, height + 40), '#202020')
    for index, (image, label) in enumerate(((first, args.labels[0]), (second, args.labels[1]),
                                            (heat, 'max-channel |difference| x4'))):
        sheet.paste(image, (width * index, 40))
        ImageDraw.Draw(sheet).text((width * index + 15, 12), label, fill='white')
    sheet.save(args.output)
    print(json.dumps({'sheet': str(args.output), **statistics}))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    first = commands.add_parser('render')
    first.add_argument('--blender', required=True)
    first.add_argument('--output', required=True, type=Path)
    first.add_argument('--name', required=True)
    first.add_argument('--gpu', type=int, default=0)
    first.add_argument('--browser-script', type=Path)
    first.add_argument('--playwright', type=Path, help='Playwright package directory for --browser-script')
    second = commands.add_parser('compare')
    second.add_argument('first', type=Path)
    second.add_argument('second', type=Path)
    second.add_argument('--first-crop', type=int, nargs=4)
    second.add_argument('--second-crop', type=int, nargs=4)
    second.add_argument('--labels', nargs=2, required=True)
    second.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    render(args) if args.command == 'render' else compare(args)


if __name__ == '__main__':
    main()
