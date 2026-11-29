"""Blender boundary test: the viewer's Cycles worker renders the selected shell.

The real viewer factory starts the worker for the checkout's selected asset
versions; a second worker starts without a shell source. Each renders one
tiny frame. Set XGP_BLENDER to a Blender 4.5 executable.
"""
import json
import os
from pathlib import Path
import re
import struct
import tempfile
import unittest

from xbox_gamepad_physics.asset_versions import AssetVersions, resolve_asset, selected_source
from xbox_gamepad_physics.web import server as viewer_server
from xbox_gamepad_physics.web.cycles_bridge import CyclesBridge

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/xbox_one_s'
SHELL_PREFIX = 'Controller Body'


def glb_shell(path):
    data = path.read_bytes()
    length = struct.unpack_from('<I', data, 12)[0]
    document = json.loads(data[20:20 + length])
    mesh = next(m for m in document['meshes'] if m['name'].startswith(SHELL_PREFIX))
    primitives = mesh['primitives']
    return {'vertices': sum(document['accessors'][p['attributes']['POSITION']]['count'] for p in primitives),
            'materials': sorted({document['materials'][p['material']]['name'] for p in primitives})}


def ready(bridge):
    """Read worker start-up output; return its shell record and the transcript."""
    shell, transcript = None, []
    for line in bridge.process.stdout:
        transcript.append(line.rstrip())
        if line.startswith('XGP_SHELL '):
            shell = json.loads(line[len('XGP_SHELL '):])
        if line.startswith('XGP_READY'):
            return shell, transcript
    return None, transcript


def tiny_frame(bridge):
    inventory = json.loads((resolve_asset(ASSETS, 'static_visual') / 'inventory.json').read_text())
    camera = json.loads((ASSETS / 'approved_render.json').read_text())['camera']
    identity = [1., 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    return bridge.render({
        'size': [16, 9],
        'camera': {'position': camera['position'], 'quaternion': [0, 0, 0, 1], 'fov': camera['fov_degrees']},
        'parts': {Path(item['file']).stem: identity for item in inventory['objects']},
    })


@unittest.skipUnless(os.environ.get('XGP_BLENDER'), 'set XGP_BLENDER to run the viewer Cycles worker')
class ViewerCyclesWorkerTest(unittest.TestCase):
    def test_selected_source_supplies_the_shell_and_packed_scene_is_the_fallback(self):
        blender = os.environ['XGP_BLENDER']
        source = selected_source(ASSETS)
        upstream = AssetVersions(ASSETS).resolve('source')
        with tempfile.TemporaryDirectory() as directory:
            server = viewer_server.create_viewer_server(resources=Path(directory) / 'resources',
                                                        blender=blender, port=0)
            try:
                shell, transcript = ready(server.cycles)
                self.assertIsNotNone(shell, '\n'.join(transcript[-20:]))
                self.assertEqual(shell['part'], '05_Controller_Body_VISUAL_UNCALIBRATED')
                if source == upstream:
                    self.assertIsNone(shell['source'])
                else:
                    glb = next(source.glob('*.glb'))
                    expected = glb_shell(glb)
                    self.assertEqual(shell['source'], str(glb))
                    self.assertEqual(shell['vertices'], expected['vertices'])
                    # Blender suffixes names that collide with packed materials.
                    self.assertEqual(sorted(re.sub(r'\.\d{3}$', '', name) for name in shell['materials']),
                                     expected['materials'])
                self.assertTrue(tiny_frame(server.cycles).startswith(b'\x89PNG'))
            finally:
                server.server_close()
                server.cycles.close()
        packed = CyclesBridge([blender, '--background', str(ASSETS / 'render/Xbox_One_S_approved_cycles.blend'),
                               '--python', str(Path(viewer_server.__file__).with_name('cycles_worker.py'))],
                              env={**os.environ, 'CUDA_VISIBLE_DEVICES': ''})
        try:
            shell, transcript = ready(packed)
            self.assertIsNotNone(shell, '\n'.join(transcript[-20:]))
            self.assertIsNone(shell['source'])
            self.assertTrue(tiny_frame(packed).startswith(b'\x89PNG'))
        finally:
            packed.close()


if __name__ == '__main__':
    unittest.main()
