"""Construct the real viewer service on CPU without Blender or native engines.

No checkout path is added to sys.path: the same test can probe a baseline by
running with that checkout's src directory in PYTHONPATH and its root as cwd.
"""
from pathlib import Path
import tempfile
import unittest

from xbox_gamepad_physics.web.server import create_viewer_server
from tests.infrastructure.checkout import require_checkout


class ViewerFactoryTest(unittest.TestCase):
    def test_factory_constructs_server_with_real_kinematics_closure(self):
        require_checkout('assets/xbox_one_s/resource_versions.json')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / 'resources'
            server = create_viewer_server(resources=root, offline=True, port=0)
            try:
                self.assertIsNone(server.cycles)
                self.assertTrue(server.entry_path.startswith('/'))
                self.assertTrue((root / 'kinematics/xbox_one_s.json').is_file())
                stamps = {path.stem for path in (root / '.stamps').glob('*.json')}
                self.assertEqual(stamps, {'kinematics'})
            finally:
                server.server_close()


if __name__ == '__main__':
    unittest.main()
