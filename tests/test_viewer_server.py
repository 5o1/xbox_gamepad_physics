import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
import threading
import urllib.error
import urllib.request


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from serve_viewer import Handler, validate_asset_variant, validate_vendor


class ViewerServerTest(unittest.TestCase):
    def test_versioned_static_mount_and_corrected_source_filename_alias(self):
        from unittest import mock
        from xbox_gamepad_physics.web import server as module
        from xbox_gamepad_physics.builders import build_resources as builder
        with tempfile.TemporaryDirectory() as directory:
            inputs = Path(directory) / 'inputs'
            assets = inputs / 'assets/xbox_one_s'
            def resource(name, version, upstream, filename, payload):
                folder = assets / name / version
                folder.mkdir(parents=True)
                (folder / filename).write_bytes(payload)
                (folder / 'version.json').write_text(json.dumps({
                    'schema_version': 1, 'resource': name, 'version': version,
                    'created': '2026-11-28', 'upstream': upstream,
                }))
            resource('source', 'upstream', {}, 'original.glb', b'upstream fixture')
            resource('shell_correction_data', 'data', {}, 'parameters.json', b'{}')
            resource('corrected_source', 'corrected', {'source': 'upstream', 'shell_correction_data': 'data'},
                     'different_basename.corrected.glb', b'corrected source fixture')
            resource('static_visual', 'static', {'corrected_source': 'corrected'},
                     'inventory.json', b'{"objects": []}')
            (assets / 'resource_versions.json').write_text(json.dumps({
                'schema_version': 1, 'resources': {name: {'version': version} for name, version in
                    [('source', 'upstream'), ('shell_correction_data', 'data'),
                     ('corrected_source', 'corrected'), ('shell_textures', 'none'),
                     ('static_visual', 'static')]},
            }))
            # This test exercises resource selection and real HTTP routing;
            # synthetic GLB bytes do not exercise the visual/build subsystems.
            with mock.patch.object(module, 'prepare_inputs', return_value=(Path(directory) / 'resources', inputs)), \
                 mock.patch.object(builder, 'build'), mock.patch.object(builder, 'nodes', return_value=(object(),)), \
                 mock.patch.object(module, 'validate_asset_variant', return_value=({}, {'_validated_viewer_url': '/'})), \
                 mock.patch.object(module, 'validate_vendor'):
                server = module.create_viewer_server(port=0)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                url = f'http://127.0.0.1:{server.server_port}'
                with urllib.request.urlopen(url + '/assets/inventory.json') as response:
                    self.assertEqual(response.read(), b'{"objects": []}')
                with urllib.request.urlopen(url + '/source/xbox_one_s_controllergamepad_animated.glb') as response:
                    self.assertEqual(response.read(), b'corrected source fixture')
            finally:
                server.shutdown()
                server.server_close()
                thread.join()

    def test_cycles_worker_receives_the_selected_shell_source(self):
        from unittest import mock
        from xbox_gamepad_physics.web import server as module
        from xbox_gamepad_physics.builders import build_resources as builder
        cases = {
            'upstream': ({'corrected_source': 'none', 'static_visual': 'from_source'}, None),
            'corrected': ({'corrected_source': 'corrected', 'shell_textures': 'none',
                           'static_visual': 'from_corrected'}, 'corrected_source/corrected/c.glb'),
            'shell_textures': ({'corrected_source': 'corrected', 'shell_textures': 'textures',
                                'static_visual': 'from_textures'}, 'shell_textures/textures/t.glb'),
        }
        for label, (selection, expected) in cases.items():
            with self.subTest(selection=label), tempfile.TemporaryDirectory() as directory:
                inputs = Path(directory) / 'inputs'
                assets = inputs / 'assets/xbox_one_s'
                def resource(name, version, upstream, filename):
                    folder = assets / name / version
                    folder.mkdir(parents=True)
                    (folder / filename).write_bytes(b'fixture')
                    (folder / 'version.json').write_text(json.dumps({
                        'schema_version': 1, 'resource': name, 'version': version,
                        'created': '2026-11-29', 'upstream': upstream}))
                resource('source', 'upstream', {}, 'o.glb')
                resource('shell_correction_data', 'data', {}, 'parameters.json')
                resource('corrected_source', 'corrected', {'source': 'upstream', 'shell_correction_data': 'data'}, 'c.glb')
                resource('shell_textures', 'textures', {'corrected_source': 'corrected', 'shell_correction_data': 'data'}, 't.glb')
                resource('static_visual', 'from_source', {'source': 'upstream'}, 'inventory.json')
                resource('static_visual', 'from_corrected', {'corrected_source': 'corrected'}, 'inventory.json')
                resource('static_visual', 'from_textures', {'shell_textures': 'textures'}, 'inventory.json')
                versions = {'source': 'upstream', 'shell_correction_data': 'data', **selection}
                (assets / 'resource_versions.json').write_text(json.dumps({
                    'schema_version': 1, 'resources': {name: {'version': value} for name, value in versions.items()}}))
                with mock.patch.object(module, 'prepare_inputs', return_value=(Path(directory) / 'resources', inputs)), \
                     mock.patch.object(builder, 'build'), \
                     mock.patch.object(module, 'validate_asset_variant', return_value=({}, {'_validated_viewer_url': '/'})), \
                     mock.patch.object(module, 'validate_vendor'), \
                     mock.patch.object(module, 'gpu_environment', return_value={}), \
                     mock.patch.object(module, 'CyclesBridge') as bridge:
                    server = module.create_viewer_server(blender='blender', port=0)
                server.server_close()
                command = bridge.call_args.args[0]
                self.assertEqual(command[:2], ['blender', '--background'])
                self.assertTrue(command[2].endswith('render/Xbox_One_S_approved_cycles.blend'))
                if expected is None:
                    self.assertNotIn('--shell-source', command)
                else:
                    self.assertEqual(command[-3:], ['--', '--shell-source', str(assets / expected)])

    def test_sidebar_reference_matches_the_resolved_asset_selection(self):
        from functools import partial
        from http.server import ThreadingHTTPServer
        from xbox_gamepad_physics.web.server import SIDEBAR_REFERENCE_ROUTE, sidebar_reference
        with tempfile.TemporaryDirectory() as directory:
            assets = Path(directory)
            def resource(name, version, upstream):
                folder = assets / name / version
                folder.mkdir(parents=True)
                (folder / 'version.json').write_text(json.dumps({
                    'schema_version': 1, 'resource': name, 'version': version,
                    'created': '2026-11-29', 'upstream': upstream}))
            resource('source', 'upstream', {})
            resource('shell_correction_data', 'data', {})
            resource('corrected_source', 'corrected', {'source': 'upstream', 'shell_correction_data': 'data'})
            resource('shell_textures', 'textures', {'corrected_source': 'corrected', 'shell_correction_data': 'data'})
            resource('static_visual', 'from_source', {'source': 'upstream'})
            resource('static_visual', 'from_corrected', {'corrected_source': 'corrected'})
            resource('static_visual', 'from_textures', {'shell_textures': 'textures'})
            resource('static_visual', 'from_textures_rerun', {'shell_textures': 'textures'})
            (assets / 'render').mkdir()
            (assets / 'render/historical.png').write_bytes(b'historical')
            (assets / 'render/current.png').write_bytes(b'current')
            record = {'user_selected_reference': 'render/historical.png',
                      'current_reference': {'file': 'render/current.png', 'asset_versions': {
                          'corrected_source': 'corrected', 'shell_textures': 'textures',
                          'static_visual': 'from_textures'}}}
            def select(corrected, textures, static):
                (assets / 'resource_versions.json').write_text(json.dumps({'schema_version': 1, 'resources': {
                    'source': {'version': 'upstream'}, 'shell_correction_data': {'version': 'data'},
                    'corrected_source': {'version': corrected}, 'shell_textures': {'version': textures},
                    'static_visual': {'version': static}}}))
                (assets / 'approved_render.json').write_text(json.dumps(record))
            def fetch():
                roots = {'/': assets / 'ui'}
                reference = sidebar_reference(assets)
                if reference is not None:
                    roots[SIDEBAR_REFERENCE_ROUTE] = reference
                server = ThreadingHTTPServer(('127.0.0.1', 0), partial(Handler, roots=roots))
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                try:
                    url = f'http://127.0.0.1:{server.server_port}{SIDEBAR_REFERENCE_ROUTE}'
                    with urllib.request.urlopen(url) as response:
                        return response.headers['Content-Type'], response.read()
                finally:
                    server.shutdown()
                    server.server_close()
                    thread.join()
            # 1. The recorded versions equal the resolved selection: current_reference.
            select('corrected', 'textures', 'from_textures')
            self.assertEqual(fetch()[1], b'current')
            # 2. Upstream source selected: the historical reference.
            select('none', 'none', 'from_source')
            self.assertEqual(fetch()[1], b'historical')
            # 3. Any other selection: a placeholder that says no reference exists.
            for selection in (('corrected', 'textures', 'from_textures_rerun'),
                              ('corrected', 'none', 'from_corrected')):
                with self.subTest(selection=selection):
                    select(*selection)
                    kind, body = fetch()
                    self.assertTrue(kind.startswith('image/svg+xml'))
                    self.assertIn(b'No owner-approved reference', body)
            # A selected reference whose file is absent keeps the missing-input placeholder.
            select('corrected', 'textures', 'from_textures')
            (assets / 'render/current.png').unlink()
            kind, body = fetch()
            self.assertTrue(kind.startswith('image/svg+xml'))
            self.assertIn(b'Missing input resources', body)
            for unsafe in ('../outside.png', '/tmp/outside.png'):
                with self.subTest(file=unsafe):
                    record['current_reference']['file'] = unsafe
                    select('corrected', 'textures', 'from_textures')
                    with self.assertRaises(ValueError):
                        sidebar_reference(assets)
            record['current_reference'] = 'render/current.png'
            select('corrected', 'textures', 'from_textures')
            with self.assertRaises(ValueError):
                sidebar_reference(assets)

    def test_page_reference_image_uses_the_sidebar_route(self):
        from xbox_gamepad_physics.web.server import SIDEBAR_REFERENCE_ROUTE, UI_ROOT
        page = (UI_ROOT / 'index.html').read_text(encoding='utf-8')
        self.assertIn(f'<img src="{SIDEBAR_REFERENCE_ROUTE}"', page)
        # The checkout UI source and the packaged copy are the same page.
        self.assertEqual(page, (ROOT / 'viewer/index.html').read_text(encoding='utf-8'))

    def test_overlay_review_video_supports_partial_reads_for_seeking(self):
        from xbox_gamepad_physics.web.server import create_overlay_server
        with tempfile.TemporaryDirectory() as directory:
            payload = b'0123456789'
            (Path(directory)/'clip.mp4').write_bytes(payload)
            server = create_overlay_server(trace_dir=directory, port=0)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            url = f'http://127.0.0.1:{server.server_port}/traces/clip.mp4'
            try:
                with urllib.request.urlopen(url) as response:
                    self.assertEqual(response.headers['Accept-Ranges'], 'bytes')
                    self.assertEqual(response.read(), payload)
                for header, expected in (('bytes=2-5', b'2345'), ('bytes=7-', b'789'),
                                         ('bytes=-3', b'789'), ('bytes=0-99', payload)):
                    with self.subTest(header=header):
                        request = urllib.request.Request(url, headers={'Range':header})
                        with urllib.request.urlopen(request) as response:
                            self.assertEqual(response.status, 206)
                            self.assertEqual(int(response.headers['Content-Length']), len(expected))
                            self.assertEqual(response.read(), expected)
                request = urllib.request.Request(url, headers={'Range':'bytes=20-'})
                with self.assertRaises(urllib.error.HTTPError) as raised:
                    urllib.request.urlopen(request)
                self.assertEqual(raised.exception.code, 416)
                self.assertEqual(raised.exception.headers['Content-Range'], 'bytes */10')
                raised.exception.close()
                request = urllib.request.Request(url, method='HEAD', headers={'Range':'bytes=2-5'})
                with urllib.request.urlopen(request) as response:
                    self.assertEqual(response.status, 200)
                    self.assertEqual(response.headers['Content-Length'], '10')
                    self.assertEqual(response.read(), b'')
            finally:
                server.shutdown()
                server.server_close()
                thread.join()

    def test_routes_cannot_escape_their_configured_roots(self):
        handler = object.__new__(Handler)
        base = Path("/tmp/xbox-viewer-server-test")
        handler.roots = {
            "/": base / "viewer",
            "/assets/": base / "assets",
            "/generated/": base / "generated",
            "/vendor/": base / "vendor",
            "/registry/": base / "registry",
            "/evidence/": base / "evidence",
        }
        self.assertEqual(
            Path(handler.translate_path("/generated/kinematics/profile.json")),
            (base / "generated" / "kinematics" / "profile.json").resolve(),
        )
        self.assertEqual(
            Path(handler.translate_path("/generated/../secret.json")),
            (base / "generated" / "__denied__").resolve(),
        )

    def test_variant_profile_paths_and_visual_container_are_validated(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory) / "project"
            external = Path(directory) / "external"
            (project / "assets").mkdir(parents=True)
            (project / "build/generated/kinematics").mkdir(parents=True)
            (project / "viewer").mkdir()
            external.mkdir()

            inventory = b'{"objects":[]}'
            container = b"glTF-test-container"
            parameters = b"{}"
            profile = {
                "schema_version": 2,
                "variant_id": "test_variant",
                "visual": {
                    "file": "model.glb",
                    "sha256": hashlib.sha256(container).hexdigest(),
                },
                "parameter_source": "/generated/kinematics/parameters.json",
            }
            profile_bytes = (json.dumps(profile) + "\n").encode()
            registry = {
                "interactive_viewer": {
                    "entry": "../viewer/index.html",
                    "active_variant_id": "legacy",
                    "allowed_variant_ids": ["test_variant"],
                },
                "derived_variants": {
                    "test_variant": {
                        "viewer_entry": "../viewer/index.html",
                        "viewer_profile": {
                            "route": "/generated/kinematics/viewer_profile.json",
                        },
                    }
                },
            }
            (project / "assets/asset_index.json").write_text(json.dumps(registry))
            (project / "build/generated/kinematics/viewer_profile.json").write_bytes(profile_bytes)
            (project / "build/generated/kinematics/parameters.json").write_bytes(parameters)
            (project / "viewer/index.html").write_text("test")
            (external / "inventory.json").write_bytes(inventory)
            (external / "model.glb").write_bytes(container)

            _, variant = validate_asset_variant(project, external, "test_variant")
            self.assertEqual(variant["_validated_viewer_url"], "/index.html")
            self.assertEqual(
                variant["_validated_profile_url"],
                "/generated/kinematics/viewer_profile.json",
            )
            (external / "model.glb").write_bytes(b"tampered")
            with self.assertRaisesRegex(ValueError, "visual container SHA-256"):
                validate_asset_variant(project, external, "test_variant")

    def test_vendor_version_and_module_hash_are_enforced(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory) / "project"
            vendor = Path(directory) / "vendor"
            (project / "references").mkdir(parents=True)
            (vendor / "build").mkdir(parents=True)
            package = b'{"name":"three","version":"0.180.0"}'
            module = b'export const REVISION = "180";'
            record = {
                "dependencies": {
                    "three": "0.180.0",
                    "extracted_files": {
                        "package.json": hashlib.sha256(package).hexdigest(),
                        "build/three.module.js": hashlib.sha256(module).hexdigest(),
                    },
                }
            }
            (project / "references/viewer_design.json").write_text(json.dumps(record))
            (vendor / "package.json").write_bytes(package)
            (vendor / "build/three.module.js").write_bytes(module)
            self.assertEqual(validate_vendor(project, vendor), "0.180.0")
            (vendor / "build/three.module.js").write_bytes(b"tampered")
            with self.assertRaisesRegex(ValueError, "does not match"):
                validate_vendor(project, vendor)


if __name__ == "__main__":
    unittest.main()
