"""Small layout geometry tests; production candidate audits use real stage data."""
import unittest
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np

from xbox_gamepad_physics.builders.shell_textures.layout.geometry import overlap_pairs, strict_overlap
from xbox_gamepad_physics.builders.shell_textures.layout.blender import _groups
from xbox_gamepad_physics.builders.shell_textures.layout.packing import _isolate


class ExactUvIntersections(unittest.TestCase):
    def test_shared_edge_and_shared_point_have_no_positive_area(self):
        first = [(0, 0), (10, 0), (0, 10)]
        self.assertFalse(strict_overlap(first, [(10, 0), (10, 10), (0, 10)]))
        self.assertFalse(strict_overlap(first, [(10, 0), (20, 0), (10, 10)]))

    def test_positive_sliver_not_hidden_by_area_tolerance(self):
        span = 2**30
        first = [(0, 0), (span, 0), (0, span)]
        second = [(span-2, 0), (span, 0), (span-2, 2)]
        self.assertTrue(strict_overlap(first, second))

    def test_degenerate_uv_triangle_cannot_have_positive_overlap(self):
        self.assertFalse(strict_overlap([(1, 1)]*3, [(0, 0), (10, 0), (0, 10)]))

    def test_float32_candidate_search_preserves_one_ulp_overlap(self):
        uv = np.array([[.125, .125], [.5, .125], [.125, .5],
                       [.5, .125], [.5, .5], [.125, .5]], np.float32)
        triangles = np.arange(6).reshape(2, 3)
        self.assertEqual(overlap_pairs(uv, triangles), [])
        uv[3, 0] = np.nextafter(uv[3, 0], np.float32(0))
        self.assertEqual(overlap_pairs(uv, triangles), [(0, 1)])

    def test_nonfinite_uv_is_invalid_input(self):
        with self.assertRaisesRegex(ValueError, 'finite'):
            overlap_pairs(np.array([[np.nan, 0], [1, 0], [0, 1]]), np.array([[0, 1, 2]]))


class SourceChartIdentity(unittest.TestCase):
    def test_matching_physical_uv_edge_connects_split_vertices(self):
        tri = np.arange(6).reshape(2, 3)
        pos = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0],
                        [1, 0, 0], [1, 1, 0], [0, 1, 0]], float)
        uv = pos[:, :2]
        groups = _groups(uv, tri, np.arange(6), pos)
        self.assertEqual(groups, [[0, 1]])
        changed = uv.copy()
        changed[3:, 0] += .1
        self.assertEqual(_groups(changed, tri, np.arange(6), pos), [[0], [1]])

    def test_overlap_graph_cover_retains_every_triangle_and_density(self):
        triangles = np.arange(9).reshape(3, 3)
        uv = np.array([[0, 0], [.1, 0], [0, .1]]*3, float)
        data = {'uv_new': uv, 'tri': triangles, 'geometry_area_mm2': np.ones(3),
                'source_island': np.zeros(3, int), 'chart': np.zeros(3, int)}
        metadata = {'source_islands': [{'density_px_mm': 2}], 'new_charts': []}
        out, result = _isolate(data, metadata, [(0, 1), (1, 2)], {'image_size': 2048})
        self.assertEqual(result['overlap_isolation']['isolated_triangles'], [1])
        self.assertTrue(result['overlap_isolation']['all_source_triangles_retained'])
        self.assertEqual(len(out['tri']), 3)
        np.testing.assert_array_equal(out['tri'], triangles)
        self.assertAlmostEqual(sum(x['chart_uv_area_texels'] for x in result['new_charts']), 12)


@unittest.skipUnless(os.environ.get('XGP_BLENDER'), 'set XGP_BLENDER for the pinned native-mesh boundary test')
class BlenderLayoutBoundary(unittest.TestCase):
    def test_native_geometry_correspondence_and_positive_target_frame(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory(prefix='shell-layout-test-') as temporary:
            script = Path(temporary)/'native_boundary.py'
            script.write_text(f'''
import bpy,sys,numpy as np
from pathlib import Path
sys.path.insert(0,{str(root/'src')!r})
from xbox_gamepad_physics.builders.shell_textures.layout import prepare_blender,apply_blender
bpy.ops.wm.read_factory_settings(use_empty=True)
me=bpy.data.meshes.new('fixture')
me.from_pydata([(0,0,0),(1,0,0),(1,1,.1),(0,1,0)],[],[(0,1,2,3)])
me.materials.append(bpy.data.materials.new('unused original slot'))
me.materials.append(bpy.data.materials.new('selected original slot'))
me.polygons[0].material_index=1
me.uv_layers.new(name='Original')
for i,q in enumerate([(.125,.125),(.875,.125),(.875,.875),(.125,.875)]):me.uv_layers.active.data[i].uv=q
ob=bpy.data.objects.new('Source',me);bpy.context.scene.collection.objects.link(ob)
me.calc_loop_triangles();tri=np.array([t.loops[:] for t in me.loop_triangles]);lp=np.array([l.vertex_index for l in me.loops]);pos=np.array([v.co[:] for v in me.vertices]);uv=np.array([d.uv[:] for d in me.uv_layers.active.data])
out=Path({temporary!r})/'layout';target=prepare_blender(ob,out,1,{{'image_size':2048,'padding_pixels':16}})
target.data.calc_loop_triangles();tt=np.array([t.loops[:] for t in target.data.loop_triangles]);tl=np.array([l.vertex_index for l in target.data.loops]);tu=np.array([d.uv[:] for d in target.data.uv_layers['UV_src'].data])
assert np.array_equal(pos,np.array([v.co[:] for v in target.data.vertices]))
assert np.array_equal(lp[tri],tl[tt])
assert np.array_equal(uv[tri],tu[tt])
assert np.array_equal(uv,np.array([d.uv[:] for d in me.uv_layers.active.data]))
assert list(target.data.materials)==list(me.materials)
assert all(p.material_index==1 for p in target.data.polygons)
z=np.load(out/'unpacked.npz');q=z['uv_new'].copy();q[:,0]=2*q[:,0].mean()-q[:,0]
np.savez_compressed(out/'packed.npz',uv_new=q);apply_blender(target,out,{{'image_size':2048,'padding_pixels':16}})
assert all(l.bitangent_sign>0 for l in target.data.loops)
assert all(np.linalg.norm(l.tangent)>0 for l in target.data.loops)
''')
            subprocess.run([os.environ['XGP_BLENDER'], '--background', '--python-exit-code', '1',
                            '--python', str(script)], check=True,
                           env={**os.environ, 'CUDA_VISIBLE_DEVICES': ''},
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


if __name__ == '__main__':
    unittest.main()
