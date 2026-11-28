"""Small layout geometry tests; production candidate audits use real stage data."""
import unittest
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import copy
import json
from unittest import mock

import numpy as np

from xbox_gamepad_physics.builders.shell_textures.layout.geometry import overlap_pairs, strict_overlap
from xbox_gamepad_physics.builders.shell_textures.layout.blender import _groups
from xbox_gamepad_physics.builders.shell_textures.layout import packing
from xbox_gamepad_physics.builders.shell_textures.layout.packing import _isolate, triangle_key


def synthetic_layout(count=4, density=2):
    """Different physical triangles deliberately share one unpacked UV chart."""
    position = np.array([[2*k, 0, 0] if c == 0 else
                         [2*k+1, 0, 0] if c == 1 else [2*k, 1, 0]
                         for k in range(count) for c in range(3)], float)
    source = np.array([[[.1+.15*k, .1], [.18+.15*k, .1], [.1+.15*k, .18]]
                       for k in range(count)])
    target = np.tile([[0., 0.], [density/64, 0.], [0., density/64]], (count, 1))
    data = {'uv_new': target, 'uv_src': source.reshape(-1, 2),
            'tri': np.arange(count*3).reshape(count, 3), 'lpv': np.arange(count*3),
            'pos_mm': position, 'geometry_area_mm2': np.full(count, .5),
            'source_island': np.zeros(count, int), 'chart': np.zeros(count, int)}
    metadata = {'target_mikk_sign': 1, 'source_islands': [{'density_px_mm': density}],
                'new_charts': [{'id': 0, 'source_island': 0, 'triangles': count,
                                'geometry_mm2': count*.5, 'density_px_mm': density,
                                'chart_uv_area_texels': count*.5*density**2, 'failed': None}]}
    return data, metadata


def mapped_uv(data):
    rows = {}
    for triangle in data['tri']:
        positions = data['pos_mm'][data['lpv'][triangle]]
        source = data['uv_src'][triangle]
        corners = tuple(tuple(map(float, np.r_[p, u])) for p, u in zip(positions, source))
        offset = min(range(3), key=lambda i: corners[i:]+corners[:i])
        values = data['uv_new'][triangle].astype(np.float32)
        values = tuple(map(tuple, np.roll(values, -offset, axis=0)))
        rows.setdefault(triangle_key(positions, source), []).append(values)
    return {key: sorted(value) for key, value in rows.items()}


def permuted_layout(data, seed):
    """Permute faces, cyclic corners, loops and vertex indices independently."""
    rng = np.random.default_rng(seed)
    vertices = rng.permutation(len(data['pos_mm']))
    inverse_vertex = np.argsort(vertices)
    loops = rng.permutation(len(data['uv_src']))
    inverse_loop = np.argsort(loops)
    faces = rng.permutation(len(data['tri']))
    triangles = np.array([np.roll(data['tri'][k], int(rng.integers(3))) for k in faces])
    result = dict(data)
    result.update(pos_mm=data['pos_mm'][vertices], lpv=inverse_vertex[data['lpv'][loops]],
                  uv_src=data['uv_src'][loops], uv_new=data['uv_new'][loops],
                  tri=inverse_loop[triangles], geometry_area_mm2=data['geometry_area_mm2'][faces],
                  source_island=data['source_island'][faces], chart=data['chart'][faces])
    return result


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
        data, metadata = synthetic_layout(count=3)
        triangles = data['tri']
        out, result = _isolate(data, metadata, [(0, 1), (1, 2)], {'image_size': 2048})
        self.assertEqual(result['overlap_isolation']['isolated_triangles'], [1])
        self.assertTrue(result['overlap_isolation']['all_source_triangles_retained'])
        self.assertEqual(len(out['tri']), 3)
        np.testing.assert_array_equal(out['tri'], triangles)
        self.assertAlmostEqual(sum(x['chart_uv_area_texels'] for x in result['new_charts']), 6)


class BoundedCanonicalPacking(unittest.TestCase):
    def write_case(self, path, data, metadata):
        np.savez_compressed(path/'unpacked.npz', **data)
        (path/'layout.json').write_text(json.dumps(metadata))

    def test_fixed_seed_native_permutations_have_same_mapped_uv(self):
        source, metadata = synthetic_layout()
        expected = None
        for seed in [20261129, 20261130, 20261131]:
            data = source if expected is None else permuted_layout(source, seed)
            with tempfile.TemporaryDirectory(prefix='canonical-packing-') as directory:
                path = Path(directory)
                self.write_case(path, data, metadata)
                result = packing.run_pack(path, {'image_size': 64, 'padding_pixels': 2,
                                                'overlap_isolation_max_passes': 8})
                with np.load(path/'packed.npz') as archive:
                    actual = {key: archive[key].copy() for key in archive.files}
            self.assertEqual(overlap_pairs(actual['uv_new'], actual['tri'], 64), [])
            self.assertGreater(result['isolation_passes_used'], 0)
            if expected is None:
                expected = mapped_uv(actual)
            else:
                self.assertEqual(mapped_uv(actual), expected)

    def test_a_second_isolation_pass_can_converge(self):
        data, metadata = synthetic_layout(count=2)
        real_pack = packing._pack
        real_isolate = packing._isolate
        calls = []
        isolation_calls = []

        def delayed_pack(values, record, settings):
            calls.append(1)
            if len(calls) < 3:
                return dict(values), copy.deepcopy(record)
            return real_pack(values, record, settings)

        def delayed_isolate(values, record, pairs, settings):
            isolation_calls.append(1)
            if len(isolation_calls) == 1:
                record = copy.deepcopy(record)
                record['overlap_isolation'] = {'isolated_triangles': []}
                return dict(values), record
            return real_isolate(values, record, pairs, settings)

        with tempfile.TemporaryDirectory(prefix='isolation-converges-') as directory:
            path = Path(directory)
            self.write_case(path, data, metadata)
            with mock.patch.object(packing, '_pack', side_effect=delayed_pack), \
                    mock.patch.object(packing, '_isolate', side_effect=delayed_isolate):
                result = packing.run_pack(path, {'image_size': 64, 'padding_pixels': 2})
            self.assertEqual(result['isolation_passes_used'], 2)
            self.assertEqual([x['positive_area_overlap_pairs'] for x in result['overlap_isolation_history']],
                             [1, 1, 0])

    def test_equal_area_chart_ids_and_metadata_order_do_not_control_placement(self):
        source, _ = synthetic_layout()
        source['chart'] = np.arange(4)
        records = [{'id': k, 'source_island': 0, 'triangles': 1, 'geometry_mm2': .5,
                    'density_px_mm': 2, 'chart_uv_area_texels': 2, 'failed': None}
                   for k in range(4)]
        expected = None
        for seed in [20261129, 20261130]:
            data = source if expected is None else permuted_layout(source, seed)
            metadata = {'target_mikk_sign': 1, 'source_islands': [{'density_px_mm': 2}],
                        'new_charts': copy.deepcopy(records)}
            if expected is not None:
                labels = {0: 41, 1: 7, 2: 80, 3: 12}
                data['chart'] = np.array([labels[int(k)] for k in data['chart']])
                metadata['new_charts'].reverse()
                for item in metadata['new_charts']:
                    item['id'] = labels[item['id']]
            with tempfile.TemporaryDirectory(prefix='chart-labels-') as directory:
                path = Path(directory)
                self.write_case(path, data, metadata)
                packing.run_pack(path, {'image_size': 64, 'padding_pixels': 2})
                with np.load(path/'packed.npz') as archive:
                    result = {key: archive[key].copy() for key in archive.files}
            if expected is None:
                expected = mapped_uv(result)
            else:
                self.assertEqual(mapped_uv(result), expected)

    def test_eight_pass_exhaustion_is_a_hard_error_with_residual_handles(self):
        data, metadata = synthetic_layout(count=2)
        with tempfile.TemporaryDirectory(prefix='isolation-exhausts-') as directory:
            path = Path(directory)
            self.write_case(path, data, metadata)
            with mock.patch.object(packing, '_pack', side_effect=lambda d, m, s: (dict(d), copy.deepcopy(m))):
                def no_isolation(d, m, pairs, settings):
                    m = copy.deepcopy(m)
                    m['overlap_isolation'] = {'isolated_triangles': []}
                    return dict(d), m
                with mock.patch.object(packing, '_isolate', side_effect=no_isolation):
                    with self.assertRaisesRegex(ValueError, 'exhausted 8 passes'):
                        packing.run_pack(path, {'image_size': 64, 'padding_pixels': 2,
                                               'overlap_isolation_max_passes': 8})
            diagnostic = json.loads((path/'layout_failure.json').read_text())
            self.assertEqual(diagnostic['isolation_pass'], 8)
            self.assertEqual(len(diagnostic['history']), 9)
            self.assertEqual(diagnostic['remaining_pairs'], [[0, 1]])
            self.assertFalse((path/'packed.npz').exists())


class ConservativeResidualPlacement(unittest.TestCase):
    settings = {'image_size': 32, 'padding_pixels': 1, 'residual_placement_resolution': 64}

    def case(self):
        data, metadata = synthetic_layout(count=3)
        data['chart'] = np.arange(3)
        data['uv_new'] = np.array([
            [20.125, 20.125], [35.875, 20.25], [20.125, 20.375],
            [28.125, 20.1875], [29.125, 20.1875], [28.125, 20.25],
            [45, 45], [49, 45], [45, 49]], float)/64
        metadata['new_charts'] = [{'id': k} for k in range(3)]
        return data, metadata

    def test_subpixel_center_miss_moves_every_involved_chart_and_no_other(self):
        from xbox_gamepad_physics.builders.shell_textures.coverage import chain_footprint
        data, metadata = self.case()
        before = {key: value.copy() for key, value in data.items()}
        self.assertFalse(packing.raster(data['uv_new'][data['tri'][:2]]*32, (32, 32)).any())
        self.assertGreater(len(packing._closed_xy(data['uv_new'], data['tri'][:1], 64,
                                                chain_footprint())), 0)
        self.assertEqual(overlap_pairs(data['uv_new'], data['tri'], 32), [(0, 1)])
        result, report = packing._place_residual_charts(data, metadata, [(0, 1)], self.settings)
        placements = report['residual_chart_placement']['placements']
        self.assertEqual({x['chart'] for x in placements}, {0, 1})
        self.assertEqual(overlap_pairs(result['uv_new'], result['tri'], 32), [])
        np.testing.assert_array_equal(result['uv_new'][6:], before['uv_new'][6:])
        for row in placements:
            loops = result['tri'][result['chart'] == row['chart']].ravel()
            delta = np.array(row['translation_bake_pixels'])/64
            expected = (before['uv_new'][loops].astype(np.float32).astype(float)+delta).astype(np.float32)
            np.testing.assert_array_equal(result['uv_new'][loops].astype(np.float32), expected)
            old_edges = before['uv_new'][loops][1:]-before['uv_new'][loops][0]
            new_edges = result['uv_new'][loops][1:]-result['uv_new'][loops][0]
            np.testing.assert_array_equal(old_edges, new_edges)
            self.assertEqual(row['area_scale'], 1)
            self.assertEqual(row['rotation_change_degrees'], 0)
        for key in data:
            np.testing.assert_array_equal(data[key], before[key])

    def test_first_free_padded_boxes_are_row_major(self):
        data, metadata = self.case()
        _, report = packing._place_residual_charts(data, metadata, [(0, 1)], self.settings)
        a, b = report['residual_chart_placement']['placements']
        self.assertEqual((a['x'], a['y']), (0, 0))
        self.assertEqual((b['x'], b['y']), (a['width'], 0))

    def test_first_free_box_can_reinsert_a_chart_at_its_old_position(self):
        data, metadata = self.case()
        data['uv_new'][:6] -= 18/64
        result, report = packing._place_residual_charts(data, metadata, [(0, 1)], self.settings)
        first = report['residual_chart_placement']['placements'][0]
        self.assertEqual(first['chart'], 0)
        self.assertEqual(first['translation_bake_pixels'], [0, 0])
        np.testing.assert_array_equal(result['uv_new'][:3], data['uv_new'][:3])
        self.assertEqual({x['chart'] for x in report['residual_chart_placement']['placements']}, {0, 1})
        self.assertFalse(np.array_equal(result['uv_new'][3:6], data['uv_new'][3:6]))

    def test_clean_input_is_byte_preserving_noop_including_metadata(self):
        data, metadata = self.case()
        before = data['uv_new'].tobytes()
        result, record = packing._place_residual_charts(data, metadata, [], self.settings)
        self.assertIs(result, data)
        self.assertIs(record, metadata)
        self.assertEqual(result['uv_new'].tobytes(), before)
        self.assertNotIn('residual_chart_placement', record)

    def test_fixed_seed_permutations_and_chart_labels_match_mapped_placement(self):
        data, metadata = self.case()
        baseline, _ = packing._place_residual_charts(data, metadata, [(0, 1)], self.settings)
        for seed in [20261129, 20261130]:
            changed = permuted_layout(data, seed)
            pairs = overlap_pairs(changed['uv_new'], changed['tri'], 32)
            labels = {0: 91, 1: 17, 2: 33}
            changed['chart'] = np.array([labels[int(k)] for k in changed['chart']])
            result, _ = packing._place_residual_charts(changed, metadata, pairs, self.settings)
            self.assertEqual(mapped_uv(result), mapped_uv(baseline))

    def test_no_space_is_a_hard_error_and_persistent_diagnostic(self):
        data, metadata = synthetic_layout(count=2, density=100)
        data['uv_new'] = np.tile([[0., 0.], [1., 0.], [0., 1.]], (2, 1))
        with tempfile.TemporaryDirectory(prefix='residual-no-space-') as directory:
            path = Path(directory)
            work = path/'work'
            work.mkdir()
            np.savez_compressed(work/'unpacked.npz', **data)
            (work/'layout.json').write_text(json.dumps(metadata))
            persistent = path/'persistent'/'failure.json'
            with mock.patch.object(packing, '_pack', side_effect=lambda d, m, s: (dict(d), copy.deepcopy(m))):
                with self.assertRaisesRegex(packing.ResidualPlacementError, 'exceeds atlas'):
                    packing.run_pack(work, {'image_size': 64, 'padding_pixels': 2},
                                     failure_path=persistent)
            self.assertEqual((work/'layout_failure.json').read_bytes(), persistent.read_bytes())
            diagnostic = json.loads(persistent.read_text())
            self.assertEqual(diagnostic['phase'], 'residual_chart_placement')
            self.assertEqual(diagnostic['remaining_pairs'], [[0, 1]])
            self.assertFalse((work/'packed.npz').exists())


@unittest.skipUnless(os.environ.get('XGP_BLENDER'), 'set XGP_BLENDER for the pinned native-mesh boundary test')
class BlenderLayoutBoundary(unittest.TestCase):
    def test_prepare_pack_apply_is_invariant_to_fixed_seed_native_permutation(self):
        root = Path(__file__).resolve().parents[2]
        host_python = os.environ.get('XGP_HOST_PYTHON', sys.executable)
        with tempfile.TemporaryDirectory(prefix='native-order-test-') as temporary:
            script = Path(temporary)/'native_order.py'
            script.write_text(f'''
import bpy,sys,numpy as np,subprocess,os
from pathlib import Path
sys.path.insert(0,{str(root/'src')!r})
from xbox_gamepad_physics.builders.shell_textures.layout import prepare_blender,apply_blender
from xbox_gamepad_physics.builders.shell_textures.layout.packing import triangle_key
bpy.ops.wm.read_factory_settings(use_empty=True)
P=np.array([(0,0,0),(1,0,.1),(1,1,.05),(0,1,0),(2,0,.05),(2,1,0)],float)
F=np.array([(0,1,2),(0,2,3),(1,4,5),(1,5,2)],int)
UV=np.c_[.1+P[:,0]*.25,.1+P[:,1]*.3]
rng=np.random.default_rng(20261129);permutation=rng.permutation(len(P));inverse=np.argsort(permutation);faces=rng.permutation(len(F));rotated=np.array([np.roll(F[k],int(rng.integers(3))) for k in faces])
inputs=[]
for name,positions,triangles,source_uv in [('a',P,F,UV),('b',P[permutation],inverse[rotated],UV[permutation])]:
 me=bpy.data.meshes.new('source_'+name);me.from_pydata(positions.tolist(),[],triangles.tolist());me.uv_layers.new(name='Original')
 for loop in me.loops:me.uv_layers.active.data[loop.index].uv=source_uv[loop.vertex_index]
 for polygon in me.polygons:polygon.use_smooth=True
 me.normals_split_custom_set([(0,0,1)]*len(me.loops))
 ob=bpy.data.objects.new('source_'+name,me);bpy.context.scene.collection.objects.link(ob);inputs.append((name,ob))
results=[]
for name,source in inputs:
 out=Path({temporary!r})/name;settings={{'image_size':256,'padding_pixels':4,'overlap_isolation_max_passes':8}}
 target=prepare_blender(source,out,1,settings)
 command='import sys;sys.path.insert(0,'+repr({str(root/'src')!r})+');from xbox_gamepad_physics.builders.shell_textures.layout import run_pack;run_pack('+repr(str(out))+','+repr(settings)+')'
 probe=subprocess.run([{host_python!r},'-c',command],env={{**os.environ,'CUDA_VISIBLE_DEVICES':''}},stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 if probe.returncode:raise RuntimeError(probe.stdout)
 apply_blender(target,out,settings);me=target.data;me.calc_loop_triangles();position=np.array([v.co[:] for v in me.vertices]);source_uv=np.array([d.uv[:] for d in me.uv_layers['UV_src'].data]);new=np.array([d.uv[:] for d in me.uv_layers['UV_new'].data],np.float32);lp=np.array([l.vertex_index for l in me.loops]);rows={{}}
 for item in me.loop_triangles:
  triangle=np.array(item.loops);p=position[lp[triangle]];u=source_uv[triangle];corners=tuple(tuple(map(float,np.r_[v,w])) for v,w in zip(p,u));offset=min(range(3),key=lambda i:corners[i:]+corners[:i]);rows.setdefault(triangle_key(p,u),[]).append(tuple(map(tuple,np.roll(new[triangle],-offset,axis=0))))
 results.append({{key:sorted(value) for key,value in rows.items()}})
assert results[0]==results[1], 'Native-order prepare/pack/apply changed mapped target UV triangles'
''')
            probe = subprocess.run([os.environ['XGP_BLENDER'], '--background', '--python-exit-code', '1',
                                    '--python', str(script)],
                                   env={**os.environ, 'CUDA_VISIBLE_DEVICES': ''},
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            self.assertEqual(probe.returncode, 0, probe.stdout)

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
