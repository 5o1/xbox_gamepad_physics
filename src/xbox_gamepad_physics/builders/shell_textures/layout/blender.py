"""Blender-only native-triangle extraction and ANGLE_BASED source charts.

The operations and their order retain the final V2 prototype. The source object
is copied; only the copy receives the new layout. Correction model scale is
provided by the caller from resolved shell_correction_data.
"""
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from .packing import triangle_key


def _triangle_order(uv, tri, lpv, pos):
    keys = [triangle_key(pos[lpv[t]], uv[t]) for t in tri]
    return sorted(range(len(tri)), key=keys.__getitem__), keys


def _groups(uv, tri, lpv, pos, source_ids=None):
    parent = np.arange(len(tri))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return int(i)

    order, keys = _triangle_order(uv, tri, lpv, pos)
    edges = {}
    for k in order:
        t = tri[k]
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = tuple(sorted(tuple(np.round(np.r_[pos[lpv[t[j]]], uv[t[j]]], 7))
                               for j in (a, b)))
            if source_ids is not None:
                key = (int(source_ids[k]), key)
            if key in edges:
                parent[root(k)] = root(edges[key])
            else:
                edges[key] = k
    result = defaultdict(list)
    for k in order:
        result[root(k)].append(k)
    return sorted(result.values(), key=lambda rows: tuple(keys[k] for k in rows))


def _unwrap_canonical(ob, saved, tri, lpv, pos):
    """Solve on a canonically ordered proxy, then restore native corner order.

    ANGLE_BASED is sensitive to face insertion order. The proxy changes no
    triangles or vertices of the retained target; only its UV result is copied.
    Cyclic corner rotations preserve winding and use position/UV_src keys.
    """
    import bpy
    import bmesh

    mesh = ob.data
    order, _ = _triangle_order(saved, tri, lpv, pos)
    canonical_loops = []
    for k in order:
        t = tri[k]
        corners = [tuple(np.r_[pos[lpv[li]], saved[li]]) for li in t]
        rotation = min(range(3), key=lambda j: tuple(corners[j:] + corners[:j]))
        canonical_loops.extend(np.roll(t, -rotation))
    canonical_loops = np.asarray(canonical_loops, int)
    proxy = bpy.data.meshes.new('Shell_texture_canonical_unwrap')
    proxy.from_pydata([v.co[:] for v in mesh.vertices], [],
                      lpv[canonical_loops].reshape(-1, 3).tolist())
    proxy.uv_layers.new(name='Canonical_source')
    for item, value in zip(proxy.uv_layers.active.data, saved[canonical_loops]):
        item.uv = value
    edge_uv = defaultdict(list)
    for poly in proxy.polygons:
        loops = list(poly.loop_indices)
        for j, a in enumerate(loops):
            b = loops[(j + 1) % 3]
            edge_uv[proxy.loops[a].edge_index].append(tuple(sorted((
                tuple(np.r_[proxy.loops[a].vertex_index, np.round(saved[canonical_loops[a]], 7)]),
                tuple(np.r_[proxy.loops[b].vertex_index, np.round(saved[canonical_loops[b]], 7)])))))
    for edge in proxy.edges:
        edge.use_seam = len(set(edge_uv[edge.index])) > 1
    ob.data = proxy
    try:
        bpy.context.tool_settings.mesh_select_mode = (False, False, True)
        bpy.ops.object.mode_set(mode='EDIT')
        bm = bmesh.from_edit_mesh(proxy)
        bm.faces.ensure_lookup_table()
        for face in bm.faces:
            face.select_set(True)
        bmesh.update_edit_mesh(proxy)
        bpy.ops.uv.unwrap(method='ANGLE_BASED', fill_holes=True, correct_aspect=False,
                          margin=.001, iterations=20)
        bpy.ops.object.mode_set(mode='OBJECT')
        result = np.empty_like(saved)
        result[canonical_loops] = np.array([item.uv[:] for item in proxy.uv_layers.active.data])
        return result
    finally:
        if ob.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        ob.data = mesh
        bpy.data.meshes.remove(proxy)


def prepare_blender(source, work_dir, scale_mm, settings):
    import bpy

    output = Path(work_dir)
    output.mkdir(parents=True, exist_ok=True)
    size = settings.get('image_size', 2048)
    ob = source.copy()
    ob.data = source.data.copy()
    ob.name = 'Corr_V2'
    bpy.context.scene.collection.objects.link(ob)
    for obj in bpy.context.scene.objects:
        obj.select_set(False)
        if obj.type == 'MESH':
            obj.hide_render = True
            obj.hide_set(False)
    ob.hide_render = False
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    old = ob.data
    old.calc_loop_triangles()
    uv = np.array([d.uv[:] for d in old.uv_layers.active.data])
    old_tri = np.array([t.loops[:] for t in old.loop_triangles])
    old_polygon = np.array([t.polygon_index for t in old.loop_triangles])
    old_material = np.array([p.material_index for p in old.polygons])
    old_lpv = np.array([l.vertex_index for l in old.loops])
    old_normal = np.array([n.vector[:] for n in old.corner_normals])
    mesh = bpy.data.meshes.new('Shell_texture_native_triangles')
    mesh.from_pydata([v.co[:] for v in old.vertices], [], old_lpv[old_tri].tolist())
    for material in old.materials:
        mesh.materials.append(material)
    ob.data = mesh
    mesh.uv_layers.new(name='UV_src')
    for i, q in enumerate(uv[old_tri].reshape(-1, 2)):
        mesh.uv_layers['UV_src'].data[i].uv = q
    for poly, source_polygon in zip(mesh.polygons, old_polygon):
        poly.use_smooth = True
        poly.material_index = int(old_material[source_polygon])
    mesh.normals_split_custom_set(old_normal[old_tri].reshape(-1, 3).tolist())
    saved = np.array([d.uv[:] for d in mesh.uv_layers['UV_src'].data])
    mesh.uv_layers.new(name='UV_new')
    mesh.uv_layers.active = mesh.uv_layers['UV_new']
    mesh.uv_layers['UV_new'].active_render = True
    for i, q in enumerate(saved):
        mesh.uv_layers['UV_new'].data[i].uv = q
    mesh.calc_loop_triangles()
    tri = np.array([t.loops[:] for t in mesh.loop_triangles])
    lpv = np.array([l.vertex_index for l in mesh.loops])
    pos = np.array([tuple(ob.matrix_world @ v.co) for v in mesh.vertices]) * scale_mm
    points = pos[lpv[tri]]
    area = np.linalg.norm(np.cross(points[:, 1]-points[:, 0], points[:, 2]-points[:, 0]), axis=1)/2
    source_id = np.empty(len(tri), int)
    source_charts, centers = [], []
    for i, rows in enumerate(_groups(saved, tri, lpv, pos)):
        source_id[rows] = i
        q = saved[tri[rows]]
        uv_area = np.abs(np.cross(q[:, 1]-q[:, 0], q[:, 2]-q[:, 0]))/2
        physical = area[rows]
        valid = (uv_area*size**2*2 >= 1e-8) & (physical > 1e-12)
        density = float(np.sqrt((uv_area[valid]*size**2).sum()/physical[valid].sum())) if valid.any() else None
        centers.append(np.average(points[rows].mean(1), axis=0, weights=np.maximum(physical, 1e-12)))
        source_charts.append({'id': i, 'triangles': len(rows), 'geometry_mm2': float(physical.sum()),
                              'valid_geometry_mm2': float(physical[valid].sum()),
                              'density_px_mm': density, 'fallback': None})
    for i, chart in enumerate(source_charts):
        if chart['density_px_mm'] is None:
            valid = [j for j, item in enumerate(source_charts)
                     if item['density_px_mm'] is not None and item['fallback'] is None]
            if not valid:
                raise ValueError('No source UV island has a defined texture density')
            j = min(valid, key=lambda j: float(np.linalg.norm(centers[j]-centers[i])))
            chart['density_px_mm'] = source_charts[j]['density_px_mm']
            chart['fallback'] = {'nearest_valid_source_island': j,
                                 'centroid_distance_mm': float(np.linalg.norm(centers[j]-centers[i])),
                                 'reason': 'source island has no nondegenerate UV area'}
    q = _unwrap_canonical(ob, saved, tri, lpv, pos)
    for i, value in enumerate(q):
        mesh.uv_layers['UV_new'].data[i].uv = tuple(value)
    mesh.calc_tangents(uvmap='UV_new')
    signs = np.array([l.bitangent_sign for l in mesh.loops])
    # The historical conformal extraction first made charts Mikk-negative;
    # scoped packing reflected them back to positive before registration.
    for rows in _groups(q, tri, lpv, pos, source_id):
        loops = np.unique(tri[rows])
        if float(np.sum(np.repeat(np.maximum(area[rows], 1e-12), 3)*signs[tri[rows]].ravel())) > 0:
            center = q[loops].mean(0)
            q[loops, 0] = 2*center[0]-q[loops, 0]
    for i, value in enumerate(q):
        mesh.uv_layers['UV_new'].data[i].uv = tuple(value)
    mesh.calc_tangents(uvmap='UV_new')
    signs = np.array([l.bitangent_sign for l in mesh.loops])
    for k, t in enumerate(tri):
        if np.all(signs[t] > 0):
            values = q[t].copy()
            values[:, 0] = 2*values[:, 0].mean()-values[:, 0]
            q[t] = values
    chart_id = np.empty(len(tri), int)
    charts = []
    for i, rows in enumerate(_groups(q, tri, lpv, pos, source_id)):
        chart_id[rows] = i
        densities = np.array([source_charts[int(source_id[k])]['density_px_mm'] for k in rows])
        density = float(np.sqrt(np.average(densities**2, weights=np.maximum(area[rows], 1e-12))))
        values = q[tri[rows]]
        uv_area = float((np.abs(np.cross(values[:, 1]-values[:, 0], values[:, 2]-values[:, 0]))/2).sum())
        physical = float(area[rows].sum())
        if uv_area <= 1e-20 or physical <= 1e-12:
            raise ValueError(f'Unwrap produced undefined area in chart {i}')
        factor = density*np.sqrt(physical/uv_area)/size
        loops = np.unique(tri[rows])
        q[loops] = (q[loops]-q[loops].min(0))*factor
        charts.append({'id': i, 'source_island': int(source_id[rows[0]]),
                       'source_islands': np.unique(source_id[rows]).tolist(),
                       'source_density_range_px_mm': [float(densities.min()), float(densities.max())],
                       'triangles': len(rows), 'density_px_mm': density,
                       'geometry_mm2': physical, 'chart_uv_area_texels': uv_area*factor*factor*size**2,
                       'failed': None})
    for i, value in enumerate(q):
        mesh.uv_layers['UV_new'].data[i].uv = tuple(value)
    metadata = {'variant': 'v2', 'target': ob.name, 'source_islands': source_charts,
                'new_charts': charts, 'target_mikk_sign': -1,
                'model_mm_per_scene_unit': scale_mm, 'padding_pixels': 16}
    np.savez_compressed(output/'unpacked.npz', uv_src=saved, uv_new=q, tri=tri, lpv=lpv,
                        pos_mm=pos, normal=np.array([d.vector[:] for d in mesh.corner_normals]),
                        selected=np.ones(len(tri), bool), source_island=source_id,
                        chart=chart_id, geometry_area_mm2=area)
    (output/'layout.json').write_text(json.dumps(metadata, indent=2)+'\n')
    bpy.ops.wm.save_as_mainfile(filepath=str(output/'unpacked.blend'))
    return ob


def apply_blender(ob, work_dir, settings):
    output = Path(work_dir)
    with np.load(output/'packed.npz') as data:
        values = data['uv_new'].copy()
    if len(values) != len(ob.data.loops):
        raise ValueError('Packed UV loop count does not match the target mesh')
    for i, value in enumerate(values):
        ob.data.uv_layers['UV_new'].data[i].uv = tuple(value)
    ob.data.uv_layers.active = ob.data.uv_layers['UV_new']
    ob.data.uv_layers['UV_new'].active_render = True
    ob.data.calc_tangents(uvmap='UV_new')
    return ob
