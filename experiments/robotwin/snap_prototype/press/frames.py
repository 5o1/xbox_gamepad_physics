"""Registered pad-component and support-point geometry gates; no dynamics."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from ..run_sapien import save_json


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--g20', type=Path, required=True)
    p.add_argument('--parts', type=Path, required=True)
    p.add_argument('--hulls', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    config = json.loads(a.parts.read_text())
    root = ET.parse(a.g20/'linkerhand_g20_left.urdf').getroot()
    rows = []
    for name in ('index_distal','thumb_distal'):
        mesh = trimesh.load(a.g20/'meshes'/f'{name}.STL', force='mesh')
        components = mesh.split(only_watertight=False)
        rule = next(r for r in config['rules'][name] if r['material']=='rubber_black')
        signatures = [dict(area_mm2=float(c.area*1e6), extents_mm=sorted((c.extents*1e3).tolist())) for c in components]
        matches = [i for i,s in enumerate(signatures)
            if abs(s['area_mm2']/rule['area_mm2']-1)<=config['area_tolerance']
            and np.all(np.abs(np.asarray(s['extents_mm'])-rule['extents_mm'])<=config['extent_tolerance_mm'])]
        row = dict(finger=name, components=signatures, matches=matches, source_rule=rule)
        if len(matches)!=1:
            rows.append(row)
            save_json(a.output/'pad_frames.json', rows)
            raise RuntimeError('Exactly one rubber component required')
        pad = components[matches[0]]
        rc = np.average(pad.triangles_center,axis=0,weights=pad.area_faces)
        joint = next(j for j in root.findall('joint') if j.find('child').get('link')==name)
        axis = np.fromstring(joint.find('axis').get('xyz'),sep=' ')
        # URDF axes are in the joint/child frame; the lower limit is zero,
        # positive coordinates are the specified flexion direction.
        axis /= np.linalg.norm(axis)
        normal = np.cross(axis,rc); normal /= np.linalg.norm(normal)
        long = rc-np.dot(rc,normal)*normal; long /= np.linalg.norm(long)
        data = np.load(a.hulls/f'{name}_0.npz')
        v = np.asarray(data['vertices'],dtype=float)*data['scale']
        pose = data['pose']; v=v@pose[:3,:3].T+pose[:3,3]
        support = v@normal
        selected = v[support>=support.max()-1e-6]
        c = selected.mean(axis=0)
        closest, distance, tri = trimesh.proximity.closest_point_naive(pad,c[None,:])
        row.update(axis=axis.tolist(),joint=joint.get('name'),lower=float(joint.find('limit').get('lower')),
            area_centroid_m=rc.tolist(),p=normal.tolist(),l=long.tolist(),c_m=c.tolist(),
            support_vertex_count=len(selected), closest_pad_m=closest[0].tolist(),
            pad_distance_m=float(distance[0]), pass_gate=bool(distance[0]<=.0005))
        rows.append(row)
        save_json(a.output/'pad_frames.json',rows)
        np.savez_compressed(a.output/f'{name}_pad.npz',vertices=pad.vertices,faces=pad.faces,
                            hull_vertices=v,hull_faces=data['triangles'])
    if not all(r['pass_gate'] for r in rows):
        raise RuntimeError('Palmar support-point gate failed; no placements or dynamics permitted')


if __name__=='__main__':
    main()
