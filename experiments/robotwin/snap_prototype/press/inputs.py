"""P0 frozen-input receipt and default G20 URDF-loader collision readback."""
import argparse
import faulthandler
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path

import numpy as np
import sapien

from ..v3.run import launch_receipt
from ..run_sapien import save_json


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    faulthandler.enable(all_threads=True)
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--g20', type=Path, required=True)
    p.add_argument('--v3-root', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--collision-only', action='store_true')
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    save_json(a.output/'launch.json', launch_receipt())
    receipt = json.loads((a.v3_root/'input_receipt.json').read_text())
    checks = []
    expected = {
        'linkerhand_g20_left.urdf': '51578cb1ece676324983d4076aae6de8d9c623cf437df786f4322134d0c7d305',
        'meshes/index_distal.STL': '130639135efbb5cd2773c18b481fcea45afe3bfd5dc8279a28a18a6b518779db',
        'meshes/thumb_distal.STL': '0812eea8d86179c70f00070e3142595e1b5cea231a5c606c78744041d7acd9ba',
    }
    for name, value in expected.items():
        checks.append(dict(path=str(a.g20/name), expected=value, actual=sha(a.g20/name)))
    for field in ('urdf', 'native_library'):
        checks.append(dict(path=receipt[field], expected=receipt[field+'_sha256'],
                           actual=sha(receipt[field])))
    resources = Path(receipt['s7_resource_root_identified_from_task_r'])
    checks.append(dict(path=str(resources/'robotwin/full_controls/manifest.json'),
        expected='4f9bae3e25db4addf9c51702816445b0c1de32342bb356657b4e9ce424cd2e51',
        actual=sha(resources/'robotwin/full_controls/manifest.json')))
    historical = json.loads((a.v3_root/'revision1/v4_inputs.json').read_text())
    for row in historical['checks']:
        checks.append(dict(path=row['current'], expected=row['expected'], actual=sha(row['current'])))
    record = dict(checks=checks, pass_gate=all(r['actual']==r['expected'] for r in checks),
                  wheel=importlib.metadata.version('sapien'), inputs_from_v3=receipt,
                  resources=str(resources))
    save_json(a.output/'input_hashes.json', record)
    if not record['pass_gate'] or record['wheel'] != '3.0.3+concon.physx5.6.1.a3.l2dev1':
        raise RuntimeError('P0 input or wheel gate failed; see input_hashes.json')
    print('P0: before set_scene_config', flush=True)
    sapien.physx.set_scene_config(cpu_workers=0, enable_tgs=True, gravity=[0,0,0],
                                 enable_external_forces_every_iteration=True)
    print('P0: before CPU scene construction', flush=True)
    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    print('P0: before create_urdf_loader', flush=True)
    loader = scene.create_urdf_loader()
    defaults = {k: getattr(loader, k) for k in ('fix_root_link', 'scale',
        'load_multiple_collisions_from_file', 'multiple_collisions_decomposition',
        'collision_is_visual', 'revolute_unwrapped')}
    save_json(a.output/'loader_options.json', defaults)
    print('P0: before default loader.load', flush=True)
    collision_records = []
    if a.collision_only:
        original = loader._build_link
        def build_without_visuals(link, builder):
            visuals = list(link.visuals)
            link.visuals.clear()
            try:
                original(link, builder)
            finally:
                link.visuals.extend(visuals)
            collision_records.append(dict(link=link.name, removed_visuals=len(visuals), records=[
                dict(filename=r.filename, type=r.type, scale=list(map(float,r.scale)),
                     pose=np.asarray(r.pose.to_transformation_matrix()).tolist(),
                     density=float(r.density)) for r in builder.collision_records]))
        loader._build_link = build_without_visuals
    art = loader.load(str(a.g20/'linkerhand_g20_left.urdf'))
    save_json(a.output/'collision_records.json', dict(options=defaults,
        method='Temporarily empty parsed Link.visuals during original URDFLoader._build_link; restore after call',
        collision_handling='Original loader _build_link collision code, unchanged', links=collision_records))
    print('P0: loader.load returned', flush=True)
    rows = []
    for name in ('index_distal', 'thumb_distal'):
        link = next(l for l in art.get_links() if l.name == name)
        shapes = link.get_collision_shapes()
        row = dict(link=name, shapes=[], mass=float(link.mass),
            cmass_pose=[*map(float,link.cmass_local_pose.p),*map(float,link.cmass_local_pose.q)],
            principal_inertia=link.inertia.tolist())
        for i,s in enumerate(shapes):
            print(f'P0: {name} shape {i}: {type(s).__name__}', flush=True)
            item = dict(type=type(s).__name__, pose=[*map(float,s.local_pose.p),*map(float,s.local_pose.q)])
            if isinstance(s, sapien.physx.PhysxCollisionShapeConvexMesh):
                vertices = np.asarray(s.vertices)
                triangles = np.asarray(s.triangles)
                item.update(vertices=len(vertices), triangles=len(triangles), scale=s.scale.tolist())
                np.savez_compressed(a.output/f'{name}_{i}.npz', vertices=vertices,
                    triangles=triangles, scale=s.scale, pose=s.local_pose.to_transformation_matrix())
            row['shapes'].append(item)
        row['pass_gate'] = len(shapes)==1 and isinstance(shapes[0], sapien.physx.PhysxCollisionShapeConvexMesh)
        rows.append(row)
    save_json(a.output/'default_loader.json', dict(default_options=defaults, links=rows,
        flag=bool(scene.physx_system.get_enable_external_forces_every_iteration()),
        simulation_steps=0, pass_gate=all(r['pass_gate'] for r in rows)))
    print(json.dumps(rows, indent=2), flush=True)
    scene.clear()
    if not all(r['pass_gate'] for r in rows):
        raise RuntimeError('P0 shape is not a single convex hull; stop and ask')


if __name__ == '__main__':
    main()
