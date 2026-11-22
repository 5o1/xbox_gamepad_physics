"""Q0: all-link PhysX collision readback, CPU only, without a scene step."""
import argparse
from datetime import datetime, timezone
import faulthandler
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import numpy as np
import sapien
from .geometry import LEGAL, URDF_SHA, WHEEL, fk, transform, urdf


def main():
    faulthandler.enable(all_threads=True)
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--g20', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    version = importlib.metadata.version('sapien')
    receipt = dict(time_utc=datetime.now(timezone.utc).isoformat(), wheel=version,
        affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
        loadavg=os.getloadavg(), CUDA_VISIBLE_DEVICES=os.environ.get('CUDA_VISIBLE_DEVICES'),
        simulation_steps=0, urdf_sha256=hashlib.sha256((args.g20/'linkerhand_g20_left.urdf').read_bytes()).hexdigest())
    (args.output/'launch.json').write_text(json.dumps(receipt, indent=2)+'\n')
    if version != WHEEL or receipt['urdf_sha256'] != URDF_SHA:
        raise ValueError('Unexpected wheel or URDF hash; inspect launch.json')
    names, joints = urdf(args.g20/'linkerhand_g20_left.urdf')
    expected = fk(joints)
    sapien.physx.set_scene_config(cpu_workers=0, enable_tgs=True, gravity=[0, 0, 0],
                                 enable_external_forces_every_iteration=True)
    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    loader = scene.create_urdf_loader()
    options = {k: getattr(loader, k) for k in ('fix_root_link', 'scale',
        'load_multiple_collisions_from_file', 'multiple_collisions_decomposition',
        'collision_is_visual', 'revolute_unwrapped')}
    records = []
    original = loader._build_link

    def collision_only(link, builder):
        visuals = list(link.visuals)
        link.visuals.clear()
        try:
            original(link, builder)
        finally:
            link.visuals.extend(visuals)
        records.append(dict(link=link.name, removed_visuals=len(visuals), records=[dict(
            filename=r.filename, type=r.type, scale=list(map(float, r.scale)),
            pose=np.asarray(r.pose.to_transformation_matrix()).tolist(), density=float(r.density))
            for r in builder.collision_records]))
    loader._build_link = collision_only
    art = loader.load(str(args.g20/'linkerhand_g20_left.urdf'))
    art.set_qpos(np.zeros(art.dof))
    arrays = {}
    rows = []
    for link in art.get_links():
        name = link.name
        pose = link.pose
        # Normalize the read-back quaternion before comparison; matrix float32
        # orthogonality roundoff must not be mistaken for a rotation error.
        w, x, y, z = np.asarray(pose.q, dtype=float)/np.linalg.norm(pose.q)
        R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        relative = expected[name][:3, :3].T @ R
        theta = float(np.arctan2(np.linalg.norm([relative[2, 1]-relative[1, 2],
            relative[0, 2]-relative[2, 0], relative[1, 0]-relative[0, 1]])/2,
            (np.trace(relative)-1)/2))
        position_error = float(np.linalg.norm(np.asarray(pose.p)-expected[name][:3, 3]))
        shapes = []
        arrays[name+'__sapien_q0'] = pose.to_transformation_matrix()
        arrays[name+'__urdf_q0'] = expected[name]
        for k, s in enumerate(link.get_collision_shapes()):
            key = f'{name}__shape{k}'
            item = dict(type=type(s).__name__, local_pose_p_m=np.asarray(s.local_pose.p).tolist(),
                local_pose_q_wxyz=np.asarray(s.local_pose.q).tolist(), key=key)
            arrays[key+'__pose'] = s.local_pose.to_transformation_matrix()
            if isinstance(s, sapien.physx.PhysxCollisionShapeConvexMesh):
                vertices, triangles, scale = np.asarray(s.vertices), np.asarray(s.triangles), np.asarray(s.scale)
                arrays[key+'__vertices'] = vertices
                arrays[key+'__triangles'] = triangles
                arrays[key+'__scale'] = scale
                arrays[key+'__link_vertices'] = transform(vertices*scale, arrays[key+'__pose'])
                item.update(vertex_count=len(vertices), triangle_count=len(triangles), scale=scale.tolist())
            shapes.append(item)
        rows.append(dict(link=name, shapes=shapes, shape_count=len(shapes),
            sapien_q0_p_m=np.asarray(pose.p).tolist(), sapien_q0_q_wxyz=np.asarray(pose.q).tolist(),
            fk_position_error_m=position_error, fk_rotation_error_rad=theta))
        print(name, len(shapes), position_error, theta, flush=True)
    summary = dict(launch=receipt, loader_options=options, collision_records=records, links=rows,
        link_names=names, active_joints=[j.name for j in art.get_active_joints()],
        method='RP-2: temporarily clear parsed Link.visuals; original collision code and defaults unchanged',
        mesh_sha256={str(p.relative_to(args.g20)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted((args.g20/'meshes').glob('*')) if p.is_file()})
    np.savez_compressed(args.output/'hulls_q0.npz', **arrays)
    (args.output/'q0_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    scene.clear()
    legal = sum(LEGAL.values(), [])
    bad = [r['link'] for r in rows if r['link'] in legal and (r['shape_count'] != 1 or
        r['shapes'][0]['type'] != 'PhysxCollisionShapeConvexMesh')]
    if bad:
        raise RuntimeError(f'Legal links without exactly one convex hull: {bad}; STOP AND ASK')
    if len(rows) != 22 or max(r['fk_position_error_m'] for r in rows)>1e-6 or max(r['fk_rotation_error_rad'] for r in rows)>1e-6:
        raise RuntimeError('Link count or FK tolerance failure; STOP AND ASK')


if __name__ == '__main__':
    main()
