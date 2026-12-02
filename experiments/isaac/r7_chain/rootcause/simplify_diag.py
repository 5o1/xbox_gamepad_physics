"""Test manifold3d simplify(eps) on the Guide carve: slivers, untouched-face identity, CoACD survival."""
import json, subprocess, sys
from pathlib import Path
import numpy as np, manifold3d
sys.path.insert(0, sys.argv[1] + '/src')
from xbox_gamepad_physics.builders.collision_meshbase_auto import swept
from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import parse_obj, obj_bytes
import trimesh
mb = Path(sys.argv[2]); motion = json.loads(Path(sys.argv[3]).read_text()); policy = sys.argv[4]; out = Path(sys.argv[5]); out.mkdir(parents=True, exist_ok=True)
guide = parse_obj((mb / 'meshes/guide.obj').read_bytes())
_, axis, travel, lower = swept.joint_record(motion, 'guide_press')
V, _ = swept.sweep(guide, axis, lower, travel)
def altitude(v, f):
    t = v[f]; e = np.stack([t[:, 1]-t[:, 0], t[:, 2]-t[:, 1], t[:, 0]-t[:, 2]], 1)
    return np.linalg.norm(np.cross(e[:, 0], -e[:, 2]), axis=1) / np.linalg.norm(e, axis=2).max(1)
for name in ('shell', 'shell_front_plate'):
    piece = parse_obj((mb / f'meshes/{name}.obj').read_bytes())
    keys = {tuple(sorted(map(tuple, piece.vertices[f]))) for f in piece.faces}
    base = swept._manifold(piece) - V
    for eps in (None, 1e-9, 1e-8, 1e-7):
        res = base if eps is None else base.simplify(eps)
        m = res.to_mesh64(); v = np.round(np.asarray(m.vert_properties)[:, :3], 9); f = np.asarray(m.tri_verts, np.int64)
        alt = altitude(v, f)
        kept = sum(1 for face in f if tuple(sorted(map(tuple, v[face]))) in keys)
        path = out / f'{name}_eps{eps}.obj'
        path.write_bytes(obj_bytes(trimesh.Trimesh(v, f, process=False)))
        r = subprocess.run([sys.executable, sys.argv[6], 'run', str(path), policy], capture_output=True, text=True)
        print(name, 'eps', eps, 'tris', len(f), 'min altitude %.2e' % alt.min(), 'n<1e-7', int((alt < 1e-7).sum()), 'input faces kept', kept, 'of', len(piece.faces), 'coacd rc', r.returncode, (r.stdout.strip().splitlines() or [''])[-1], flush=True)
