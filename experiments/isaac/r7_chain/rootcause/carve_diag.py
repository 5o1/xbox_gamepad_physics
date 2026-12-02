"""Diagnose degenerate faces in the Guide carve (meshbase 75f96604 inputs)."""
import json, sys
from pathlib import Path
import numpy as np, trimesh, manifold3d
sys.path.insert(0, sys.argv[1] + '/src')
from xbox_gamepad_physics.builders.collision_meshbase_auto import swept
from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import parse_obj
mb = Path(sys.argv[2]); motion = json.loads(Path(sys.argv[3]).read_text())
guide = parse_obj((mb / 'meshes/guide.obj').read_bytes())
_, axis, travel, lower = swept.joint_record(motion, 'guide_press')
def zero_area(v, f):
    t = v[f]; return int((np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) == 0).sum())
def area_small(v, f, a=1e-14):
    t = v[f]; return int((0.5*np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) < a).sum())
g = swept._manifold(guide)
hull = g.hull()
print('guide volume', g.volume(), 'hull volume', hull.volume(), 'ratio', g.volume()/hull.volume(), 'tris', g.num_tri())
V, n = swept.sweep(guide, axis, lower, travel)
mv = V.to_mesh64(); vv = np.array(mv.vert_properties)[:, :3]; vf = np.array(mv.tri_verts)
print('V copies', n, 'tris', V.num_tri(), 'zero', zero_area(vv, vf), 'tiny<1e-14', area_small(vv, vf), 'volume', V.volume())
Vs = V.simplify(1e-9)
mv = Vs.to_mesh64(); print('V simplify(1e-9) tris', Vs.num_tri(), 'zero', zero_area(np.array(mv.vert_properties)[:, :3], np.array(mv.tri_verts)), 'volume', Vs.volume())
for name in ('shell', 'shell_front_plate'):
    piece = parse_obj((mb / f'meshes/{name}.obj').read_bytes())
    s = swept._manifold(piece)
    for label, vol in (('copies', V), ('copies+simplify', Vs)):
        out = s - vol; m = out.to_mesh64(); v = np.array(m.vert_properties)[:, :3]; f = np.array(m.tri_verts)
        print(name, label, 'tris', out.num_tri(), 'raw zero', zero_area(v, f), 'tiny', area_small(v, f), 'rounded zero', zero_area(np.round(v, 9), f), 'status', out.status())
print('--- hull of copies')
copies = [g.translate(tuple(float(x) for x in axis * p)) for p in swept.offsets(lower, travel, swept.STEP_M)]
H = manifold3d.Manifold.batch_hull(copies)
mh = H.to_mesh64(); print('H tris', H.num_tri(), 'zero', zero_area(np.array(mh.vert_properties)[:, :3], np.array(mh.tri_verts)), 'volume', H.volume(), 'H - union', H.volume() - V.volume())
for name in ('shell', 'shell_front_plate'):
    piece = parse_obj((mb / f'meshes/{name}.obj').read_bytes())
    s = swept._manifold(piece)
    out = s - H; m = out.to_mesh64(); v = np.array(m.vert_properties)[:, :3]; f = np.array(m.tri_verts)
    print(name, 'hull', 'tris', out.num_tri(), 'raw zero', zero_area(v, f), 'tiny', area_small(v, f), 'rounded zero', zero_area(np.round(v, 9), f), 'removed vol', s.volume() - out.volume())
