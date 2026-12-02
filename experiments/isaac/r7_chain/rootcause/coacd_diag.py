"""Find the carved-shell triangles that crash CoACD's manifold check; test candidate cleanups (subprocess per run)."""
import json, subprocess, sys
from pathlib import Path
import numpy as np
mode = sys.argv[1]
if mode == 'run':  # child: run coacd on an OBJ with the policy parameters
    import coacd, inspect
    from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import parse_obj
    policy = json.loads(Path(sys.argv[3]).read_text())['collision_policy']
    m = parse_obj(Path(sys.argv[2]).read_bytes())
    defaults = {n: p.default for n, p in inspect.signature(coacd.run_coacd).parameters.items() if n != 'mesh'}
    params = {**defaults, **policy['coacd']['parameters'], 'threshold': policy['coacd']['default_threshold']}
    parts = coacd.run_coacd(coacd.Mesh(np.asarray(m.vertices), np.asarray(m.faces, np.int32)), **params)
    print('hulls', len(parts)); sys.exit(0)
from xbox_gamepad_physics.builders.collision_meshbase_auto.geometry import parse_obj, obj_bytes
src = Path(sys.argv[2]); policy = sys.argv[3]; out = Path(sys.argv[4]); out.mkdir(parents=True, exist_ok=True)
details = json.loads((src.parent.parent / 'generation_details.json').read_text())
name = src.stem
m = parse_obj(src.read_bytes())
t = m.vertices[m.faces]
e = np.stack([t[:, 1] - t[:, 0], t[:, 2] - t[:, 1], t[:, 0] - t[:, 2]], 1)
area2 = np.linalg.norm(np.cross(e[:, 0], -e[:, 2]), axis=1)
alt = area2 / np.linalg.norm(e, axis=2).max(1)
kind = np.asarray(details['components'][name]['swept_carve']['final_face_kind'])
order = np.argsort(alt)
print('lowest altitudes (m) and kinds:', [(int(i), float(alt[i]), kind[i]) for i in order[:12]])
def child(path):
    r = subprocess.run([sys.executable, __file__, 'run', str(path), policy], capture_output=True, text=True)
    return r.returncode, (r.stdout.strip().splitlines() or [''])[-1]
print('as published', child(src))
