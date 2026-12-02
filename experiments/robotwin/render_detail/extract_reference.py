"""Read the approved scene at frame zero and extract its exact packed HDR bytes."""

import hashlib
import json
from pathlib import Path
import sys

import bpy


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def rows(matrix):
    return [list(row) for row in matrix]


root = Path(sys.argv[sys.argv.index("--") + 1])
assert bpy.app.version == (4, 5, 9), bpy.app.version_string
metadata = json.loads((root / "inputs/approved_render.json").read_text())
scene = bpy.context.scene
scene.frame_set(0)
camera = scene.camera
controller = [o for o in scene.objects if o.type == "MESH" and o.name.startswith("Controller Body")]
assert len(controller) == 1
controller = controller[0]
nodes = list(scene.world.node_tree.nodes)
envs = [n for n in nodes if n.type == "TEX_ENVIRONMENT"]
assert len(envs) == 1
env = envs[0]
assert len(env.image.packed_files) == 1
packed = bytes(env.image.packed_file.data)
digest = sha256(packed)
print(f"Packed HDRI {env.image.name}: {len(packed)} bytes, SHA-256 {digest}", flush=True)
if digest != metadata["hdri_sha256"]:
    raise SystemExit(f"CRITICAL GATE 1: expected {metadata['hdri_sha256']}, extracted {digest}")
hdr_path = root / "work" / Path(env.image.name).name
hdr_path.write_bytes(packed)

reference = {
    "blender": bpy.app.version_string,
    "blend_sha256": sha256(Path(bpy.data.filepath).read_bytes()),
    "reference_sha256": sha256((root / "inputs/boiler_room_vertical_fov35_strength_1p0_r7.png").read_bytes()),
    "hdri": {"name": env.image.name, "bytes": len(packed), "sha256": digest,
             "size": list(env.image.size), "magic_hex": packed[:4].hex(),
             "projection": env.projection, "color_space": env.image.colorspace_settings.name},
    "camera_matrix_world": rows(camera.matrix_world),
    "camera_angle_y_degrees": camera.data.angle_y * 180 / 3.141592653589793,
    "camera_data": {"sensor_fit": camera.data.sensor_fit, "shift_x": camera.data.shift_x,
                    "shift_y": camera.data.shift_y},
    "controller": {"name": controller.name, "parent": controller.parent.name if controller.parent else None,
                   "matrix_world": rows(controller.matrix_world)},
    "world_nodes": [{"name": n.name, "type": n.type, "inputs": {
        s.name: (list(s.default_value) if hasattr(s.default_value, "__len__") else s.default_value)
        for s in n.inputs if not s.is_linked and hasattr(s, "default_value")}} for n in nodes],
    "world_links": [[l.from_node.name, l.from_socket.name, l.to_node.name, l.to_socket.name]
                    for l in scene.world.node_tree.links],
}
(root / "work/reference.json").write_text(json.dumps(reference, indent=2) + "\n")
print(json.dumps(reference, indent=2), flush=True)
