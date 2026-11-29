"""One persistent Blender/Cycles renderer; one JSON request per stdin line.

Start with the packaged approved .blend open. Camera, world, render settings
and the controls come from that scene. With ``-- --shell-source GLB`` the
shell (Controller Body) mesh and material come from that selected source GLB,
imported into the approved scene as in the R7 review renders; without it the
packed shell is used unchanged. Requests change only part poses, camera and
viewport size.
"""
import argparse
import base64
import json
import math
from pathlib import Path
import re
import sys
import tempfile

import bpy
from mathutils import Matrix, Quaternion

if bpy.app.version[:2] != (4, 5):
    raise RuntimeError("viewer requires Blender 4.5")

SHELL_PREFIX = 'Controller Body'
parser = argparse.ArgumentParser(description='Viewer Cycles worker')
parser.add_argument('--shell-source', type=Path,
                    help='Selected source GLB whose shell replaces the packed shell')
args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else [])

scene = bpy.context.scene
assert scene.render.engine == 'CYCLES'
scene.frame_set(0)
originals = list(scene.objects)
helpers = {p.custom_shape for o in originals if o.type == 'ARMATURE' for p in o.pose.bones if p.custom_shape}
objects = sorted((o for o in originals if o.type == 'MESH' and o not in helpers), key=lambda o:o.name)
assert len(objects) == 16
sources = {obj: obj for obj in objects}
imported = []
if args.shell_source is not None:
    shells = [obj for obj in objects if obj.name.startswith(SHELL_PREFIX)]
    if len(shells) != 1:
        raise RuntimeError(f'approved scene has {len(shells)} {SHELL_PREFIX} parts; expected one')
    world, camera, lights = scene.world, scene.camera, {o for o in originals if o.type == 'LIGHT'}
    previous = set(scene.objects)
    bpy.ops.import_scene.gltf(filepath=str(args.shell_source), disable_bone_shape=True)
    scene.frame_set(0)
    imported = [o for o in scene.objects if o not in previous]
    if scene.world != world or scene.camera != camera or {o for o in scene.objects if o.type == 'LIGHT'} != lights:
        raise RuntimeError('shell source import changed the approved camera, world or lights')
    replacements = [o for o in imported if o.type == 'MESH' and o.name.startswith(SHELL_PREFIX)]
    if len(replacements) != 1:
        raise RuntimeError(f'{args.shell_source}: {len(replacements)} {SHELL_PREFIX} meshes; expected one')
    sources[shells[0]] = replacements[0]
graph = bpy.context.evaluated_depsgraph_get()
parts = {}
for index, obj in enumerate(objects):
    # Name and index stay those of the approved part, which the browser poses.
    evaluated = sources[obj].evaluated_get(graph)
    mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=graph)
    transform = evaluated.matrix_world.copy()
    mesh.transform(transform)
    if transform.to_3x3().determinant() < 0:
        mesh.flip_normals()
    name = obj.name.split('_XBox Gamepad')[0]
    name = f'{index:02d}_{re.sub(r"[^a-zA-Z0-9_-]", "_", name)}_VISUAL_UNCALIBRATED'
    static = bpy.data.objects.new(name, mesh)
    scene.collection.objects.link(static)
    parts[name] = static
    if obj.name.startswith(SHELL_PREFIX):
        print('XGP_SHELL ' + json.dumps({
            'part': name, 'source': str(args.shell_source) if args.shell_source else None,
            'vertices': len(mesh.vertices),
            'materials': [material.name for material in mesh.materials if material]}), flush=True)
for obj in originals:
    if obj.type in ('MESH', 'ARMATURE'):
        bpy.data.objects.remove(obj, do_unlink=True)
for obj in imported:
    bpy.data.objects.remove(obj, do_unlink=True)

prefs = bpy.context.preferences.addons['cycles'].preferences
try:
    prefs.compute_device_type = 'CUDA'
    prefs.get_devices()
    gpu = next((d for d in prefs.devices if d.type == 'CUDA'), None)
    for device in prefs.devices:
        device.use = device == gpu
    scene.cycles.device = 'GPU' if gpu else 'CPU'
except TypeError:
    scene.cycles.device = 'CPU'
scene.render.use_persistent_data = True
conversion = Matrix.Rotation(math.pi / 2, 4, 'X')
inverse_conversion = conversion.inverted()
camera = scene.camera
with tempfile.TemporaryDirectory(prefix='xgp-cycles-') as directory:
    scene.render.filepath = str(Path(directory) / 'frame.png')
    print('XGP_READY', flush=True)
    for line in sys.stdin:
        try:
            request = json.loads(line)
            for name, values in request['parts'].items():
                # Browser part matrices are glTF Y-up, vertices in this scene Z-up.
                matrix = Matrix([values[i:i+4] for i in range(0, 16, 4)]).transposed()
                parts[name].matrix_world = conversion @ matrix @ inverse_conversion
            camera.location = request['camera']['position']
            x, y, z, w = request['camera']['quaternion']
            camera.rotation_mode = 'QUATERNION'
            camera.rotation_quaternion = Quaternion((w, x, y, z))
            camera.data.type = 'PERSP'
            camera.data.sensor_fit = 'VERTICAL'
            camera.data.angle = math.radians(request['camera']['fov'])
            scene.render.resolution_x, scene.render.resolution_y = request['size']
            bpy.ops.render.render(write_still=True)
            payload = base64.b64encode(Path(scene.render.filepath).read_bytes()).decode('ascii')
            print('XGP_FRAME ' + payload, flush=True)
        except Exception as error:
            print('XGP_ERROR ' + str(error), flush=True)
