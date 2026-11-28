"""Save two CPU Cycles comparison figures; raw view buffers stay in RAM."""
import argparse
import io
import json
import os
from pathlib import Path
import sys
import time
import struct
import subprocess


def combine(arguments):
    from PIL import Image, ImageDraw
    payload = sys.stdin.buffer.read()
    length = struct.unpack_from('<Q', payload)[0]
    first = Image.open(io.BytesIO(payload[8:8 + length])).convert('RGB')
    second = Image.open(io.BytesIO(payload[8 + length:])).convert('RGB')
    width, height = first.size
    figure = Image.new('RGB', (width * 2, height + 40), '#202020')
    figure.paste(first, (0, 40))
    figure.paste(second, (width, 40))
    draw = ImageDraw.Draw(figure)
    draw.text((15, 12), 'Upstream | CPU Cycles | ' + arguments[1], fill='white')
    draw.text((width + 15, 12), 'D7 stage output | CPU Cycles | ' + arguments[1], fill='white')
    figure.save(arguments[0])


def extract_left(path):
    from PIL import Image
    with Image.open(path) as image:
        panel = image.crop((0, 40, image.width // 2, image.height))
        buffer = io.BytesIO()
        panel.save(buffer, format='PNG')
    sys.stdout.buffer.write(buffer.getvalue())


def main():
    import bpy
    from mathutils import Vector
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resource', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--image-python', required=True, type=Path)
    parser.add_argument('--reference-figure', type=Path,
                        help='Reuse a prior CPU upstream panel; render only the updated left bend')
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:])
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    scene.frame_set(0)
    approved_camera = scene.camera
    helpers = {p.custom_shape for obj in scene.objects if obj.type == 'ARMATURE'
               for p in obj.pose.bones if p.custom_shape}
    upstream = [obj for obj in scene.objects if obj.type == 'MESH' and obj not in helpers]
    previous = set(scene.objects)
    bpy.ops.import_scene.gltf(filepath=str(args.resource / 'xbox_one_s_controllergamepad_animated.retextured.glb'),
                              disable_bone_shape=True)
    scene.frame_set(0)
    stage = [obj for obj in scene.objects if obj not in previous and obj.type == 'MESH']
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    if hasattr(scene.cycles, 'denoising_use_gpu'):
        scene.cycles.denoising_use_gpu = False
    scene.render.image_settings.file_format = 'PNG'
    scene.render.image_settings.color_mode = 'RGBA'
    scene.render.resolution_percentage = 100
    camera_data = bpy.data.cameras.new('CPU left-bend comparison')
    camera_data.lens = 50
    camera_data.clip_start = .001
    camera_data.clip_end = 100
    camera = bpy.data.objects.new(camera_data.name, camera_data)
    scene.collection.objects.link(camera)
    center = Vector((-24, -18.5, -3.5)) / 56.04722
    camera.location = center + Vector((-.1, -.8, -.8)).normalized() * 38 / 56.04722
    camera.rotation_euler = (center - camera.location).to_track_quat('-Z', 'Y').to_euler()
    record = {'device': 'CPU', 'world': scene.world.name, 'samples': scene.cycles.samples,
              'resource': str(args.resource),
              'blender': bpy.app.version_string, 'view': scene.view_settings.view_transform,
              'exposure': scene.view_settings.exposure, 'gamma': scene.view_settings.gamma,
              'saved_comparison_images': 1 if args.reference_figure else 2,
              'CPU_view_evaluations': 1 if args.reference_figure else 4,
              'reused_upstream_CPU_figure': str(args.reference_figure) if args.reference_figure else None,
              'raw_image_files_written': 0, 'budget': 3,
              'upstream_parts': len(upstream), 'stage_parts': len(stage), 'views': []}

    def view(parts, cam, width, height):
        for obj in scene.objects:
            if obj.type in ('MESH', 'ARMATURE'):
                obj.hide_render = True
        for obj in parts:
            obj.hide_render = False
        scene.camera = cam
        scene.render.resolution_x, scene.render.resolution_y = width, height
        started = time.monotonic()
        bpy.ops.render.render(write_still=False)
        # save_render applies exactly the scene's color management. Linux memfd
        # avoids writing an extra raw image outside the two comparison figures.
        descriptor = os.memfd_create('shell-texture-CPU-view')
        try:
            bpy.data.images['Render Result'].save_render(filepath=f'/proc/self/fd/{descriptor}', scene=scene)
            os.lseek(descriptor, 0, os.SEEK_SET)
            with os.fdopen(os.dup(descriptor), 'rb') as stream:
                image = stream.read()
        finally:
            os.close(descriptor)
        record['views'].append({'width': width, 'height': height,
                                'wall_time_seconds': time.monotonic() - started})
        return image

    cases = [('bend_left_grip', camera, 1200, 800)] if args.reference_figure else [
        ('approved_camera', approved_camera, 1400, 1000), ('bend_left_grip', camera, 1200, 800)]
    for name, cam, width, height in cases:
        first = subprocess.check_output([str(args.image_python), str(Path(__file__).resolve()),
                                        '--extract-left', str(args.reference_figure)]) if args.reference_figure else view(upstream, cam, width, height)
        second = view(stage, cam, width, height)
        subprocess.run([str(args.image_python), str(Path(__file__).resolve()), '--combine',
                        str(output / (name + '.png')), name],
                       input=struct.pack('<Q', len(first)) + first + second, check=True)
    (output / 'settings.json').write_text(json.dumps(record, indent=2) + '\n')


if __name__ == '__main__':
    if '--combine' in sys.argv:
        combine(sys.argv[sys.argv.index('--combine') + 1:])
    elif '--extract-left' in sys.argv:
        extract_left(sys.argv[sys.argv.index('--extract-left') + 1])
    else:
        main()
