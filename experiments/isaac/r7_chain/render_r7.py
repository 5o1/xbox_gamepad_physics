"""Native Isaac RTX review render of one prepared resource tree.

The scene, lighting, RTX settings, capture and display conversion are copied from
the render branch of experiments/isaac/review_b1.py. Differences: the appearance
uses the current standard binding (bind_appearance_to_motion with kinematics, as in
examples/isaac/load_and_read.py and the acceptance runner) instead of an archived
review binding, and the USD uses build_usd's default collision mode. Collision prims
are authored with purpose 'guide' and are not rendered.

Launch through run_remote.sh with --enable_cameras.
"""
import argparse
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--resources', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--label', required=True)
parser.add_argument('--camera-plan', type=Path, required=True)
parser.add_argument('--hdr', type=Path, required=True)
parser.add_argument('--root-mode', choices=['fixed', 'free'], default='fixed')
parser.add_argument('--render-mode', choices=['RaytracedLighting', 'PathTracing'], default='PathTracing')
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
launcher = AppLauncher(args, renderer=args.render_mode)
app = launcher.app


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


args.output.mkdir(parents=True, exist_ok=True)
tag = args.label + '_' + args.render_mode
result = {'label': args.label, 'root_mode': args.root_mode, 'render_mode': args.render_mode, 'status': 'starting',
          'versions': {x: importlib.metadata.version(x) for x in ['isaaclab', 'isaacsim', 'torch']},
          'hdr_sha256': sha256(args.hdr), 'camera_plan_sha256': sha256(args.camera_plan)}


def save():
    (args.output / (tag + '_result.json')).write_text(json.dumps(result, indent=2) + '\n')


try:
    import numpy as np
    import xbox_gamepad_physics
    from xbox_gamepad_physics.motion import motion_from_dict
    from xbox_gamepad_physics.backends.common.appearance import bind_appearance_to_motion, load_appearance
    from xbox_gamepad_physics.backends.common.collision import load_collision_sources
    from xbox_gamepad_physics.backends.common.physical import load_physical
    from xbox_gamepad_physics.isaac import build_usd
    import stick_click_r7  # noqa: F401  installs the logged readback fallback
    from tests.acceptance.isaac.readback import readback_usd

    result['package_file'] = str(Path(xbox_gamepad_physics.__file__).resolve())
    common = args.resources / 'common/xbox_one_s'
    motion = motion_from_dict(json.loads((common / 'motion/full_controls.json').read_text()))
    physical = load_physical(resource_directory=common / 'physical')
    appearance = bind_appearance_to_motion(
        load_appearance(directory=common / 'visual'),
        json.loads((args.resources / 'kinematics/xbox_one_s.json').read_text()), motion)
    collisions = load_collision_sources(directory=common / 'collision')
    artifact = build_usd(args.output / (tag + '.usda'), motion=motion, physical=physical,
                         appearance=appearance, collision_sources=collisions,
                         visual_directory=common / 'visual', root_mode=args.root_mode)
    result['usd'] = readback_usd(artifact, motion=motion, physical=physical, appearance=appearance,
                                 collision_sources=collisions)
    result['materials'] = [m.name for m in appearance.materials]
    save()

    import carb
    import omni.usd
    import omni.replicator.core as rep
    from pxr import UsdGeom, UsdLux, Gf
    from PIL import Image
    plan = json.loads(args.camera_plan.read_text())
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, 'Z')
    stage.DefinePrim('/World/Gamepad', 'Xform').GetReferences().AddReference(str(artifact.usd_path))
    dome = UsdLux.DomeLight.Define(stage, '/World/BoilerRoom')
    dome.CreateTextureFileAttr(str(args.hdr))
    dome.CreateTextureFormatAttr('latlong')
    dome.CreateIntensityAttr(2000.)
    dome.CreateExposureAttr(0.)
    dome.OrientToStageUpAxis()
    camera = UsdGeom.Camera.Define(stage, '/World/Camera')
    camera.CreateFocalLengthAttr(35.)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001, 10.))
    camera_op = camera.AddTransformOp()
    settings = carb.settings.get_settings()
    chosen = {'/rtx/rendermode': args.render_mode, '/rtx/post/aa/op': 3,
              '/rtx/translucency/enabled': True, '/rtx/raytracing/fractionalCutoutOpacity': True,
              '/rtx/pathtracing/fractionalCutoutOpacity': True, '/rtx/pathtracing/spp': 8,
              '/rtx/pathtracing/totalSpp': 64, '/rtx/pathtracing/maxBounces': 8,
              '/rtx/pathtracing/optixDenoiser/enabled': True, '/rtx/indirectDiffuse/enabled': True,
              '/rtx/reflections/enabled': True, '/rtx/sceneDb/ambientLightIntensity': 0.,
              '/rtx/material/omniRtxEnableOpacityOverride': False, '/rtx/multiGpu/enabled': False,
              '/rtx/material/translucencyAsOpacity': False, '/rtx/sceneDb/translucencyAsOpacity': False}
    result['render'] = {'captures': [], 'hdr': '<APPROVED_BOILER_ROOM_HDR>', 'dome_intensity': 2000.,
                        'radiometric_calibration': False,
                        'settings_source': 'experiments/isaac/review_b1.py render branch, unchanged',
                        'display': 'HdrColor linear RGB converted once to standard sRGB; no fitted gain'}
    for view in ['full', 'abxy']:
        v = plan['views'][view]
        w, h = v['resolution']
        aperture = 70 * math.tan(math.radians(v['fovy_degrees']) / 2)
        camera.CreateVerticalApertureAttr(aperture)
        camera.CreateHorizontalApertureAttr(aperture * w / h)
        camera_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*v['position_m']), Gf.Vec3d(*v['target_m']),
                                              Gf.Vec3d(0, 0, 1)).GetInverse())
        product = rep.create.render_product('/World/Camera', (w, h))
        annotator = rep.AnnotatorRegistry.get_annotator('HdrColor', device='cpu')
        annotator.attach([product])
        app.update()
        for k, value in chosen.items():
            settings.set(k, value)
        for _ in range(24):
            app.update()
        raw = annotator.get_data()
        assert isinstance(raw, np.ndarray) and raw.shape == (h, w, 4) and np.isfinite(raw).all()
        linear = np.maximum(raw[..., :3].astype(np.float32), 0)
        rgb = np.where(linear <= .0031308, 12.92 * linear, 1.055 * linear ** (1 / 2.4) - .055)
        filename = tag + '_' + view + '.png'
        Image.fromarray(np.rint(np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(args.output / filename)
        np.save(args.output / (tag + '_' + view + '_linear.npy'), linear)
        result['render']['captures'].append({
            'view': view, 'file': filename, 'png_sha256': sha256(args.output / filename), 'camera': v,
            'settings': {k: settings.get(k) for k in chosen},
            'linear_rgb_minmax': [float(linear.min()), float(linear.max())]})
        save()
        print('CAPTURE ' + filename, flush=True)
    result['status'] = 'passed'
    save()
    print('R7_RENDER_DONE ' + tag, flush=True)
except BaseException as error:
    import traceback
    result.update(status='execution_error', error=type(error).__name__ + ': ' + str(error))
    save()
    (args.output / (tag + '_failure.txt')).write_text(traceback.format_exc())
    raise
finally:
    app.close(skip_cleanup=True)
