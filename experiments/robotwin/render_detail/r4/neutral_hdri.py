"""Write a luminance-only copy of the packed Boiler Room EXR at native size."""

import json
from pathlib import Path
import subprocess
import sys

import bpy
import numpy as np

run = Path(sys.argv[sys.argv.index("--")+1])
file = run / "work/boiler_room_4k.exr"
image = bpy.data.images.load(str(file), check_existing=False)
assert image.colorspace_settings.name == "Linear Rec.709"
w, h = image.size
data = np.empty((h,w,4), dtype=np.float32)
image.pixels.foreach_get(data.reshape(-1))
y = data[..., :3] @ np.array([.2126,.7152,.0722], dtype=np.float32)
data[..., :3] = y[..., None]
out = run / "r4/work/boiler_room_luminance.exr"
planar = np.ascontiguousarray(data[::-1].transpose(2,0,1)[[1,2,0,3]], dtype="<f4")
subprocess.run(["ffmpeg","-hide_banner","-loglevel","error","-y","-f","rawvideo",
                "-pixel_format","gbrapf32le","-video_size",f"{w}x{h}","-i","pipe:0",
                "-frames:v","1","-c:v","exr","-format","half","-compression","zip16",
                "-threads","1","-update","1",str(out)], input=planar.tobytes(),check=True)
decoded = bpy.data.images.load(str(out), check_existing=False)
actual = np.empty_like(data)
decoded.pixels.foreach_get(actual.reshape(-1))
assert decoded.size[:] == (w,h)
assert np.array_equal(actual[...,0],actual[...,1]) and np.array_equal(actual[...,0],actual[...,2])
relative = np.abs(actual[...,0] - y)
assert np.max(relative / np.maximum(1.,np.abs(y))) < .001
(run / "r4/output/neutral_hdri.json").write_text(json.dumps({
    "width": w, "height": h, "coefficients": [.2126,.7152,.0722],
    "linear_rgb_equal": True, "max_error_over_max_one_and_luminance": float((relative/np.maximum(1.,np.abs(y))).max()),
    "peak_input_luminance": float(y.max()), "peak_saved_luminance": float(actual[...,0].max()),
}, indent=2) + "\n")
