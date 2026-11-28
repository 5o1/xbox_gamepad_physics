"""Blender subprocess entry for author import, correction and body-only export."""
import json
from pathlib import Path
import sys

import bpy

# Blender's --python execution does not establish a package import context.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from xbox_gamepad_physics.builders.shell_correction.stage import apply


def export_body(mesh, path):
    scene = bpy.context.scene
    obj = bpy.data.objects.new("Controller Body_XBox Gamepad by Batony Robson_0_export", mesh.copy())
    scene.collection.objects.link(obj)
    triangulate = obj.modifiers.new("tri", "TRIANGULATE")
    triangulate.quad_method = "FIXED"
    triangulate.ngon_method = "BEAUTY"
    if hasattr(triangulate, "keep_custom_normals"):
        triangulate.keep_custom_normals = True
    for other in scene.objects:
        other.select_set(other == obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.gltf(
        filepath=str(path), export_format="GLB", use_selection=True, export_yup=True, export_apply=True,
        export_normals=True, export_tangents=True, export_texcoords=True, export_materials="PLACEHOLDER",
        export_animations=False, export_skins=False, export_morph=False, export_extras=False,
        export_attributes=False)
    bpy.data.objects.remove(obj, do_unlink=True)


def build(author, data, output):
    output = Path(output)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(author))
    bpy.context.scene.frame_set(0)
    stats = apply(data)
    body0 = next(obj for obj in bpy.context.scene.objects if obj.type == "MESH"
                 and obj.name.startswith("Controller Body") and not obj.name.endswith("_v10"))
    body1 = bpy.data.objects[body0.name + "_v10"]
    stats.update(body_object=body0.name, faces_upstream=len(body0.data.polygons),
                 faces_corrected=len(body1.data.polygons),
                 same_world_matrix=all(abs(a - b) < 1e-9 for r0, r1 in zip(body0.matrix_world, body1.matrix_world)
                                       for a, b in zip(r0, r1)))
    export_body(body1.data, output / "body_corrected.glb")
    mesh = body0.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh().copy()
    export_body(mesh, output / "body_upstream_roundtrip.glb")
    (output / "stage.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
    import io_scene_gltf2
    (output / "tools.json").write_text(json.dumps({"blender": bpy.app.version_string,
        "gltf_addon": ".".join(str(v) for v in io_scene_gltf2.bl_info["version"])}))


if __name__ == "__main__":
    build(*sys.argv[sys.argv.index("--") + 1:])
