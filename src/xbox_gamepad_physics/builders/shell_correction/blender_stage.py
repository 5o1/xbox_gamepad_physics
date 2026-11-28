"""Blender subprocess entry for author import, correction and body-only export."""
import json
from pathlib import Path
import sys

import bpy
import numpy as np

# Blender's --python execution does not establish a package import context.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from xbox_gamepad_physics.builders.shell_correction.stage import apply, RAW_NORMAL_ATTRIBUTE
from xbox_gamepad_physics.builders.shell_correction.glb import read, primitive_arrays
from xbox_gamepad_physics.builders.shell_correction.normal_encoding import write_corner_normals


def _triangle_key(points):
    return min(tuple(np.roll(points, -shift, axis=0).reshape(-1)) for shift in range(3))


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
    raw = None
    if RAW_NORMAL_ATTRIBUTE in mesh.attributes:
        graph = bpy.context.evaluated_depsgraph_get()
        evaluated = obj.evaluated_get(graph)
        triangles = evaluated.to_mesh(preserve_all_data_layers=True, depsgraph=graph)
        triangles.calc_loop_triangles()
        conversion = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=np.float32)
        raw = {}
        for triangle in triangles.loop_triangles:
            positions = np.asarray([triangles.vertices[triangles.loops[li].vertex_index].co
                                    for li in triangle.loops], dtype=np.float32) @ conversion.T
            normals = np.asarray([triangles.attributes[RAW_NORMAL_ATTRIBUTE].data[li].vector
                                  for li in triangle.loops], dtype=np.float32) @ conversion.T
            key = _triangle_key(positions)
            if key in raw:
                raise ValueError("Ambiguous position triangle while exporting proxy normals")
            raw[key] = (positions, normals)
        evaluated.to_mesh_clear()
    bpy.ops.export_scene.gltf(
        filepath=str(path), export_format="GLB", use_selection=True, export_yup=True, export_apply=True,
        export_normals=True, export_tangents=True, export_texcoords=True, export_materials="PLACEHOLDER",
        export_animations=False, export_skins=False, export_morph=False, export_extras=False,
        export_attributes=False)
    bpy.data.objects.remove(obj, do_unlink=True)
    if raw is not None:
        document, binary = read(path)
        attributes, indices = primitive_arrays(document, binary, document["meshes"][0]["primitives"][0])
        field = []
        for triangle in indices.reshape(-1, 3):
            target = attributes["POSITION"][triangle]
            source_positions, source_normals = raw[_triangle_key(target)]
            for shift in range(3):
                if np.array_equal(np.roll(source_positions, -shift, axis=0), target):
                    field.append(np.roll(source_normals, -shift, axis=0))
                    break
            else:
                raise ValueError("Proxy normal corner correspondence is unavailable")
        encoded = Path(str(path) + ".raw-normals.glb")
        write_corner_normals(path, encoded, np.asarray(field, dtype=np.float32))
        encoded.replace(path)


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
