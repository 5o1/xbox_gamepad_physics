"""Generate deterministic geometry/UVs and the historical export record layout.

N0 shading operations remain ONLY to preserve native export record domains.
Their values are overwritten by the separate NumPy N2w post-process.
"""
import json
from pathlib import Path

from .algorithms import algorithms
from .topology_cleanup import topology_cleanup


def load_parameters(data):
    document = json.loads((Path(data) / "parameters.json").read_text(encoding="utf-8"))
    values = {key: entry["value"] for key, entry in document["parameters"].items()}
    missing = [key for key, value in values.items() if value is None]
    if missing:
        raise ValueError("Missing executable correction values: " + ", ".join(missing))
    return values, document["step_switches"]


def displacement(mesh, world, table, inverse_table_rotation, tree, offsets, scale_mm, values):
    """Apply table-frame nearest-neighbor displacements to the shell vertices."""
    from mathutils import Vector
    inverse_world_rotation = world.to_3x3().inverted()
    matched = moved = 0
    for vertex in mesh.vertices:
        world_point = world @ vertex.co
        _, index, distance = tree.find(table @ (world_point * scale_mm))
        if distance is not None and distance < values["TOL_MM"]:
            matched += 1
            delta = Vector(offsets[index].tolist())
            if delta.length > values["DISPLACEMENT_MIN_MM"]:
                vertex.co = vertex.co + inverse_world_rotation @ ((inverse_table_rotation @ delta) / scale_mm)
                moved += 1
    if moved and mesh.has_custom_normals:
        # Historical layout compatibility, not a true clear of custom data in
        # Blender 4.5.9. Final published normals never use this N0 field.
        mesh.normals_split_custom_set([(0.0, 0.0, 0.0)] * len(mesh.loops))
    return matched, moved


def narrow_face_uv(api, original, mesh, world, scale_mm):
    return api["fix_narrow_face_uv"](original, world, mesh, world, scale_mm)


def latch_uv(api, mesh, world, scale_mm):
    return api["latch_uv_fix"](mesh, world, scale_mm)


def bend_v2(api, mesh, world, scale_mm):
    return api["bend_v2"](mesh, world, scale_mm)


def jack_ring(api, original, mesh, world, scale_mm):
    return api["jack_ring_fix"](mesh, world, scale_mm, original)


def parting_line(api, original, mesh, world, scale_mm):
    return api["parting_line_fix"](mesh, world, scale_mm, original)


def port_frame(api, original, mesh, world, scale_mm):
    return api["port_frame_fix"](mesh, world, scale_mm, original)


def band_flatten(api, original, mesh, world, scale_mm):
    return api["band_flatten"](mesh, world, scale_mm, original)


def repair_tjunctions(api, mesh, world, scale_mm):
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(mesh)
    count = api["repair_tjunctions"](bm, lambda co: scale_mm * (world @ co), lambda q: True)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    return count


def shading_normals(api, mesh, world, scale_mm, values):
    """N0 export-layout compatibility only; final normals are replaced later."""
    import math
    mesh.shade_smooth()
    mesh.set_sharp_from_angle(angle=math.radians(values["SHARP_ANGLE_DEG"]))
    return api["band_normals"](mesh, world, scale_mm)


def apply(data):
    """Copy evaluated frame-zero parts, correcting the body in object-local space."""
    import bpy
    import numpy as np
    from mathutils import Matrix, Vector, kdtree
    values, switches = load_parameters(data)
    log = []

    def logger(*items):
        line = " ".join(str(item) for item in items)
        log.append(line)
        print(line)

    api = algorithms(values, logger)
    with np.load(Path(data) / "v10b_displacement.npz") as archive:
        points, offsets = archive["v0_table_mm"], archive["d_table_mm"]
        table = Matrix(archive["table_from_pad_mm"].tolist())
    inverse_table_rotation = table.to_3x3().inverted()
    scene = bpy.context.scene
    scene.frame_set(0)
    graph = bpy.context.evaluated_depsgraph_get()
    initial = list(scene.objects)
    helpers = {p.custom_shape for obj in initial if obj.type == "ARMATURE"
               for p in obj.pose.bones if p.custom_shape}
    objects = sorted((obj for obj in initial if obj.type == "MESH" and obj not in helpers
                      and "_v10" not in obj.name), key=lambda obj: obj.name)
    if len(objects) != values["EXPECTED_MESH_PARTS"] or not any("Controller Body" in obj.name for obj in objects):
        raise ValueError("Expected the 16-part author controller scene; got %d mesh parts" % len(objects))
    for obj in list(scene.objects):
        if "_v10" in obj.name:
            bpy.data.objects.remove(obj, do_unlink=True)
    graph = bpy.context.evaluated_depsgraph_get()
    originals = list(scene.objects)
    raw_x = [(obj.evaluated_get(graph).matrix_world @ Vector(vertex)).x
             for obj in objects for vertex in obj.evaluated_get(graph).bound_box]
    scale_mm = values["CONTROLLER_WIDTH_MM"] / (max(raw_x) - min(raw_x))
    tree = kdtree.KDTree(len(points))
    for index, point in enumerate(points):
        tree.insert(Vector(point.tolist()), index)
    tree.balance()
    results = {"parts": len(objects), "vertices": 0, "matched": 0, "moved": 0,
               "scale_mm_per_native_unit": scale_mm, "steps": {}, "log": log,
               "normal_field_role": "N0 native export-layout compatibility; overwritten by NumPy N2w"}
    for obj in objects:
        evaluated = obj.evaluated_get(graph)
        mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=graph)
        world = evaluated.matrix_world.copy()
        results["vertices"] += len(mesh.vertices)
        if "Controller Body" in obj.name:
            matched, moved = displacement(mesh, world, table, inverse_table_rotation, tree, offsets, scale_mm, values)
            results.update(matched=matched, moved=moved)
            if moved:
                original = evaluated.to_mesh()
                operations = [
                    ("narrow_face_uv", lambda: narrow_face_uv(api, original, mesh, world, scale_mm)),
                    ("latch_uv", lambda: latch_uv(api, mesh, world, scale_mm)),
                    ("bend_v2", lambda: bend_v2(api, mesh, world, scale_mm)),
                    ("jack_ring_uv", lambda: jack_ring(api, original, mesh, world, scale_mm)),
                    ("parting_line_uv", lambda: parting_line(api, original, mesh, world, scale_mm)),
                    ("port_frame_uv", lambda: port_frame(api, original, mesh, world, scale_mm)),
                    ("band_flatten_uv", lambda: band_flatten(api, original, mesh, world, scale_mm)),
                ]
                for name, operation in operations:
                    if switches.get(name, True):
                        results["steps"][name] = operation()
                        logger(name, results["steps"][name])
                evaluated.to_mesh_clear()
                results["steps"]["repair_tjunctions"] = repair_tjunctions(api, mesh, world, scale_mm)
                results["steps"]["shading_normals"] = shading_normals(api, mesh, world, scale_mm, values)
                if switches.get("topology_cleanup", True):
                    required = ("TOPOLOGY_MINIMUM_HEIGHT_MM", "TOPOLOGY_MAXIMUM_MOVE_MM")
                    if any(key not in values for key in required):
                        raise ValueError("Topology cleanup requires correction data with " + ", ".join(required))
                    results["steps"]["topology_cleanup"] = topology_cleanup(mesh, world, scale_mm, {
                        "minimum_triangle_height_mm": values[required[0]],
                        "maximum_vertex_move_mm": values[required[1]],
                    })
        mesh.update()
        copy = bpy.data.objects.new(obj.name + "_v10", mesh)
        scene.collection.objects.link(copy)
        copy.matrix_world = world
    for obj in originals:
        if obj.type in ("MESH", "ARMATURE"):
            obj.hide_set(True)
            obj.hide_render = True
    return results
