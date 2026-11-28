"""Export the sixteen authored parts in the historical fixture table frame (mm).

Blender evaluates the author GLB at frame zero, including its rig, just as the
static-visual exporter does. The Blender world frame is the pad frame used by
``textured_port.py``: importing glTF applies the same +90 degree X rotation as
the visual parts' ``local_pose``. No mechanical dimensions are inferred here.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile


def transform_to_table(vertices, meters_per_native_unit, table_from_pad_mm):
    """Convert evaluated source-world pad coordinates to table coordinates."""
    import numpy as np
    points = np.asarray(vertices, dtype=np.float64) * meters_per_native_unit * 1000.0
    table = np.asarray(table_from_pad_mm, dtype=np.float64)
    if table.shape != (4, 4) or not np.isfinite(table).all():
        raise ValueError("table_from_pad_mm must be a finite 4x4 matrix")
    return points @ table[:3, :3].T + table[:3, 3]


def geometry_report(vertices, faces):
    """Count geometric edges after exact coordinate welding (UV seams ignored)."""
    import numpy as np
    import trimesh
    welded, inverse = np.unique(vertices, axis=0, return_inverse=True)
    triangles = inverse[np.asarray(faces)]
    edges = np.sort(np.concatenate((triangles[:, [0, 1]], triangles[:, [1, 2]],
                                    triangles[:, [2, 0]])), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    mesh = trimesh.Trimesh(welded, triangles, process=False)
    return {"watertight": bool(mesh.is_watertight),
            "open_edge_count": int((counts == 1).sum()),
            "nonmanifold_edge_count": int((counts > 2).sum()),
            "triangle_count": int(len(faces)),
            "vertices_after_exact_position_weld": int(len(welded))}


def _blender_worker(source, output):
    """Evaluate native geometry; called only by the requested Blender process."""
    import bpy
    import numpy as np
    from xbox_gamepad_physics.builders.build_kinematics import PART_TO_CONTROL
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(source))
    bpy.context.scene.frame_set(0)
    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    objects = [obj for obj in bpy.context.scene.objects if obj.type == "MESH"
               and obj.name.split("_XBox Gamepad")[0] in PART_TO_CONTROL]
    names = [obj.name.split("_XBox Gamepad")[0] for obj in objects]
    if len(objects) != 16 or set(names) != set(PART_TO_CONTROL):
        raise ValueError(f"Expected the sixteen named author parts; got {names}")
    arrays, records = {}, []
    for index, obj in enumerate(sorted(objects, key=lambda item: item.name)):
        evaluated = obj.evaluated_get(graph)
        mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True,
                                              depsgraph=graph)
        matrix = evaluated.matrix_world.copy()
        mesh.transform(matrix)
        if matrix.to_3x3().determinant() < 0:
            mesh.flip_normals()
        mesh.calc_loop_triangles()
        arrays[f"vertices_{index}"] = np.asarray([tuple(v.co) for v in mesh.vertices], dtype=np.float64)
        arrays[f"faces_{index}"] = np.asarray([tuple(t.vertices) for t in mesh.loop_triangles], dtype=np.int64)
        records.append({"name": obj.name.split("_XBox Gamepad")[0],
                        "source_object": obj.name, "array_index": index})
        bpy.data.meshes.remove(mesh)
    np.savez(output / "parts.npz", **arrays)
    (output / "parts.json").write_text(json.dumps({"parts": records, "blender": bpy.app.version_string}))


def export_fixture_stl(source, data, output, blender, kinematics):
    """Write assembly STL, shell STL and a per-part topology/provenance report.

    Scale comes exclusively from the caller's built kinematics profile. It is
    the width-fit estimate from build_kinematics, never an STL-derived fit.
    The table matrix comes directly from the correction NPZ.
    """
    import numpy as np
    import trimesh
    source, data, output = Path(source), Path(data), Path(output)
    kinematics = Path(kinematics)
    profile = json.loads(kinematics.read_text())
    scale = profile["visual"]["meters_per_native_unit"]
    if isinstance(scale, bool) or not isinstance(scale, (float, int)) or not np.isfinite(scale) or scale <= 0:
        raise ValueError("kinematics.visual.meters_per_native_unit must be finite and positive")
    displacement = data / "v10b_displacement.npz" if data.is_dir() else data
    with np.load(displacement, allow_pickle=False) as archive:
        table = archive["table_from_pad_mm"].copy()
    output.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix=".fixture-", dir=output) as temp:
        scratch = Path(temp)
        command = [str(blender), "--background", "--python-exit-code", "1", "--python",
                   str(Path(__file__).resolve()), "--", "--worker", str(source.resolve()), str(scratch)]
        subprocess.run(command, check=True)
        records = json.loads((scratch / "parts.json").read_text())
        report_parts, meshes, shell = [], [], None
        with np.load(scratch / "parts.npz", allow_pickle=False) as archive:
            for part in records["parts"]:
                index = part["array_index"]
                vertices = transform_to_table(archive[f"vertices_{index}"], scale, table)
                faces = archive[f"faces_{index}"]
                if not np.isfinite(vertices).all():
                    raise ValueError(f"{part['name']}: non-finite evaluated geometry")
                mesh = trimesh.Trimesh(vertices, faces, process=False)
                meshes.append(mesh)
                if part["name"] == "Controller Body":
                    shell = mesh
                report_parts.append({**part, **geometry_report(vertices, faces)})
        assembly_path, shell_path = output / "controller_assembly.stl", output / "controller_shell.stl"
        trimesh.util.concatenate(meshes).export(assembly_path)
        shell.export(shell_path)
        report = {"schema_version": 1, "source": str(source.resolve()),
                  "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                  "source_frame": 0, "frame": "fixture_table_up", "unit": "mm",
                  "scale_source": str(kinematics.resolve()) + "#visual.meters_per_native_unit",
                  "scale_method": "caller-provided built kinematics profile; width-fit visual estimate",
                  "meters_per_native_unit": scale,
                  "table_frame_source": str(displacement.resolve()) + "#table_from_pad_mm",
                  "table_from_pad_mm": table.tolist(),
                  "frame_derivation": "GLB evaluated Blender world is pad Z-up; equivalent to visual glTF vertices rotated by local_pose +pi/2 about X, then scaled and transformed by table_from_pad_mm",
                  "topology_method": "exact coordinate weld; count unordered triangle-edge incidences",
                  "tools": {"blender": records["blender"], "numpy": np.__version__, "trimesh": trimesh.__version__},
                  "parts": report_parts,
                  "files": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (assembly_path, shell_path)},
                  "limitations": "Visual proxy STL; open edges are reported, not repaired. No contact or physical calibration claim."}
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True, help="Correction data directory or displacement NPZ")
    parser.add_argument("--output", type=Path, required=True, help="New output directory (never overwritten)")
    parser.add_argument("--blender", type=Path, required=True)
    parser.add_argument("--kinematics", type=Path, required=True, help="Built kinematics profile supplying visual scale")
    args = parser.parse_args(argv)
    report = export_fixture_stl(args.source, args.data, args.output, args.blender, args.kinematics)
    print(json.dumps({"output": str(args.output), "parts": len(report["parts"]), "files": list(report["files"])}))


if __name__ == "__main__":
    if "--worker" in sys.argv:
        # Blender executes this file directly, without the checkout on sys.path.
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        _blender_worker(*map(Path, sys.argv[sys.argv.index("--worker") + 1:]))
    else:
        main()
