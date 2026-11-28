"""Node-only historical correction tracing; observations never edit the mesh.

Run with --snapshot/--source/--data/--blender/--output to launch four fresh
Blender processes. Nondeterminism is a diagnostic result, not a failed run.
The snapshot is imported unchanged; only stage-function wrappers are installed.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


def _write_fields(directory, fields, metadata):
    import numpy as np
    directory.mkdir()
    manifest = {"metadata": metadata, "fields": {}}
    for name, values in fields.items():
        values = np.ascontiguousarray(values)
        raw = values.tobytes()
        (directory / (name + ".bin")).write_bytes(raw)
        manifest["fields"][name] = {"dtype": values.dtype.str, "shape": list(values.shape),
                                    "bytes": len(raw), "sha256": hashlib.sha256(raw).hexdigest()}
    (directory / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


def _mesh_dump(mesh, directory):
    import numpy as np
    def field(collection, name, width, dtype):
        values = np.empty(len(collection) * width, dtype=dtype)
        collection.foreach_get(name, values)
        return values.reshape(-1, width)
    fields = {
        "vertex_co": field(mesh.vertices, "co", 3, "<f4"),
        "edge_vertices": field(mesh.edges, "vertices", 2, "<i4"),
        "loop_vertex": field(mesh.loops, "vertex_index", 1, "<i4"),
        "loop_edge": field(mesh.loops, "edge_index", 1, "<i4"),
        "polygon_loop_start": field(mesh.polygons, "loop_start", 1, "<i4"),
        "polygon_loop_total": field(mesh.polygons, "loop_total", 1, "<i4"),
        "polygon_material": field(mesh.polygons, "material_index", 1, "<i4"),
        "polygon_smooth": field(mesh.polygons, "use_smooth", 1, "u1"),
        "corner_normal": field(mesh.corner_normals, "vector", 3, "<f4"),
    }
    for index, layer in enumerate(mesh.uv_layers):
        fields["uv_%02d" % index] = field(layer.data, "uv", 2, "<f4")
    for name in ("sharp_edge", "sharp_face"):
        attribute = mesh.attributes.get(name)
        if attribute:
            fields[name] = field(attribute.data, "value", 1, "u1")
    _write_fields(directory, fields, {"mesh_name": mesh.name, "has_custom_normals": mesh.has_custom_normals,
                                     "uv_layers": [layer.name for layer in mesh.uv_layers],
                                     "observer": "read-only foreach_get/corner_normals access; no update, triangulation or mesh mutation"})


def blender_worker(snapshot, source, data, output):
    import bpy
    import numpy as np
    sys.path.insert(0, str(Path(snapshot) / "src"))
    from xbox_gamepad_physics.builders.shell_correction import stage, blender_stage
    from xbox_gamepad_physics.builders.shell_correction.glb import read, primitive_arrays
    output = Path(output)
    steps = []
    def dump(name, mesh):
        directory = output / ("%02d_" % len(steps) + name)
        _mesh_dump(mesh, directory)
        steps.append(directory.name)
    hooks = [("displacement", 0), ("narrow_face_uv", 2), ("latch_uv", 1),
             ("bend_v2", 1), ("jack_ring", 2), ("parting_line", 2),
             ("port_frame", 2), ("band_flatten", 2), ("repair_tjunctions", 1),
             ("shading_normals", 1), ("topology_cleanup", 0)]
    originals = {}
    for name, mesh_index in hooks:
        original = getattr(stage, name)
        originals[name] = original
        def wrapper(*args, _name=name, _mesh_index=mesh_index, _original=original, **kwargs):
            if _name == "displacement":
                dump("imported", args[_mesh_index])
            result = _original(*args, **kwargs)
            dump(_name, args[_mesh_index])
            return result
        setattr(stage, name, wrapper)
    algorithms_path = Path(stage.__file__).with_name("algorithms.py")
    source_lines = algorithms_path.read_text().splitlines()
    tree = ast.parse("\n".join(source_lines))
    bisect_lines = {node.lineno for node in ast.walk(tree) if isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Attribute) and node.func.attr == "bisect_plane"}
    traversal = []
    jack_loop_line = next(index + 1 for index, line in enumerate(source_lines) if "for e in cross:" in line)
    jack_set_line = next(index + 1 for index, line in enumerate(source_lines)
                         if "for e in " in line and "f in near" in line and "f.edges" in line)
    latch_set_line = next(index + 1 for index, line in enumerate(source_lines)
                          if "faces =" in line and "island" in line)
    latch_ready_line = next(index + 1 for index, line in enumerate(source_lines) if "cvert = {};" in line)
    latch_cache_test_line = next(index + 1 for index, line in enumerate(source_lines) if "if k not in zc:" in line)
    jack_traversal, latch_faces, latch_cache, cache_calls = [], [], [], {}
    def trace_lines(frame, event, arg):
        function = frame.f_code.co_name
        if event == "line" and function == "jack_ring_fix" and frame.f_lineno == jack_loop_line and not jack_traversal:
            for edge in frame.f_locals["cross"]:
                jack_traversal.append({"index": edge.index,
                    "vertex_indices": [vertex.index for vertex in edge.verts],
                    "coordinates_f32_hex": [np.asarray(vertex.co, dtype="<f4").tobytes().hex() for vertex in edge.verts]})
        if event == "line" and function == "latch_uv_fix" and frame.f_lineno == latch_ready_line:
            latch_faces.extend(face.index for face in frame.f_locals["faces"])
        if event == "line" and function == "z_at" and frame.f_lineno == latch_cache_test_line:
            cache_calls[id(frame)] = frame.f_locals["k"] not in frame.f_locals["zc"]
        if event == "return" and function == "z_at":
            caller = frame.f_back
            while caller and caller.f_code.co_name != "latch_uv_fix":
                caller = caller.f_back
            vertex = caller.f_locals.get("v") if caller else None
            latch_cache.append({"key": list(frame.f_locals["k"]), "raw_x": frame.f_locals["x"],
                "miss": cache_calls.pop(id(frame), None), "returned_z": arg,
                "vertex": vertex.index if vertex is not None else None})
        if event == "line" and function == "fix_narrow_face_uv" and frame.f_lineno in bisect_lines:
            geom = frame.f_locals.get("geom", [])
            rows = []
            for item in geom:
                kind = type(item).__name__
                row = {"kind": kind, "index": item.index}
                vertices = [item] if kind == "BMVert" else list(item.verts)
                row["coordinates_f32_hex"] = [np.asarray(vertex.co, dtype="<f4").tobytes().hex() for vertex in vertices]
                if kind == "BMEdge":
                    row["vertex_indices"] = [vertex.index for vertex in vertices]
                rows.append(row)
            traversal.append({"function": frame.f_code.co_name, "source": str(algorithms_path),
                "call_line": frame.f_lineno, "call_source": source_lines[frame.f_lineno - 1],
                "preceding_line": frame.f_lineno - 1, "preceding_source": source_lines[frame.f_lineno - 2],
                "ordered_geometry": rows,
                "ordered_edge_indices": [row["index"] for row in rows if row["kind"] == "BMEdge"]})
        return trace_lines
    def global_trace(frame, event, arg):
        if frame.f_code.co_filename == str(algorithms_path) and frame.f_code.co_name in {
                "fix_narrow_face_uv", "jack_ring_fix", "latch_uv_fix", "z_at"}:
            return trace_lines
        return None
    original_export = blender_stage.export_body
    def export(mesh, path, *args, **kwargs):
        corrected = Path(path).name == "body_corrected.glb"
        if corrected:
            dump("pre_export", mesh)
        result = original_export(mesh, path, *args, **kwargs)
        if corrected:
            document, binary = read(path)
            primitive = document["meshes"][0]["primitives"][0]
            arrays, indices = primitive_arrays(document, binary, primitive)
            fields = dict(arrays, indices=indices)
            for name in ("POSITION", "TEXCOORD_0", "NORMAL", "TANGENT"):
                if name in arrays:
                    fields["ordered_corner_" + name] = arrays[name][indices]
            directory = output / ("%02d_export" % len(steps))
            _write_fields(directory, fields, {"glb_sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()})
            steps.append(directory.name)
        return result
    blender_stage.export_body = export
    sys.settrace(global_trace)
    try:
        blender_stage.build(source, data, output)
    finally:
        sys.settrace(None)
        for name, function in originals.items():
            setattr(stage, name, function)
        blender_stage.export_body = original_export
    metadata = {"steps": steps, "snapshot": str(snapshot), "source": str(source), "data": str(data),
                "hashseed": os.environ.get("PYTHONHASHSEED"), "blender": bpy.app.version_string,
                "production_instrumentation": "function wrappers and read-only Python line tracing only",
                "inputs": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in
                           (Path(source), Path(data) / "parameters.json", Path(data) / "v10b_displacement.npz")},
                "source_files": {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                                 for path in sorted(Path(stage.__file__).parent.glob("*.py"))}}
    (output / "trace.json").write_text(json.dumps(metadata, indent=2) + "\n")
    (output / "narrow_bisect_input_order.json").write_text(json.dumps(traversal, indent=2) + "\n")
    (output / "jack_latch_order.json").write_text(json.dumps({"jack_cross_edges": jack_traversal,
        "jack_loop_line": jack_loop_line, "jack_set_source": source_lines[jack_set_line - 1],
        "jack_set_line": jack_set_line,
        "latch_face_order": latch_faces, "latch_cache_calls": latch_cache,
        "latch_set_line": latch_set_line,
        "latch_cache_test_line": latch_cache_test_line,
        "latch_set_source": source_lines[latch_set_line - 1]}, indent=2) + "\n")


def compare_runs(left, right):
    import numpy as np
    left, right = Path(left), Path(right)
    first = None
    steps = []
    for directory in sorted(path for path in left.iterdir() if path.is_dir()):
        a = json.loads((directory / "manifest.json").read_text())
        b = json.loads((right / directory.name / "manifest.json").read_text())
        differences = []
        for field in sorted(set(a["fields"]) | set(b["fields"])):
            if field not in a["fields"] or field not in b["fields"]:
                differences.append({"field": field, "reason": "missing_field"})
                continue
            raw_a = (directory / (field + ".bin")).read_bytes()
            raw_b = (right / directory.name / (field + ".bin")).read_bytes()
            if raw_a != raw_b:
                limit = min(len(raw_a), len(raw_b))
                offset = next((index for index in range(limit) if raw_a[index] != raw_b[index]), limit)
                info = a["fields"][field]
                element = offset // np.dtype(info["dtype"]).itemsize
                differences.append({"field": field, "byte_offset": offset, "flat_element": element,
                    "left_shape": info["shape"], "right_shape": b["fields"][field]["shape"],
                    "left_hex_at_offset": raw_a[offset:offset+16].hex(),
                    "right_hex_at_offset": raw_b[offset:offset+16].hex()})
        row = {"step": directory.name, "differences": differences}
        steps.append(row)
        if differences and first is None:
            first = row
    ta = json.loads((left / "narrow_bisect_input_order.json").read_text())
    tb = json.loads((right / "narrow_bisect_input_order.json").read_text())
    traversal = []
    for index, (a, b) in enumerate(zip(ta, tb)):
        x, y = a["ordered_geometry"], b["ordered_geometry"]
        mismatch = next((n for n, (u, v) in enumerate(zip(x, y)) if u != v), None)
        traversal.append({"cut": index, "identical": x == y, "first_geometry_offset": mismatch,
                          "left_first_edge_indices": a["ordered_edge_indices"][:20],
                          "right_first_edge_indices": b["ordered_edge_indices"][:20],
                          "responsible_source": a["source"], "call_line": a["call_line"],
                          "set_construction_line": a["preceding_line"], "set_construction_source": a["preceding_source"]})
    result = {"left": str(left), "right": str(right), "first_divergent_step": first,
              "steps": steps, "narrow_bisect_traversal_comparison": traversal}
    if (left / "jack_latch_order.json").exists() and (right / "jack_latch_order.json").exists():
        a = json.loads((left / "jack_latch_order.json").read_text())
        b = json.loads((right / "jack_latch_order.json").read_text())
        x = {tuple(row["key"]): row for row in a["latch_cache_calls"] if row["miss"]}
        y = {tuple(row["key"]): row for row in b["latch_cache_calls"] if row["miss"]}
        changes = [{"key": list(key), "left": x[key], "right": y[key]} for key in x
                   if key in y and (x[key]["raw_x"] != y[key]["raw_x"] or x[key]["returned_z"] != y[key]["returned_z"])]
        result["jack_latch_traversal_comparison"] = {
            "jack_cross_edge_order_identical": a["jack_cross_edges"] == b["jack_cross_edges"],
            "left_first_cross_edges": a["jack_cross_edges"][:8], "right_first_cross_edges": b["jack_cross_edges"][:8],
            "latch_face_order_identical": a["latch_face_order"] == b["latch_face_order"],
            "latch_first_query_changes": changes,
            "latch_cache_value_changes": [row for row in changes if row["left"]["returned_z"] != row["right"]["returned_z"]]}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--blender", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    runs = []
    for label, seed in (("default_1", None), ("default_2", None), ("seed0_1", "0"), ("seed0_2", "0")):
        output = args.output / label
        output.mkdir()
        environment = dict(os.environ, CUDA_VISIBLE_DEVICES="", PYTHONDONTWRITEBYTECODE="1")
        if seed is None:
            environment.pop("PYTHONHASHSEED", None)
        else:
            environment["PYTHONHASHSEED"] = seed
        command = [str(args.blender), "--background", "--python-exit-code", "1", "--threads", "8",
                   "--python", str(Path(__file__).resolve()), "--", "--blender-worker",
                   str(args.snapshot), str(args.source), str(args.data), str(output)]
        (output / "command.json").write_text(json.dumps({"command": command, "hashseed": seed}, indent=2))
        with (output / "blender.log").open("w") as log:
            subprocess.run(command, env=environment, stdout=log, stderr=subprocess.STDOUT, check=True)
        runs.append(output)
    comparisons = {"default_pair": compare_runs(runs[0], runs[1]),
                   "seed0_pair": compare_runs(runs[2], runs[3]),
                   "default_vs_seed0": compare_runs(runs[0], runs[2])}
    (args.output / "comparisons.json").write_text(json.dumps(comparisons, indent=2) + "\n")
    print(json.dumps({key: value["first_divergent_step"] for key, value in comparisons.items()}, indent=2))


if __name__ == "__main__":
    if "--blender-worker" in sys.argv:
        blender_worker(*map(Path, sys.argv[sys.argv.index("--blender-worker") + 1:]))
    else:
        main()
