"""Historical serialization evidence and exact post-normal byte protection.

Run only on the compute node. Historical source/hash comparisons are evidence,
not build-time gates and not the C3-final-2 geometry reference.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import struct
import unittest


def accessor_component_spans(document, index):
    """Exact component bytes, excluding byteStride padding and interleaved peers."""
    accessor = document["accessors"][index]
    view = document["bufferViews"][accessor["bufferView"]]
    sizes = {5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4}
    widths = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
    width = widths[accessor["type"]] * sizes[accessor["componentType"]]
    stride = view.get("byteStride", width)
    offset = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    if stride == width:
        return [(offset, offset + width * accessor["count"])]
    return [(offset + row * stride, offset + row * stride + width) for row in range(accessor["count"])]


def _body_index(document):
    return next(index for index, mesh in enumerate(document["meshes"])
                if mesh["name"].startswith("Controller Body"))


def protected_binary_bytes(before_document, before, after):
    """Protect all old bytes except body NORMAL/TANGENT/INDEX component ranges.

    Existing POSITION/UV components and any components shared with another
    consumer stay protected even when a malformed accessor aliases a permitted
    range. Appended bytes are outside the old-prefix protection domain.
    """
    import numpy as np
    body_index = _body_index(before_document)
    primitive = before_document["meshes"][body_index]["primitives"][0]
    permitted = {name: primitive["attributes"][name] for name in ("NORMAL", "TANGENT")
                 if name in primitive["attributes"]}
    permitted["INDEX"] = primitive["indices"]
    mask = np.zeros(len(before), dtype=bool)
    ranges = {}
    for name, accessor in permitted.items():
        ranges[name] = accessor_component_spans(before_document, accessor)
        for start, end in ranges[name]:
            mask[start:end] = True
    protected_accessors = set()
    for mesh_index, mesh in enumerate(before_document["meshes"]):
        for member in mesh["primitives"]:
            if mesh_index != body_index:
                protected_accessors.update(member["attributes"].values())
                protected_accessors.add(member["indices"])
            else:
                protected_accessors.update(value for name, value in member["attributes"].items()
                                           if name not in ("NORMAL", "TANGENT"))
    for animation in before_document.get("animations", []):
        for sampler in animation.get("samplers", []):
            protected_accessors.update((sampler["input"], sampler["output"]))
    for skin in before_document.get("skins", []):
        if "inverseBindMatrices" in skin:
            protected_accessors.add(skin["inverseBindMatrices"])
    for index in protected_accessors:
        for start, end in accessor_component_spans(before_document, index):
            mask[start:end] = False
    for image in before_document.get("images", []):
        if "bufferView" in image:
            view = before_document["bufferViews"][image["bufferView"]]
            start = view.get("byteOffset", 0)
            mask[start:start + view["byteLength"]] = False
    if len(after) < len(before):
        return {"passed": False, "reason": "Output removed old BIN bytes", "baseline_BIN_bytes": len(before),
                "output_BIN_bytes": len(after), "whole_existing_BIN_prefix_identical": False}
    changes = np.frombuffer(before, dtype=np.uint8) != np.frombuffer(after, dtype=np.uint8, count=len(before))
    violations = np.flatnonzero(changes & ~mask)
    return {"passed": not len(violations), "baseline_BIN_bytes": len(before), "output_BIN_bytes": len(after),
            "allowed_body_component_ranges_half_open": {key: [list(span) for span in spans] for key, spans in ranges.items()},
            "allowed_existing_bytes_after_shared_consumer_protection": int(mask.sum()),
            "protected_existing_bytes": int((~mask).sum()), "changed_existing_bytes": int(changes.sum()),
            "changed_allowed_existing_bytes": int((changes & mask).sum()),
            "changed_protected_existing_bytes": len(violations),
            "first_protected_difference_BIN_offset": int(violations[0]) if len(violations) else None,
            "whole_existing_BIN_prefix_identical": bool(not changes.any()),
            "definition": "Existing bytes protected except current body NORMAL/TANGENT/INDEX components; POSITION/UV and all shared non-body consumers override permission; stride padding is protected"}


def postprocess_serialization_identity(baseline, output):
    """Normal postprocess permits body refs/appended layouts, not other JSON/data."""
    import copy
    from xbox_gamepad_physics.builders.shell_correction.glb import read
    before, source = read(baseline)
    after, target = read(output)
    a, b = copy.deepcopy(before), copy.deepcopy(after)
    for document in (a, b):
        primitive = document["meshes"][_body_index(document)]["primitives"][0]
        primitive["attributes"] = {key: "*" for key in primitive["attributes"] if key not in ("NORMAL", "TANGENT")}
        primitive["indices"] = "*"
        document["buffers"][0]["byteLength"] = "*"
    b["accessors"] = b["accessors"][:len(a["accessors"])]
    b["bufferViews"] = b["bufferViews"][:len(a["bufferViews"])]
    binary = protected_binary_bytes(before, source, target)
    return {"passed": a == b and binary["passed"],
            "JSON_identical_except_body_refs_appended_layouts_and_buffer_length": a == b,
            "first_disallowed_JSON_difference": first_json_difference(a, b),
            "existing_accessor_records_identical": before["accessors"] == after["accessors"][:len(before["accessors"])],
            "existing_buffer_view_records_identical": before["bufferViews"] == after["bufferViews"][:len(before["bufferViews"])],
            "BIN_protection": binary,
            "header_policy": "GLB total/chunk lengths and JSON serialization bytes may change with appended records; other decoded JSON remains identical"}


class ProtectedBinaryPolicyTests(unittest.TestCase):
    def test_interleaved_normal_is_allowed_but_position_uv_and_padding_are_protected(self):
        document = {"meshes": [{"name": "Controller Body_fixture", "primitives": [{
            "attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2}, "indices": 3}]}],
            "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": 96, "byteStride": 32},
                            {"buffer": 0, "byteOffset": 96, "byteLength": 6}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3", "byteOffset": 0},
                          {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3", "byteOffset": 12},
                          {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC2", "byteOffset": 24},
                          {"bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR"}]}
        source = bytes(104)
        for offset, allowed in ((0, False), (12, True), (24, False), (44, True), (96, True), (102, False)):
            with self.subTest(offset=offset):
                target = bytearray(source)
                target[offset] = 1
                result = protected_binary_bytes(document, source, target)
                self.assertEqual(result["passed"], allowed)
                self.assertFalse(result["whole_existing_BIN_prefix_identical"])

    def test_a_shared_other_mesh_normal_is_not_mutable(self):
        document = {"meshes": [
            {"name": "Controller Body_fixture", "primitives": [{"attributes": {"NORMAL": 0}, "indices": 1}]},
            {"name": "Other part", "primitives": [{"attributes": {"NORMAL": 0}, "indices": 1}]}],
            "bufferViews": [{"buffer": 0, "byteLength": 12}, {"buffer": 0, "byteOffset": 12, "byteLength": 2}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 1, "type": "VEC3"},
                          {"bufferView": 1, "componentType": 5123, "count": 1, "type": "SCALAR"}]}
        source, target = bytes(16), bytearray(16)
        target[0] = 1
        self.assertFalse(protected_binary_bytes(document, source, target)["passed"])


def _git_blob(path):
    data = Path(path).read_bytes()
    return hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()


def generator_source_identity(snapshot_root, reference_stats):
    """Audit exact recorded source blobs without adding a producer hash gate."""
    stats = json.loads(Path(reference_stats).read_text())
    recorded = stats["version_fingerprint"]["generator git blob ids"]
    records = []
    for relative, expected in recorded.items():
        path = Path(snapshot_root) / relative
        actual = _git_blob(path) if path.is_file() else None
        records.append({"path": relative, "recorded_blob": expected, "restored_blob": actual,
                        "identical": expected == actual})
    data_version = stats["version_fingerprint"]["upstream versions"]["shell_correction_data"]
    inputs = []
    for field, relative in (
        ("source_sha256", "assets/xbox_one_s/source/xbox_one_s_controllergamepad_animated.glb"),
        ("displacement_sha256", f"assets/xbox_one_s/shell_correction_data/{data_version}/v10b_displacement.npz"),
        ("parameters_sha256", f"assets/xbox_one_s/shell_correction_data/{data_version}/parameters.json"),
    ):
        actual = hashlib.sha256((Path(snapshot_root) / relative).read_bytes()).hexdigest()
        expected = stats["inputs"][field]
        inputs.append({"path": relative, "recorded_sha256": expected, "restored_sha256": actual,
                       "identical": actual == expected})
    return {"recorded_files": len(records), "files": records, "inputs": inputs,
            "identical": all(record["identical"] for record in records + inputs)}


def first_json_difference(first, second, path="$"):
    if type(first) is not type(second):
        return {"path": path, "expected": first, "actual": second}
    if isinstance(first, dict):
        if first.keys() != second.keys():
            return {"path": path, "expected_keys": list(first), "actual_keys": list(second)}
        for key in first:
            result = first_json_difference(first[key], second[key], path + "." + key)
            if result:
                return result
    elif isinstance(first, list):
        if len(first) != len(second):
            return {"path": path, "expected_length": len(first), "actual_length": len(second)}
        for index, (left, right) in enumerate(zip(first, second)):
            result = first_json_difference(left, right, path + f"[{index}]")
            if result:
                return result
    elif first != second:
        return {"path": path, "expected": first, "actual": second}
    return None


def compare_glb_bytes(reference, produced):
    """Return the literal first byte difference and its GLB/JSON context."""
    before, after = Path(reference).read_bytes(), Path(produced).read_bytes()
    first = next((index for index, (left, right) in enumerate(zip(before, after)) if left != right), None)
    if first is None and len(before) != len(after):
        first = min(len(before), len(after))
    result = {"reference": str(reference), "produced": str(produced),
              "reference_bytes": len(before), "produced_bytes": len(after),
              "reference_sha256": hashlib.sha256(before).hexdigest(),
              "produced_sha256": hashlib.sha256(after).hexdigest(),
              "byte_identical": first is None, "first_difference_byte_offset": first}
    if first is not None:
        result["reference_byte"] = before[first] if first < len(before) else None
        result["produced_byte"] = after[first] if first < len(after) else None
        result["first_difference_region"] = ("GLB header" if first < 12 else "GLB chunk payload")
        contexts = []
        documents = []
        for raw in (before, after):
            length = struct.unpack_from("<I", raw, 12)[0]
            document = json.loads(raw[20:20 + length])
            documents.append(document)
            binary_start = 20 + length + 8
            context = {"json_chunk_bytes": length, "binary_start": binary_start}
            if 20 <= first < 20 + length:
                context["region"] = "JSON"
                context["text"] = raw[max(20, first-40):first+80].decode("utf-8", errors="replace")
            elif first >= binary_start:
                offset = first-binary_start
                context.update(region="BIN", binary_byte_offset=offset)
                context["buffer_views"] = [
                    {"index": index, "name": view.get("name"), "byte_offset": view.get("byteOffset", 0),
                     "byte_length": view["byteLength"]}
                    for index, view in enumerate(document["bufferViews"])
                    if view.get("byteOffset", 0) <= offset < view.get("byteOffset", 0) + view["byteLength"]]
            contexts.append(context)
        result["reference_context"], result["produced_context"] = contexts
        result["first_decoded_json_difference"] = first_json_difference(*documents)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path)
    parser.add_argument("--reference-stats", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--produced", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = {}
    if args.source_root or args.reference_stats:
        if not args.source_root or not args.reference_stats:
            parser.error("Both source-root and reference-stats are required")
        result["restored_source"] = generator_source_identity(args.source_root, args.reference_stats)
    if args.reference or args.produced:
        if not args.reference or not args.produced:
            parser.error("Both reference and produced are required")
        result["geometry_reproduction"] = compare_glb_bytes(args.reference, args.produced)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    passed = all(value.get("identical", value.get("byte_identical", False)) for value in result.values())
    print(json.dumps({"passed": passed, **{key: {name: row[name] for name in
        ("recorded_files", "identical", "byte_identical", "first_difference_byte_offset", "reference_bytes", "produced_bytes")
        if name in row} for key, row in result.items()}}))
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()
