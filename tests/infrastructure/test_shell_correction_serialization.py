"""Historical d7 byte-reproduction gate; run only on the compute node."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import struct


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
