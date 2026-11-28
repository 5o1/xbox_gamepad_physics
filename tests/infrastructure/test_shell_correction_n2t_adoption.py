"""C3-t2a N2t gates: pre-normal bytes and exact 97 geometry values.

Probe NORMAL corner bytes remain exact. The corrected byte-protection baseline
is the freshly generated pre-normal GLB, not 97's unrelated split-record layout.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import unittest

import numpy as np

try:
    from .test_shell_correction_normals import body, unique_position_topology
    from .test_shell_correction_normals_adoption import production_repeat_identity
    from .test_shell_correction_n2t_metrics import normal_unit_report
    from .test_shell_correction_serialization import (protected_binary_bytes, accessor_component_spans,
                                                     postprocess_serialization_identity)
    from .test_shell_correction_topology import boundary_measurement
except ImportError:
    from test_shell_correction_normals import body, unique_position_topology
    from test_shell_correction_normals_adoption import production_repeat_identity
    from test_shell_correction_n2t_metrics import normal_unit_report
    from test_shell_correction_serialization import (protected_binary_bytes, accessor_component_spans,
                                                    postprocess_serialization_identity)
    from test_shell_correction_topology import boundary_measurement


def _byte_component_context(document, offset):
    if offset is None:
        return None
    result = []
    for mesh in document["meshes"]:
        for primitive_index, primitive in enumerate(mesh["primitives"]):
            references = dict(primitive["attributes"])
            references["INDEX"] = primitive["indices"]
            for name, index in references.items():
                if any(start <= offset < end for start, end in accessor_component_spans(document, index)):
                    accessor = document["accessors"][index]
                    result.append({"mesh": mesh["name"], "primitive": primitive_index, "attribute": name,
                                   "accessor": index, "bufferView": accessor["bufferView"],
                                   "componentType": accessor["componentType"], "type": accessor["type"],
                                   "count": accessor["count"],
                                   "component_ranges": [list(span) for span in accessor_component_spans(document, index)]})
    return result


def strict_n2t_adoption(baseline97, probe, output, repeat, scale_mm, pre_normal, repeat_pre_normal):
    before_doc, before_bin, body_index, before, before_indices = body(pre_normal)
    published_doc, _, published_body_index, published, published_indices = body(baseline97)
    after_doc, after_bin, output_body_index, after, after_indices = body(output)
    _, _, _, tested, tested_indices = body(probe)
    protected = protected_binary_bytes(before_doc, before_bin, after_bin)
    serialization = postprocess_serialization_identity(pre_normal, output)
    # A short output is still a strict failure. The padded ANALYSIS copy only
    # identifies a first changed protected byte within the actual common prefix;
    # it never changes the real result or supplies bytes to a producer.
    analysis_target = after_bin + before_bin[len(after_bin):] if len(after_bin) < len(before_bin) else after_bin
    common_prefix = protected_binary_bytes(before_doc, before_bin, analysis_target)
    first = common_prefix.get("first_protected_difference_BIN_offset")
    common_prefix["actual_output_was_shorter"] = len(after_bin) < len(before_bin)
    common_prefix["analysis_only_not_the_gate"] = True
    common_prefix["first_protected_difference_baseline_component"] = _byte_component_context(before_doc, first)
    common_prefix["first_protected_difference_output_component"] = _byte_component_context(after_doc, first)
    if first is not None:
        common_prefix["baseline_byte"] = before_bin[first]
        common_prefix["output_byte"] = after_bin[first] if first < len(after_bin) else None
    corner_shape = published_indices.shape == before_indices.shape == after_indices.shape == tested_indices.shape
    geometry = {name: bool(corner_shape and np.array_equal(published[name][published_indices], after[name][after_indices]))
                for name in ("POSITION", "TEXCOORD_0")}
    pre_geometry = {name: bool(corner_shape and before[name][before_indices].tobytes() == after[name][after_indices].tobytes())
                    for name in ("POSITION", "TEXCOORD_0")}
    normal_exact = bool(corner_shape and tested["NORMAL"][tested_indices].tobytes() == after["NORMAL"][after_indices].tobytes())
    material = (published_doc["meshes"][published_body_index]["primitives"][0].get("material")
                == before_doc["meshes"][body_index]["primitives"][0].get("material")
                == after_doc["meshes"][output_body_index]["primitives"][0].get("material"))
    topology = {"exact": boundary_measurement(after["POSITION"].astype(float) * scale_mm, after_indices, 0),
                "1um": boundary_measurement(after["POSITION"].astype(float) * scale_mm, after_indices, .001)}
    unit = normal_unit_report(output)
    deterministic = production_repeat_identity(output, repeat)
    pre_deterministic = production_repeat_identity(pre_normal, repeat_pre_normal)
    result = {"baseline97": str(baseline97), "probe": str(probe), "output": str(output),
              "ruling": "C3-t2a", "pre_normal": str(pre_normal),
              "existing_pre_normal_protected_bytes": protected, "first_common_prefix_violation_diagnostic": common_prefix,
              "non_body_JSON_and_layout_exceptions": serialization,
              "ordered_corner_values_exact_97": geometry, "ordered_corner_bytes_exact_pre_normal": pre_geometry,
              "ordered_NORMAL_corner_bytes_exact_probe": normal_exact,
              "material_reference_exact_97": material,
              "triangle_counts": [len(published_indices), len(before_indices), len(tested_indices), len(after_indices)],
              "vertex_record_counts": {"published97": len(published["POSITION"]), "pre_normal": len(before["POSITION"]),
                                        "probe": len(tested["POSITION"]), "output": len(after["POSITION"])},
              "topology": topology, "unique_position_topology": unique_position_topology(after["POSITION"], after_indices),
              "normal_unit": unit, "repeat": deterministic, "pre_normal_repeat": pre_deterministic}
    result["passed"] = bool(protected["passed"] and serialization["passed"]
        and all(geometry.values()) and all(pre_geometry.values()) and normal_exact and material
        and result["triangle_counts"] == [4858, 4858, 4858, 4858] and unit["passed"] and deterministic["passed"]
        and pre_deterministic["passed"] and result["unique_position_topology"]["unique_positions"] == 2509
        and all(row["boundary_edges"] == 160 and row["branched_boundary_vertices"] == 0 for row in topology.values()))
    return result


@unittest.skipUnless(os.environ.get("XGP_N2T_ADOPTION_REPORT"), "XGP_N2T_ADOPTION_REPORT not set; strict publication report required")
class N2tAdoptionAcceptance(unittest.TestCase):
    def test_every_publication_gate_passes(self):
        report = json.loads(Path(os.environ["XGP_N2T_ADOPTION_REPORT"]).read_text())
        self.assertTrue(report["passed"], report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", action="store_true", required=True)
    parser.add_argument("--baseline97", type=Path, required=True)
    parser.add_argument("--pre-normal", type=Path, required=True)
    parser.add_argument("--repeat-pre-normal", type=Path, required=True)
    parser.add_argument("--probe", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--repeat", type=Path, required=True)
    parser.add_argument("--kinematics", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    scale = json.loads(args.kinematics.read_text())["visual"]["meters_per_native_unit"] * 1000
    result = strict_n2t_adoption(args.baseline97, args.probe, args.source, args.repeat, scale,
                                 args.pre_normal, args.repeat_pre_normal)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"], "protected_pre_normal_bytes": result["existing_pre_normal_protected_bytes"],
                      "first_violation": result["first_common_prefix_violation_diagnostic"],
                      "geometry_values_vs97": result["ordered_corner_values_exact_97"],
                      "normals_exact_probe": result["ordered_NORMAL_corner_bytes_exact_probe"],
                      "repeat_byte_equal": result["repeat"]["byte_identical"],
                      "pre_normal_repeat_byte_equal": result["pre_normal_repeat"]["byte_identical"]}))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    if "--audit" in os.sys.argv:
        main()
    else:
        unittest.main()
