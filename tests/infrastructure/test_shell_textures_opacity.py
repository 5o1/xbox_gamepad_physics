"""Use the actual visual-meshbase classifier for shell-opacity qualification.

No coverage/threshold algorithm is reimplemented here. Set
XGP_VISUAL_MESHBASE_CLASSIFIER to the actual material-aware chain script;
XGP_SHELL_TEXTURES_SOURCE and XGP_SHELL_TEXTURES_OUTPUT select a scratch pair.
Run on the compute node only. --report writes measured class changes and exits
nonzero for a mismatch, allowing rejected-candidate controls to be recorded.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import importlib.util
import inspect
import io
import json
import os
from pathlib import Path
import textwrap
import unittest

import numpy as np
from PIL import Image

OUTPUT_GLB = 'xbox_one_s_controllergamepad_animated.retextured.glb'


def load_classifier(path=None):
    selected = path or os.environ.get('XGP_VISUAL_MESHBASE_CLASSIFIER')
    if not selected:
        raise unittest.SkipTest('set XGP_VISUAL_MESHBASE_CLASSIFIER to the actual chain script')
    path = Path(selected).resolve()
    spec = importlib.util.spec_from_file_location('qualified_visual_meshbase', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not hasattr(module, 'classify_materials'):
        raise ValueError('qualification requires the actual material-aware classify_materials entrypoint')
    return module


def inventory(document):
    """Supply the classifier's normal part-name/count contract from this GLB."""
    objects = []
    for index, mesh in enumerate(document['meshes']):
        node = next(node for node in document['nodes'] if node.get('mesh') == index)
        count = sum(document['accessors'][primitive['indices']]['count'] // 3
                    for primitive in mesh['primitives'])
        objects.append({'file': node['name'] + '.obj', 'triangles': count})
    return {'objects': objects}


def classify_file(path, classifier):
    document, binary = classifier.read_glb(Path(path))
    partitions, parts, coverage = classifier.classify_materials(document, binary, inventory(document))
    return document, binary, partitions, parts, coverage


def opacity_report(source, candidate, classifier):
    before, before_bin, before_classes, before_parts, before_coverage = classify_file(source, classifier)
    after, after_bin, after_classes, after_parts, after_coverage = classify_file(candidate, classifier)
    source_body = next(i for i, mesh in enumerate(before['meshes'])
                       if mesh.get('name', '').startswith('Controller Body'))
    candidate_body = next(i for i, mesh in enumerate(after['meshes'])
                          if mesh.get('name', '').startswith('Controller Body'))
    rows = []
    structure_same = len(before_classes) == len(after_classes)
    if structure_same:
        for mesh_index, (original, retextured) in enumerate(zip(before_classes, after_classes)):
            if len(original) != len(retextured):
                structure_same = False
                continue
            for primitive_index, (one, two) in enumerate(zip(original, retextured)):
                same_count = one.shape == two.shape
                changed = np.flatnonzero(one != two).tolist() if same_count else None
                rows.append({'mesh': mesh_index, 'name': before['meshes'][mesh_index]['name'],
                             'primitive': primitive_index, 'same_face_count': same_count,
                             'input_blend_faces': int(one.sum()), 'output_blend_faces': int(two.sum()),
                             'changed_faces': changed, 'classes_identical': same_count and not changed})
    source_primitive = before['meshes'][source_body]['primitives'][0]
    target_primitive = after['meshes'][candidate_body]['primitives'][0]
    source_material = before['materials'][source_primitive['material']]
    target_material = after['materials'][target_primitive['material']]
    mode_same = source_material.get('alphaMode', 'OPAQUE') == target_material.get('alphaMode', 'OPAQUE')
    source_factor = source_material.get('pbrMetallicRoughness', {}).get('baseColorFactor', [1, 1, 1, 1])[3]
    target_factor = target_material.get('pbrMetallicRoughness', {}).get('baseColorFactor', [1, 1, 1, 1])[3]
    all_same = structure_same and all(row['classes_identical'] for row in rows)
    gate_before = classifier.seam_gate_materials(before, before_bin, before_classes)
    gate_after = classifier.seam_gate_materials(after, after_bin, after_classes)
    return {
        'classifier': {'path': str(Path(classifier.__file__).resolve()),
                       'sha256': hashlib.sha256(Path(classifier.__file__).read_bytes()).hexdigest(),
                       'entrypoint': 'classify_materials', 'rule': classifier.ALPHA_RULE},
        'input': str(Path(source)), 'output': str(Path(candidate)),
        'shell_mesh_index': source_body, 'output_shell_mesh_index': candidate_body,
        'partitions': rows, 'all_face_classes_identical': all_same,
        'shell_alpha_mode_preserved': mode_same, 'shell_base_alpha_factor_preserved': source_factor == target_factor,
        'input_parts': before_parts, 'output_parts': after_parts,
        'input_material_coverage': before_coverage, 'output_material_coverage': after_coverage,
        'input_seam_gate': {'passed': gate_before['passed'], 'unsafe_edges': len(gate_before['unsafe_edges']),
                            'shared_vertices_cut': len(gate_before['shared_vertices_cut'])},
        'output_seam_gate': {'passed': gate_after['passed'], 'unsafe_edges': len(gate_after['unsafe_edges']),
                             'shared_vertices_cut': len(gate_after['shared_vertices_cut'])},
        'passed': bool(all_same and mode_same and source_factor == target_factor
                       and (not gate_before['passed'] or gate_after['passed'])),
    }


def classifier_fixture(alpha, triangle):
    """One real image and triangle primitive; the chain owns its classification."""
    data = bytearray()
    document = {'asset': {'version': '2.0'}, 'bufferViews': [], 'accessors': [],
                'meshes': [], 'nodes': [{'mesh': 0, 'name': 'body'}],
                'samplers': [{'wrapS': 10497, 'wrapT': 10497}],
                'textures': [{'source': 0, 'sampler': 0}], 'images': [],
                'materials': [{'alphaMode': 'BLEND', 'pbrMetallicRoughness': {
                    'baseColorTexture': {'index': 0}}}]}

    def view(raw):
        data.extend(b'\0' * ((-len(data)) % 4))
        document['bufferViews'].append({'buffer': 0, 'byteOffset': len(data), 'byteLength': len(raw)})
        data.extend(raw)
        return len(document['bufferViews']) - 1

    def accessor(values, index=False):
        values = np.asarray(values, dtype='<u2' if index else '<f4')
        if index:
            values = values.reshape(-1, 1)
        document['accessors'].append({'bufferView': view(values.tobytes()),
                                     'componentType': 5123 if index else 5126,
                                     'count': len(values),
                                     'type': {1: 'SCALAR', 2: 'VEC2', 3: 'VEC3'}[values.shape[1]]})
        return len(document['accessors']) - 1

    document['meshes'] = [{'name': 'Controller Body_fixture', 'primitives': [{
        'attributes': {'POSITION': accessor([[0, 0, 0], [1, 0, 0], [0, 1, 0]]),
                       'TEXCOORD_0': accessor(triangle)},
        'indices': accessor([0, 1, 2], True), 'material': 0}]}]
    rgba = np.full((*alpha.shape, 4), 255, np.uint8)
    rgba[:, :, 3] = alpha
    png = io.BytesIO()
    Image.fromarray(rgba).save(png, format='PNG')
    document['images'] = [{'bufferView': view(png.getvalue()), 'mimeType': 'image/png'}]
    return document, bytes(data)


class ClassifierContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.classifier = load_classifier()

    def classified(self, alpha, triangle):
        document, binary = classifier_fixture(alpha, triangle)
        classes, _, _ = self.classifier.classify_materials(document, binary, inventory(document))
        return bool(classes[0][0][0])

    def test_rule_thresholds_are_the_chain_values(self):
        self.assertEqual(self.classifier.ALPHA_RULE['exact_below'], 255)
        self.assertEqual(self.classifier.ALPHA_RULE['halo_below'], 250)
        self.assertEqual(self.classifier.ALPHA_RULE['halo_texels'], 1)
        self.assertEqual(self.classifier.ALPHA_RULE['wrap'], 'REPEAT modulo original image dimensions on both axes')

    def test_production_footprint_is_the_actual_chain_function(self):
        from xbox_gamepad_physics.builders.shell_textures.coverage import chain_footprint
        actual = ast.parse(textwrap.dedent(inspect.getsource(self.classifier.covered_texels)))
        production = ast.parse(textwrap.dedent(inspect.getsource(chain_footprint())))
        self.assertEqual(ast.dump(production, include_attributes=False),
                         ast.dump(actual, include_attributes=False))

    def test_touching_degenerate_triangle_cannot_hide_alpha(self):
        point = np.full((3, 2), 0.5, np.float32)
        alpha = np.full((4, 4), 255, np.uint8)
        self.assertFalse(self.classified(alpha, point))
        alpha[1, 1] = 254  # Corner touch belongs to exact closed-square support.
        self.assertTrue(self.classified(alpha, point))

    def test_halo_250_boundary_is_not_relaxed(self):
        point = np.full((3, 2), 0.5, np.float32)
        alpha = np.full((4, 4), 255, np.uint8)
        alpha[3, 3] = 250
        self.assertFalse(self.classified(alpha, point))
        alpha[3, 3] = 249
        self.assertTrue(self.classified(alpha, point))

    def test_closed_support_uses_repeat_wrapping(self):
        point = np.zeros((3, 2), np.float32)
        alpha = np.full((4, 4), 255, np.uint8)
        alpha[3, 3] = 254  # The cell at(-1,-1) repeats into this texel.
        self.assertTrue(self.classified(alpha, point))


class ScratchOpacityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        output = os.environ.get('XGP_SHELL_TEXTURES_OUTPUT')
        source = os.environ.get('XGP_SHELL_TEXTURES_SOURCE')
        if not output or not source:
            raise unittest.SkipTest('set scratch source/output variables for exact opacity qualification')
        cls.report = opacity_report(Path(source), Path(output) / OUTPUT_GLB, load_classifier())

    def test_all_input_face_classes_are_preserved(self):
        changed = [row for row in self.report['partitions'] if not row['classes_identical']]
        self.assertTrue(self.report['all_face_classes_identical'], changed)

    def test_alpha_mode_and_factor_are_not_overridden(self):
        self.assertTrue(self.report['shell_alpha_mode_preserved'])
        self.assertTrue(self.report['shell_base_alpha_factor_preserved'])

    def test_input_seam_gate_is_not_broken(self):
        if self.report['input_seam_gate']['passed']:
            self.assertTrue(self.report['output_seam_gate']['passed'],
                            self.report['output_seam_gate'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path)
    parser.add_argument('--source', type=Path)
    parser.add_argument('--candidate', type=Path)
    parser.add_argument('--classifier', type=Path)
    args = parser.parse_args()
    if args.report is None:
        unittest.main(argv=[os.sys.argv[0]])
        return
    report = opacity_report(args.source, args.candidate, load_classifier(args.classifier))
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: value for key, value in report.items()
                      if key in ('all_face_classes_identical', 'shell_alpha_mode_preserved',
                                 'input_seam_gate', 'output_seam_gate', 'passed')}, indent=2))
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
