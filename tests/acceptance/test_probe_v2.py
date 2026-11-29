"""ruling20 v2 probe drive: registration, shared law and the absence of explicit probe forces."""
import ast
import hashlib
import json
import math
import tempfile
import unittest
from pathlib import Path

from tests.acceptance import load_suite, run_case
from tests.acceptance.cases import V2_PATH
from tests.acceptance.probe_drive import drive_frame, for_case, frame_quaternion_wxyz

ROOT = Path(__file__).resolve().parent
FORBIDDEN = {'apply_ball_force', 'ball_force', 'add_force_at_point', 'add_force_torque', 'set_external_force_and_torque',
             'apply_forces_and_torques_at_position', 'apply_forces', 'set_dof_actuation_forces', 'set_qf',
             'xfrc_applied', 'qfrc_applied', 'write_data_to_sim', 'set_joint_effort_target'}


def names_used(node):
    out = set()
    for child in ast.walk(node):
        if isinstance(child, ast.Attribute):
            out.add(child.attr)
        elif isinstance(child, ast.Name):
            out.add(child.id)
    return out


def function(path, qualified):
    tree = ast.parse(Path(path).read_text())
    parts = qualified.split('.')
    scope = tree.body
    for part in parts:
        node = next(n for n in scope if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == part)
        scope = node.body
    return node


class Registration(unittest.TestCase):
    def setUp(self):
        self.v1, self.v2 = load_suite(), load_suite(V2_PATH)

    def test_v2_inherits_every_v1_field(self):
        self.assertIsNone(self.v1.probe_actuation)
        self.assertEqual(self.v2.suite_id, 'ruling20_sdf303_v2')
        for field in ('cases', 'settings', 'press_stop', 'fixture', 'criteria', 'evidence'):
            self.assertEqual(getattr(self.v1, field), getattr(self.v2, field), field)

    def test_v2_pins_the_v1_record(self):
        record = json.loads(V2_PATH.read_text())
        self.assertEqual(record['base_suite']['sha256'],
                         hashlib.sha256((ROOT/'data/ruling20_sdf303_v1.json').read_bytes()).hexdigest())
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder)/'ruling20_sdf303_v1.json').write_bytes((ROOT/'data/ruling20_sdf303_v1.json').read_bytes()+b' ')
            (Path(folder)/'v2.json').write_text(V2_PATH.read_text())
            with self.assertRaises(ValueError):
                load_suite(Path(folder)/'v2.json')

    def test_registered_drive_parameters(self):
        spec = self.v2.probe_actuation
        drive = spec['drive']
        self.assertEqual((drive['stiffness_n_per_m'], drive['damping_n_s_per_m'], drive['force_limit_n']), (3000., 12., 16.))
        self.assertEqual((drive['stiffness_n_per_m'], drive['damping_n_s_per_m'], drive['force_limit_n']),
                         (self.v1.settings['stiffness_n_m'], self.v1.settings['damping_ns_m'], self.v1.settings['force_limit_n']))
        self.assertEqual(drive['velocity_target_m_per_s'], 0.)
        self.assertEqual((spec['carrier_links']['mass_kg'], spec['carrier_links']['principal_inertia_kg_m2']), (1e-5, 1e-12))

    def test_drive_frame_per_case(self):
        for case in self.v2.cases:
            drive = for_case(self.v2, case)
            a1, a2, a3 = drive.frame
            d = case.plan['direction']
            norm = math.sqrt(sum(x*x for x in d))
            for axis in drive.frame:
                self.assertAlmostEqual(sum(x*x for x in axis), 1., places=12)
            self.assertAlmostEqual(sum(x*y for x, y in zip(a1, a2)), 0., places=12)
            self.assertAlmostEqual(sum(x*y for x, y in zip(a1, a3)), 0., places=12)
            self.assertTrue(all(math.isclose(x, y/norm, abs_tol=1e-12) for x, y in zip(a3, d)))
            cross = (a1[1]*a2[2]-a1[2]*a2[1], a1[2]*a2[0]-a1[0]*a2[2], a1[0]*a2[1]-a1[1]*a2[0])
            self.assertTrue(all(math.isclose(x, y, abs_tol=1e-12) for x, y in zip(cross, a3)))
            start = [s-.015*x/norm for s, x in zip(case.plan['start_m'], d)]
            self.assertTrue(all(math.isclose(x, y, abs_tol=1e-15) for x, y in zip(drive.anchor, start)))
            self.assertEqual([round(v, 15) for v in drive.axis_targets(drive.anchor)], [0., 0., 0.])
            w, x, y, z = frame_quaternion_wxyz(drive.frame)
            rotated = (1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y))  # rotation applied to (1, 0, 0)
            self.assertTrue(all(math.isclose(p, q, abs_tol=1e-9) for p, q in zip(rotated, a1)))

    def test_drive_frame_helper_rule(self):
        self.assertEqual(drive_frame((0., 0., -1.)), ((1., 0., 0.), (0., -1., 0.), (0., 0., -1.)))

    def test_law_force_clips_each_axis(self):
        case = self.v2.case('L3')
        drive = for_case(self.v2, case)
        deep = [a+.01*d for a, d in zip(drive.anchor, drive.frame[2])]
        force = drive.law_force(deep, drive.anchor, (0., 0., 0.))
        along = sum(f*d for f, d in zip(force, drive.frame[2]))
        self.assertAlmostEqual(along, 16.)
        small = [a+.001*d for a, d in zip(drive.anchor, drive.frame[2])]
        velocity = [.1*d for d in drive.frame[2]]
        force = drive.law_force(small, drive.anchor, velocity)
        self.assertAlmostEqual(sum(f*d for f, d in zip(force, drive.frame[2])), 3000*.001-12*.1)


class RecordingExecutor:
    """Kinematic stand-in: the probe sits on its target; only calls are recorded."""
    def __init__(self):
        self.calls = []

    def reset_case(self, suite, case):
        self.position = list(for_case(suite, case).anchor) if suite.probe_actuation else [0., 0., 0.]
        self.calls.append('reset_case')

    def ball_state(self):
        return {'position_m': list(self.position), 'velocity_m_s': [0., 0., 0.]}

    def apply_ball_force(self, force_n):
        self.calls.append('apply_ball_force')

    def command_probe_target(self, target_m):
        self.calls.append('command_probe_target')
        self.position = list(target_m)

    def step(self, dt_s):
        self.calls.append('step')

    def sample(self):
        return {'probe': {'pose': [*self.position, 1., 0., 0., 0.], 'events': {}},
                'signals': {}, 'travel': {'left_stick': 0.}, 'gamepad_internal_pairs': 0}


class Sink:
    def __init__(self):
        self.rows = []

    def write(self, row):
        self.rows.append(row)


class Runner(unittest.TestCase):
    def test_v2_runner_sets_targets_and_writes_no_force(self):
        suite = load_suite(V2_PATH)
        executor, sink = RecordingExecutor(), Sink()
        with self.assertRaises(RuntimeError):
            run_case(executor, suite, suite.case('L3'), sink, maximum_steps=40)
        self.assertNotIn('apply_ball_force', executor.calls)
        self.assertEqual(executor.calls.count('command_probe_target'), 40)
        self.assertEqual(sink.rows[-1]['probe']['force_basis'], 'v2 drive law after the step; not applied')

    def test_v1_runner_still_uses_the_explicit_force(self):
        suite = load_suite()
        executor, sink = RecordingExecutor(), Sink()
        with self.assertRaises(RuntimeError):
            run_case(executor, suite, suite.case('L3'), sink, maximum_steps=5)
        self.assertEqual(executor.calls.count('apply_ball_force'), 5)
        self.assertNotIn('command_probe_target', executor.calls)


class NoExplicitProbeForce(unittest.TestCase):
    """Static check of every v2 code path: no probe force, torque or effort writes."""
    PATHS = [
        (ROOT/'runner.py', 'run_case_drive'),
        (ROOT/'robotwin/executor.py', 'RobotwinPressExecutor.add_probe_drive'),
        (ROOT/'robotwin/executor.py', 'RobotwinPressExecutor.command_probe_target'),
        (ROOT/'mujoco/executor.py', 'MujocoPressExecutor._add_probe_drive'),
        (ROOT/'mujoco/executor.py', 'MujocoPressExecutor.command_probe_target'),
        (ROOT/'isaac/executor.py', 'IsaacPressExecutor.command_probe_target'),
    ]

    def test_v2_functions(self):
        for path, name in self.PATHS:
            used = names_used(function(path, name))
            self.assertFalse(used & FORBIDDEN, (path.name, name, used & FORBIDDEN))

    def test_isaac_probe_rig_module(self):
        tree = ast.parse((ROOT/'isaac/probe_rig.py').read_text())
        self.assertFalse(names_used(tree) & FORBIDDEN)

    def test_isaac_step_skips_probe_writes_in_v2(self):
        step = function(ROOT/'isaac/executor.py', 'IsaacPressExecutor.step')
        branch = next(n for n in step.body if isinstance(n, ast.If) and 'probe_rig' in ast.unparse(n.test))
        self.assertFalse(names_used(ast.Module(body=branch.body, type_ignores=[])) & FORBIDDEN)


if __name__ == '__main__':
    unittest.main()
