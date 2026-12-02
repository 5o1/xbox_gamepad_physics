"""Diagnostic-only RoboTwin T4 variants for the v2 probe; not an acceptance configuration.

Runs tests.acceptance.robotwin.run_suite.run with single-factor patches selected by
environment variables (all default off):
  XGP_RT_SUBSTEPS=N              scene timestep = suite dt / N, N scene steps per acceptance step
                                 (drive targets held across them); the loader picks its solver
                                 policy from the scene timestep
  XGP_RT_GAMEPAD_ITERS=p,v       gamepad articulation solver iterations after loading
  XGP_RT_PROBE_ITERS=p,v         probe articulation solver iterations after building
  XGP_RT_CLICK_UPPER_M=x         left/right stick click upper limit (default 0.0004 m)
  XGP_RT_CLICK_DAMPING_SCALE=s   left/right stick click drive damping multiplier
Usage: python -m <this file as script> --resources R --output O --suite S [--case C ...]
"""
import argparse
import json
import os
from pathlib import Path

from tests.acceptance import load_suite
from tests.acceptance.robotwin import executor as ex, run_suite

SUB = int(os.environ.get('XGP_RT_SUBSTEPS', '1'))
GAMEPAD_ITERS = os.environ.get('XGP_RT_GAMEPAD_ITERS')
PROBE_ITERS = os.environ.get('XGP_RT_PROBE_ITERS')
CLICK_UPPER = os.environ.get('XGP_RT_CLICK_UPPER_M')
CLICK_DAMPING = os.environ.get('XGP_RT_CLICK_DAMPING_SCALE')
RECORD = {'substeps': SUB, 'gamepad_iterations': GAMEPAD_ITERS, 'probe_iterations': PROBE_ITERS,
          'click_upper_m': CLICK_UPPER, 'click_damping_scale': CLICK_DAMPING, 'readback': {}}
_setup, _reset = ex.RobotwinPressExecutor.setup, ex.RobotwinPressExecutor.reset_case


def setup(self, pose, dt=.004):
    _setup(self, pose, dt / SUB)
    self.dt = dt
    if GAMEPAD_ITERS:
        p, v = (int(x) for x in GAMEPAD_ITERS.split(','))
        self.art.set_solver_position_iterations(p)
        self.art.set_solver_velocity_iterations(v)
    for side in ('left', 'right'):
        joint = self.joints[side + '_stick_click']
        if CLICK_UPPER:
            lower = float(joint.get_limits()[0][0])
            joint.set_limits([[lower, float(CLICK_UPPER)]])
        if CLICK_DAMPING:
            joint.set_drive_properties(joint.stiffness, joint.damping * float(CLICK_DAMPING),
                                       force_limit=joint.force_limit, mode=joint.get_drive_mode())
        RECORD['readback'][side + '_stick_click'] = {
            'limits': joint.get_limits().tolist(), 'stiffness': joint.stiffness, 'damping': joint.damping,
            'force_limit': joint.force_limit, 'scene_timestep': float(self.scene.get_timestep()),
            'gamepad_iterations': [self.art.get_solver_position_iterations(), self.art.get_solver_velocity_iterations()]}


def reset_case(self, suite, case):
    _reset(self, suite, case)
    if PROBE_ITERS and getattr(self, 'probe_art', None) is not None:
        p, v = (int(x) for x in PROBE_ITERS.split(','))
        self.probe_art.set_solver_position_iterations(p)
        self.probe_art.set_solver_velocity_iterations(v)
    probe = getattr(self, 'probe_art', None)
    if probe is not None:
        RECORD['readback']['probe_iterations'] = [probe.get_solver_position_iterations(), probe.get_solver_velocity_iterations()]


def step(self, dt_s):
    if dt_s != self.dt:
        raise ValueError('Frozen timestep mismatch')
    for _ in range(SUB):
        self.scene.step()


ex.RobotwinPressExecutor.setup = setup
ex.RobotwinPressExecutor.reset_case = reset_case
ex.RobotwinPressExecutor.step = step

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--suite', type=Path, required=True)
    p.add_argument('--case', action='append', dest='cases')
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    code = run_suite.run(a.resources, a.output, a.cases, None, 0, True, suite=load_suite(a.suite))
    (a.output / 'diagnostic_variant.json').write_text(json.dumps(RECORD, indent=1) + '\n')
    raise SystemExit(code)
