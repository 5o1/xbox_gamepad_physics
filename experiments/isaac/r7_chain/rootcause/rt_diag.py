"""Diagnostic-only RoboTwin T4 variants (v1 or v2 probe); not an acceptance configuration.

Runs tests.acceptance.robotwin.run_suite.run with single-factor patches selected by
environment variables (all default off):
  XGP_RT_SUBSTEPS=N              scene timestep = suite dt / N, N scene steps per acceptance step
                                 (drive targets held across them); the loader picks its solver
                                 policy from the scene timestep
  XGP_RT_GAMEPAD_ITERS=p,v       gamepad articulation solver iterations after loading
  XGP_RT_PROBE_ITERS=p,v         probe articulation solver iterations after building
  XGP_RT_CLICK_UPPER_M=x         left/right stick click upper limit (default 0.0004 m)
  XGP_RT_CLICK_DAMPING_SCALE=s   left/right stick click drive damping multiplier
  XGP_RT_EXT_FORCES=0|1          PhysX TGS scene flag eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS
                                 (SAPIEN enable_external_forces_every_iteration) for the CPU scene
  XGP_RT_CLICK_QF_ZERO=1         remove the stick-click preload qf after loading (single-factor)
  XGP_RT_CLICK_PRELOAD_AS_TARGET=1  move the click preload from qf into the implicit drive target
                                 (target = qf/K, qf = 0: the same affine law qf + K*(target... ) inside the drive)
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
EXT_FORCES = os.environ.get('XGP_RT_EXT_FORCES')
CLICK_QF_ZERO = os.environ.get('XGP_RT_CLICK_QF_ZERO') == '1'
CLICK_PRELOAD_AS_TARGET = os.environ.get('XGP_RT_CLICK_PRELOAD_AS_TARGET') == '1'
ZERO_RESTITUTION = os.environ.get('XGP_RT_ZERO_RESTITUTION') == '1'  # every gamepad and probe shape material
# Velocity-iteration sweep: at case step SWEEP_STEP use SWEEP_VEL velocity iterations (gamepad and probe),
# step once more with the policy, write SWEEP_OUT and exit (deterministic replay up to SWEEP_STEP).
SWEEP_STEP = int(os.environ['XGP_RT_SWEEP_STEP']) if os.environ.get('XGP_RT_SWEEP_STEP') else None
SWEEP_VEL = int(os.environ.get('XGP_RT_SWEEP_VEL', '16'))
SWEEP_OUT = os.environ.get('XGP_RT_SWEEP_OUT')
SWEEP_JOINT = os.environ.get('XGP_RT_SWEEP_JOINT', 'left_stick_click')
# Diagnostic retry under the owner's smaller-sphere rule (2026-11-23, SP-1 fallback): probe radius in m; start_m is
# recomputed as point_m - direction*(radius + approach_clearance_m) as in the SP-1 sphere-press executor.
PROBE_RADIUS = float(os.environ['XGP_RT_PROBE_RADIUS_M']) if os.environ.get('XGP_RT_PROBE_RADIUS_M') else None
RECORD = {'substeps': SUB, 'gamepad_iterations': GAMEPAD_ITERS, 'probe_iterations': PROBE_ITERS,
          'click_upper_m': CLICK_UPPER, 'click_damping_scale': CLICK_DAMPING,
          'external_forces_every_iteration': EXT_FORCES, 'click_qf_zero': CLICK_QF_ZERO,
          'click_preload_as_target': CLICK_PRELOAD_AS_TARGET,
          'zero_restitution': ZERO_RESTITUTION, 'probe_radius_m': PROBE_RADIUS, 'readback': {}}
_setup, _reset = ex.RobotwinPressExecutor.setup, ex.RobotwinPressExecutor.reset_case


def cpu_scene(*, timestep, **kwargs):
    """run_suite.cpu_scene with the TGS external-force flag selected at creation."""
    import sapien
    previous = sapien.physx.get_scene_config()
    config = sapien.physx.get_scene_config()
    if EXT_FORCES is not None:
        config.enable_external_forces_every_iteration = EXT_FORCES == '1'
    sapien.physx.set_scene_config(config)
    try:
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    finally:
        sapien.physx.set_scene_config(previous)
    scene.set_timestep(timestep)
    return scene


def setup(self, pose, dt=.004):
    _setup(self, pose, dt / SUB)
    system = self.scene.physx_system
    RECORD['readback']['external_forces_every_iteration'] = bool(system.get_enable_external_forces_every_iteration())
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
        if CLICK_QF_ZERO or CLICK_PRELOAD_AS_TARGET:
            index = [j.name for j in self.art.get_active_joints()].index(side + '_stick_click')
            qf = self.art.get_qf()
            if CLICK_PRELOAD_AS_TARGET:
                target = float(joint.get_drive_target()[0]) + float(qf[index]) / joint.stiffness
                joint.set_drive_target(target)
            qf[index] = 0.
            self.art.set_qf(qf)
        RECORD['readback'][side + '_stick_click'] = {
            'limits': joint.get_limits().tolist(), 'stiffness': joint.stiffness, 'damping': joint.damping,
            'force_limit': joint.force_limit, 'target': joint.get_drive_target().tolist(),
            'qf': float(self.art.get_qf()[[j.name for j in self.art.get_active_joints()].index(side + '_stick_click')]),
            'scene_timestep': float(self.scene.get_timestep()),
            'gamepad_iterations': [self.art.get_solver_position_iterations(), self.art.get_solver_velocity_iterations()]}


def reset_case(self, suite, case):
    _reset(self, suite, case)
    self._sweep_n = 0
    if PROBE_ITERS and getattr(self, 'probe_art', None) is not None:
        p, v = (int(x) for x in PROBE_ITERS.split(','))
        self.probe_art.set_solver_position_iterations(p)
        self.probe_art.set_solver_velocity_iterations(v)
    probe = getattr(self, 'probe_art', None)
    if ZERO_RESTITUTION:
        links = list(self.art.get_links()) + (list(probe.get_links()) if probe is not None else [self.ball])
        values = set()
        for link in links:
            for shape in link.get_collision_shapes():
                material = shape.physical_material
                material.set_restitution(0.)
                values.add(float(material.restitution))
        RECORD['readback']['restitution_values'] = sorted(values)
    if probe is not None:
        RECORD['readback']['probe_iterations'] = [probe.get_solver_position_iterations(), probe.get_solver_velocity_iterations()]


def _sweep_state(self):
    names = [j.name for j in self.art.get_active_joints()]
    i = names.index(SWEEP_JOINT)
    contacts = []
    for c in self.scene.get_contacts():
        pair = sorted(b.entity.name for b in c.bodies)
        if 'test_ball' in pair:
            contacts.append({'pair': pair, 'impulse_ns': [list(map(float, pt.impulse)) for pt in c.points],
                             'separation_m': [float(pt.separation) for pt in c.points]})
    return {'q': float(self.art.get_qpos()[i]), 'qd': float(self.art.get_qvel()[i]),
            'ball_velocity': [float(x) for x in self.ball.linear_velocity], 'contacts': contacts,
            'iterations': [self.art.get_solver_position_iterations(), self.art.get_solver_velocity_iterations()]}


def step(self, dt_s):
    if dt_s != self.dt:
        raise ValueError('Frozen timestep mismatch')
    n = getattr(self, '_sweep_n', 0)
    self._sweep_n = n + 1
    if SWEEP_STEP is not None and n == SWEEP_STEP:
        saved = [(b, b.get_solver_velocity_iterations()) for b in (self.art, getattr(self, 'probe_art', None)) if b is not None]
        for b, _ in saved:
            b.set_solver_velocity_iterations(SWEEP_VEL)
        self._sweep_before = _sweep_state(self)
        for _ in range(SUB):
            self.scene.step()
        self._sweep_after = _sweep_state(self)
        for b, v in saved:
            b.set_solver_velocity_iterations(v)
        return
    for _ in range(SUB):
        self.scene.step()
    if SWEEP_STEP is not None and n == SWEEP_STEP + 1:
        Path(SWEEP_OUT).write_text(json.dumps({'sweep_step': SWEEP_STEP, 'sweep_vel': SWEEP_VEL, 'joint': SWEEP_JOINT,
            'before': self._sweep_before, 'after_sweep_step': self._sweep_after, 'after_next_step': _sweep_state(self),
            'variant': RECORD}, indent=1) + '\n')
        os._exit(0)


run_suite.cpu_scene = cpu_scene
ex.RobotwinPressExecutor.setup = setup
ex.RobotwinPressExecutor.reset_case = reset_case
ex.RobotwinPressExecutor.step = step

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--suite', type=Path, required=True)
    p.add_argument('--timestep', type=float, default=None)
    p.add_argument('--case', action='append', dest='cases')
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    suite = load_suite(a.suite)
    if PROBE_RADIUS is not None:
        from dataclasses import replace
        import numpy as np
        approach = suite.settings['approach_clearance_m']
        cases = tuple(replace(c, plan={**c.plan, 'start_m': (np.asarray(c.plan['point_m']) - np.asarray(c.plan['direction'])
                                                              * (PROBE_RADIUS + approach)).tolist()}) for c in suite.cases)
        suite = replace(suite, settings={**suite.settings, 'radius_m': PROBE_RADIUS}, cases=cases)
        RECORD['start_m'] = {c.case_id: list(c.plan['start_m']) for c in suite.cases if not a.cases or c.case_id in a.cases}
    if a.timestep:
        from tests.acceptance.robotwin.timestep_protocol import resample_suite
        suite = resample_suite(a.timestep, suite)
    code = run_suite.run(a.resources, a.output, a.cases, None, 0, True, suite=suite)
    (a.output / 'diagnostic_variant.json').write_text(json.dumps(RECORD, indent=1) + '\n')
    raise SystemExit(code)
