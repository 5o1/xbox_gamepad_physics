"""Invoke the unchanged frozen timestep suite with public solver overrides.

The suite's accepted flag deliberately still demands the baseline policy.
Compare its original per-case results for physics regression decisions.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import time
from unittest.mock import patch


def run(a):
    import sapien
    from tests.acceptance.robotwin import executor, run_suite, timestep_suite
    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(a.resources.resolve())
    os.environ['XGP_ACCEPTANCE_PUBLIC_RESOURCES'] = '1'
    original_scene = run_suite.cpu_scene
    original_setup = executor.RobotwinPressExecutor.setup
    original_step = sapien.Scene.step
    receipts, steps = [], []
    current = {'index': -1}

    def cpu_scene(*, timestep, **kwargs):
        config = sapien.physx.get_scene_config()
        config.enable_tgs = a.candidate != 'pgs'
        # timestep_suite sets cpu_workers=0 through the supported keyword API;
        # this wheel does not expose it as a PhysxSceneConfig field.
        sapien.physx.set_scene_config(config)
        return original_scene(timestep=timestep, **kwargs)

    def setup(e, pose, dt=.004):
        original_setup(e, pose, dt)
        before = [e.art.get_solver_position_iterations(), e.art.get_solver_velocity_iterations()]
        if a.candidate == 'tgs_1_1':
            e.art.set_solver_position_iterations(1)
            e.art.set_solver_velocity_iterations(1)
        current['index'] += 1
        steps.append(dict(steps=0, physics_wall_ns=0, physics_cpu_ns=0))
        receipts.append(dict(case_index=current['index']+1, timestep=float(e.scene.get_timestep()),
                             iterations_before=before,
                             iterations_after=[e.art.get_solver_position_iterations(),
                                               e.art.get_solver_velocity_iterations()],
                             scene_enable_tgs=bool(e.scene.physx_system.config.enable_tgs),
                             scene_gravity=e.scene.physx_system.config.gravity.tolist(),
                             loader_policy=asdict(e.gamepad.solver_policy)))

    def step(scene):
        wall, cpu = time.perf_counter_ns(), time.process_time_ns()
        result = original_step(scene)
        wall, cpu = time.perf_counter_ns()-wall, time.process_time_ns()-cpu
        if current['index'] >= 0:
            record = steps[current['index']]
            record['steps'] += 1
            record['physics_wall_ns'] += wall
            record['physics_cpu_ns'] += cpu
        return result

    started = time.perf_counter()
    with patch.object(run_suite, 'cpu_scene', cpu_scene), \
         patch.object(executor.RobotwinPressExecutor, 'setup', setup), \
         patch.object(sapien.Scene, 'step', step):
        summary = timestep_suite.run(a.resources, a.output, a.dt)
    for receipt, record in zip(receipts, steps):
        receipt.update(record)
        receipt['wall_us_per_step'] = record['physics_wall_ns']/record['steps']/1000
        receipt['cpu_us_per_step'] = record['physics_cpu_ns']/record['steps']/1000
        receipt['physics_rtf'] = record['steps']*a.dt/(record['physics_wall_ns']/1e9)
    wall = time.perf_counter()-started
    output = dict(candidate=a.candidate, timestep=a.dt, affinity=sorted(os.sched_getaffinity(0)),
                  suite_wall_s=wall, original_suite_accepted=summary['accepted'],
                  original_readbacks_match=summary['readbacks_match'],
                  note='The unmodified suite accepted/readbacks_match demand baseline iterations; compare original case physics scores separately.',
                  runtime=receipts,
                  sources={str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                           for top in ('src', 'tests/acceptance')
                           for p in Path(top).rglob('*') if p.is_file() and p.suffix in ('.py', '.json')})
    output['total_steps'] = sum(r['steps'] for r in steps)
    output['physics_wall_us_per_step'] = sum(r['physics_wall_ns'] for r in steps)/output['total_steps']/1000
    output['physics_cpu_us_per_step'] = sum(r['physics_cpu_ns'] for r in steps)/output['total_steps']/1000
    output['physics_rtf'] = output['total_steps']*a.dt/(sum(r['physics_wall_ns'] for r in steps)/1e9)
    output['end_to_end_rtf'] = output['total_steps']*a.dt/wall
    (a.output/'override_receipt.json').write_text(json.dumps(output, indent=2)+'\n')
    print('Completed', a.candidate, a.dt, summary['results'], flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--candidate', choices=('baseline', 'tgs_1_1', 'pgs'), required=True)
    p.add_argument('--dt', type=float, choices=(.001, .004), required=True)
    run(p.parse_args())


if __name__ == '__main__':
    main()
