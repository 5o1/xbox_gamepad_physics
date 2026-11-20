"""Reuse the existing AQ station benchmark with Task R's binding and timestep.

This is a simulation-only cost measurement, not snap acceptance or hardware I/O.
"""
import argparse
import importlib.metadata
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

import sapien

from experiments.robotwin.station_rtf import benchmark
from ..rc.pad_suite import L2_VERSION, L2_CONE_JUSTIFICATION


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--aq-probe', type=Path, required=True)
    p.add_argument('--resources', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--dt', type=float, choices=(.001, .004), required=True)
    p.add_argument('--scope', choices=('station', 'pad_only'), required=True)
    p.add_argument('--condition', choices=('static', 'contact'), default='static')
    p.add_argument('--iterations', nargs=2, type=int, required=True)
    p.add_argument('--steps', type=int, default=3000)
    p.add_argument('--repetitions', type=int, default=3)
    a = p.parse_args()
    from dexhand_workstation import collection, collection_sapien
    from xbox_gamepad_physics.robotwin import physical
    from xbox_gamepad_physics import resources
    aq = benchmark.load_probe(a.aq_probe)
    original_bench = aq.bench

    def scope_bench(*args, **kwargs):
        args = list(args)
        if a.scope == 'pad_only':
            args[4], args[5] = False, 'pad_only'
        return original_bench(*args, **kwargs)

    aq.bench = scope_bench
    original_factory = collection.create_backend
    receipts = []

    def factory(*args, **kwargs):
        sapien.physx.set_scene_config(cpu_workers=0, enable_tgs=True,
                                     enable_external_forces_every_iteration=True)
        b = original_factory(*args, **kwargs)
        receipts.append(dict(actual_dt=float(b.scene.get_timestep()),
                             flag=bool(b.scene.physx_system.get_enable_external_forces_every_iteration()),
                             robot_iterations={side:[r.get_solver_position_iterations(), r.get_solver_velocity_iterations()]
                                               for side,r in b.robots.items()}))
        step = b.step

        def at_timestep(_requested_dt):
            return step(a.dt)

        b.step = at_timestep
        return b

    installed = importlib.metadata.version('sapien')
    if installed != L2_VERSION:
        raise RuntimeError(f'Exact authorized L2 environment required, got {installed}')
    before = physical.NATIVE_D6_COMPATIBLE_VERSIONS
    after = before if L2_VERSION in before else (*before, L2_VERSION)
    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(a.resources.resolve())
    argv = [benchmark.__file__, '--aq-probe', str(a.aq_probe), '--output', str(a.output),
            '--condition', a.condition, '--iterations', *map(str, a.iterations),
            '--steps', str(a.steps), '--repetitions', str(a.repetitions), '--always-awake']
    with patch.object(collection_sapien, 'PHYSICS_DT', a.dt), \
         patch.object(collection, 'create_backend', side_effect=factory), \
         patch.object(benchmark, 'load_probe', return_value=aq), \
         patch.object(resources, 'resource_root', return_value=a.resources.resolve()), \
         patch.object(physical, 'NATIVE_D6_COMPATIBLE_VERSIONS', after), \
         patch.object(sys, 'argv', argv):
        benchmark.main()
    context = dict(scope=a.scope, dt=a.dt, iterations=a.iterations,
                   command_affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
                   scene_receipts=receipts,
                   scheduling='Reuse AQ preparation step count, then 500 warmup steps and measured steps; each backend step uses the requested dt. At 4 ms the preparation lasts four times as much simulated time.',
                   scope_note='Pad-only removes robots using AQ existing ablation; no snap controller or external presser in this timing. Station uses original constant-gain gamepad, not a prototype snap integration.',
                   native_cone_allowlist_exception=dict(module=physical.__name__, symbol='NATIVE_D6_COMPATIBLE_VERSIONS',
                        before=list(before), after=list(after), justification=L2_CONE_JUSTIFICATION,
                        restored=physical.NATIVE_D6_COMPATIBLE_VERSIONS == before),
                   resource_binding='Same process-only immutable snapshot resolver binding as S7; no resource lock or source edit')
    (a.output/'cost_context.json').write_text(json.dumps(context, indent=2)+'\n')


if __name__ == '__main__':
    main()
