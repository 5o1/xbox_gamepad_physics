"""Invoke the unchanged frozen timestep suite with public solver overrides.

The suite's accepted flag deliberately still demands the baseline policy.
Compare its original per-case results for physics regression decisions.
"""
import argparse
from dataclasses import asdict
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import time
import traceback
from contextlib import nullcontext
from unittest.mock import patch

from .full_l2 import GROUPS as L2_GROUPS

L2_VERSION = '3.0.3+concon.physx5.6.1.a3.l2dev1'
L2_CONE_JUSTIFICATION = (
    'Reviewer-authorized test-only exception: l2dev1 is the a3 source and the '
    'identical a3 PhysX patch plus two opt-in bindings (B2 patch file list and '
    'hashes). The native-cone requirement is unchanged; B2 tests show default '
    'behavior identical to a3. Source files and every other check are unchanged.'
)


def digital_button_links(resources):
    """Use the frozen contract: digital scalars, D-pad splits and Pair event.

    Trigger scalar channels and stick tilt axes are analog and stay untouched.
    """
    path = resources/'common/xbox_one_s/motion/full_controls.json'
    value = json.loads(path.read_text())
    bindings = value['bindings']
    names = {r['joint'] for r in bindings['scalars']
             if r['channel'] not in ('left_trigger','right_trigger')}
    names.update(r['joint'] for r in bindings['splits'])
    names.update(r['joint'] for r in bindings['physical_events'])
    return sorted({r['child'] for r in value['joints'] if r['name'] in names})


def run(a):
    import sapien
    from tests.acceptance.robotwin import executor, run_suite, timestep_suite
    from xbox_gamepad_physics.robotwin import physical
    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(a.resources.resolve())
    os.environ['XGP_ACCEPTANCE_PUBLIC_RESOURCES'] = '1'
    original_scene = run_suite.cpu_scene
    original_setup = executor.RobotwinPressExecutor.setup
    original_step = sapien.Scene.step
    receipts, steps = [], []
    current = {'index': -1}
    before_allowlist = physical.NATIVE_D6_COMPATIBLE_VERSIONS
    after_allowlist = before_allowlist
    if a.allow_l2_native_cone:
        installed = importlib.metadata.version('sapien')
        if a.candidate not in L2_GROUPS or not L2_GROUPS[a.candidate]['flag'] or installed != L2_VERSION:
            raise ValueError('The authorized native-cone exception applies only to the exact L2 wheel and L2 groups')
        if L2_VERSION not in after_allowlist:
            after_allowlist = (*before_allowlist,L2_VERSION)
    exception_record = dict(module=physical.__name__,symbol='NATIVE_D6_COMPATIBLE_VERSIONS',
                            before=list(before_allowlist),after=list(after_allowlist),
                            applied=bool(a.allow_l2_native_cone),
                            installed_sapien=importlib.metadata.version('sapien'),
                            justification=L2_CONE_JUSTIFICATION if a.allow_l2_native_cone else 'Baseline: no allowlist monkeypatch')
    factors = L2_GROUPS.get(a.candidate,dict(flag=False,cfm0=False,boost=False))
    digital = digital_button_links(a.resources)
    native = None
    if a.library:
        from .run import Native
        native = Native(a.library)

    def cpu_scene(*, timestep, **kwargs):
        config = sapien.physx.get_scene_config()
        config.enable_tgs = a.candidate != 'pgs'
        if hasattr(config,'enable_external_forces_every_iteration'):
            config.enable_external_forces_every_iteration = factors['flag']
        elif factors['flag']:
            raise RuntimeError('Selected combination requires the L2 scene-creation binding')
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
        elif factors['boost']:
            position,velocity = (32,1) if dt==.001 else (128,16)
            e.art.set_solver_position_iterations(position)
            e.art.set_solver_velocity_iterations(velocity)
        links = e.art.get_links()
        cfm_before = {l.name:float(l.get_cfm_scale()) if hasattr(l,'get_cfm_scale') else None for l in links}
        if factors['cfm0']:
            for link in links:
                if link.name in digital:
                    link.set_cfm_scale(0.)
        getter = getattr(e.scene.physx_system,'get_enable_external_forces_every_iteration',None)
        flag = bool(getter()) if getter else bool(native.flags(links[1])&(1<<16)) if native else None
        current['index'] += 1
        steps.append(dict(steps=0, physics_wall_ns=0, physics_cpu_ns=0))
        receipts.append(dict(case_index=current['index']+1, timestep=float(e.scene.get_timestep()),
                             iterations_before=before,
                             iterations_after=[e.art.get_solver_position_iterations(),
                                               e.art.get_solver_velocity_iterations()],
                             scene_enable_tgs=bool(e.scene.physx_system.config.enable_tgs),
                             scene_gravity=e.scene.physx_system.config.gravity.tolist(),
                             loader_policy=asdict(e.gamepad.solver_policy),
                             external_force_flag_readback=flag,
                             cfm_before=cfm_before,
                             cfm_after={l.name:float(l.get_cfm_scale()) if hasattr(l,'get_cfm_scale') else None for l in links},
                             cfm_unavailable_reason=None if hasattr(links[0],'get_cfm_scale') else 'a3 has no public CFM getter; no CFM setter is called',
                             cfm_modified_links=digital if factors['cfm0'] else [],
                             iteration_override_scope='whole gamepad articulation' if factors['boost'] else 'none/policy'))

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
    try:
        binding = patch('xbox_gamepad_physics.resources.resource_root',return_value=a.resources.resolve()) if a.snapshot_binding else nullcontext()
        cone_exception = patch.object(physical,'NATIVE_D6_COMPATIBLE_VERSIONS',after_allowlist) if a.allow_l2_native_cone else nullcontext()
        with binding, cone_exception, patch.object(run_suite, 'cpu_scene', cpu_scene), \
             patch.object(executor.RobotwinPressExecutor, 'setup', setup), \
             patch.object(sapien.Scene, 'step', step):
            summary = timestep_suite.run(a.resources, a.output, a.dt)
    except Exception as exc:
        a.output.mkdir(parents=True,exist_ok=True)
        error = dict(candidate=a.candidate,timestep=a.dt,snapshot_binding=a.snapshot_binding,
                     exception=type(exc).__name__,message=str(exc),traceback=traceback.format_exc(),
                     physics_steps=sum(r['steps'] for r in steps),completed_setups=len(receipts),
                     native_cone_allowlist_exception=exception_record)
        exception_record['restored_to_before'] = physical.NATIVE_D6_COMPATIBLE_VERSIONS == before_allowlist
        (a.output/'native_cone_allowlist_exception.json').write_text(json.dumps(exception_record,indent=2)+'\n')
        (a.output/'setup_error.json').write_text(json.dumps(error,indent=2)+'\n')
        raise
    for receipt, record in zip(receipts, steps):
        receipt.update(record)
        receipt['wall_us_per_step'] = record['physics_wall_ns']/record['steps']/1000
        receipt['cpu_us_per_step'] = record['physics_cpu_ns']/record['steps']/1000
        receipt['physics_rtf'] = record['steps']*a.dt/(record['physics_wall_ns']/1e9)
    wall = time.perf_counter()-started
    exception_record['restored_to_before'] = physical.NATIVE_D6_COMPATIBLE_VERSIONS == before_allowlist
    (a.output/'native_cone_allowlist_exception.json').write_text(json.dumps(exception_record,indent=2)+'\n')
    output = dict(candidate=a.candidate, timestep=a.dt, affinity=sorted(os.sched_getaffinity(0)),
                  suite_wall_s=wall, original_suite_accepted=summary['accepted'],
                  original_readbacks_match=summary['readbacks_match'],
                  note='The unmodified suite accepted/readbacks_match demand baseline iterations; compare original case physics scores separately.',
                  runtime=receipts,
                  native_cone_allowlist_exception=exception_record,
                  factors=factors,resource_binding='existing immutable-snapshot resource_root binding' if a.snapshot_binding else 'public resource resolver',
                  digital_button_links=digital,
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
    p.add_argument('--candidate', choices=('baseline', 'tgs_1_1', 'pgs',*L2_GROUPS), required=True)
    p.add_argument('--dt', type=float, choices=(.001, .004), required=True)
    p.add_argument('--snapshot-binding',action='store_true')
    p.add_argument('--library',type=Path)
    p.add_argument('--allow-l2-native-cone',action='store_true',
                   help='Reviewer-authorized experiment-only exact L2 version allowlist extension')
    run(p.parse_args())


if __name__ == '__main__':
    main()
