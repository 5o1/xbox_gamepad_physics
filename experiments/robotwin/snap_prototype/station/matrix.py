"""Sequential ST-1/ST-2 station runs; external inputs are read-only handles."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np

CONFIGS = ('base', 'wheel_ctrl', 'flag', 'flag_32', 'it32')
CONDITIONS = ('static', 'active', 'contact')


def save(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def counters():
    return {int(r.split()[0][3:]): list(map(int, r.split()[1:]))
            for r in Path('/proc/stat').read_text().splitlines()
            if r.startswith('cpu') and r[3:4].isdigit()}


def host_sample(core=None):
    before = counters()
    time.sleep(1)
    after = counters()
    rows = []
    for index in sorted(os.sched_getaffinity(0)):
        delta = [y-x for x, y in zip(before[index], after[index])]
        total = sum(delta[:8])
        rows.append(dict(core=index, idle_share=(delta[3]+delta[4])/total if total else 0.))
    chosen = max(rows, key=lambda r: (r['idle_share'], -r['core'])) if core is None else next(r for r in rows if r['core'] == core)
    return dict(timestamp=time.time(), loadavg_1min=os.getloadavg()[0],
                loadavg_text=Path('/proc/loadavg').read_text().strip(),
                pinned_core=chosen['core'], idle_share=chosen['idle_share'],
                sample_seconds=1, idle_definition='idle plus iowait / total first eight proc-stat counters',
                all_cores=rows if core is None else None)


def tree_hash(root):
    files = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
             for top in ('src', 'configs', 'reports') for p in sorted((root/top).rglob('*'))
             if p.is_file() and '__pycache__' not in p.parts}
    return hashlib.sha256(json.dumps(files, sort_keys=True).encode()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('root', 'station', 'aq-probe', 'a3-env', 'l2-env', 'resources', 'workspace', 'library'):
        p.add_argument('--'+key, required=True, type=Path)
    p.add_argument('--station-commit', required=True)
    a = p.parse_args()
    a.root = a.root.resolve()
    output = a.root/'st2'
    output.mkdir(exist_ok=False)
    initial = host_sample()
    core = initial['pinned_core']
    save(output/'host-selection.json', initial)
    env = dict(os.environ, PYTHONPATH=f'{a.root}/code:{a.root}/code/src:{a.station}/src',
               GAMEPAD_VLA_WORKSPACE=str(a.workspace), XBOX_GAMEPAD_PHYSICS_RESOURCES=str(a.resources),
               CUDA_VISIBLE_DEVICES='', DISPLAY='', OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1',
               MKL_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
    expected_identity = None
    expected_station_hash = tree_hash(a.station)
    index = dict(status='running', core=core, runs=[], stability={},
                 station_mirror_hash=expected_station_hash, target_identity=[])
    save(output/'index.json', index)

    def run(config, condition, round_index, behavior=False):
        nonlocal expected_identity
        label = f'behavior-{condition}-{config}' if behavior else f'timing-{condition}-r{round_index+1}-{config}'
        cell = output/label
        entry = dict(label=label, config=config, condition=condition, round=round_index+1,
                     behavior=behavior, output=str(cell), host_before=host_sample(core))
        if tree_hash(a.station) != expected_station_hash:
            raise RuntimeError('critical station input identity mismatch before run')
        interpreter = (a.l2_env if config in ('wheel_ctrl', 'flag', 'flag_32') else a.a3_env)/'bin/python'
        cmd = ['taskset', '-c', str(core), str(interpreter),
               str(a.root/'code/experiments/robotwin/snap_prototype/station/benchmark.py'),
               '--aq-probe', str(a.aq_probe), '--output', str(cell), '--condition', condition,
               '--config', config, '--repetitions', '1', '--steps', '3000',
               '--library', str(a.library), '--station-commit', a.station_commit]
        if behavior:
            cmd.append('--behavior')
        entry['command'] = cmd
        index['runs'].append(entry)
        save(output/'index.json', index)
        with (output/(label+'.log')).open('w') as log:
            result = subprocess.run(cmd, cwd=a.station, env=env, stdout=log, stderr=subprocess.STDOUT)
        entry.update(returncode=result.returncode, host_after=host_sample(core))
        save(output/'index.json', index)
        if result.returncode:
            raise RuntimeError(f'cell failed: {label}; see log/readback')
        receipt = json.loads((cell/'summary.json').read_text())
        identity = dict(source=receipt['source_hash'], probe=receipt['provenance']['aq_probe_sha256'],
                        resources=receipt['provenance']['manifest_sha256'], station=receipt['station_commit'])
        if expected_identity is None:
            expected_identity = identity
            index['input_identity'] = identity
        if identity != expected_identity or tree_hash(a.station) != expected_station_hash:
            raise RuntimeError(f'critical input identity mismatch: {label}')
        expected_file = a.root/'code/src/xbox_gamepad_physics/__init__.py'
        if any(Path(r['xbox_gamepad_physics_file']).resolve() != expected_file for r in receipt['runtime']):
            raise RuntimeError('critical imported source path mismatch')
        print(label, receipt['distribution']['total_cpu']['median_us'], flush=True)
        return receipt

    try:
        for condition in CONDITIONS:
            baselines = []
            for round_index in range(3):
                for config in CONFIGS:
                    receipt = run(config, condition, round_index)
                    if config == 'base':
                        baselines.append(receipt['distribution']['total_cpu']['median_us'])
                        if len(baselines) == 3:
                            center = float(np.median(baselines))
                            fractions = [x/center-1 for x in baselines]
                            passed = all(abs(x) <= .10 for x in fractions)
                            index['stability'][condition] = dict(base_full_cpu_medians_us=baselines,
                                median_us=center, relative_deviations=fractions, passed=passed)
                            save(output/'index.json', index)
                            if not passed:
                                raise RuntimeError(f'critical ST-2 stability gate failed: {condition}')
        for condition in CONDITIONS:
            reference = None
            for config in CONFIGS:
                run(config, condition, 0, behavior=True)
                with np.load(output/f'behavior-{condition}-{config}'/'states_0.npz') as state:
                    targets = {s: state[f'{s}_targets'].copy() for s in ('left', 'right')}
                if reference is None:
                    reference = targets
                equal = all(np.array_equal(targets[s], reference[s]) for s in reference)
                record = dict(condition=condition, config=config, targets_identical_to_base=equal)
                index['target_identity'].append(record)
                save(output/'index.json', index)
                if not equal:
                    raise RuntimeError(f'critical deterministic target mismatch: {condition}/{config}')
        index['status'] = 'complete'
    except Exception as exc:
        index.update(status='critical_stop', failure=str(exc))
        raise
    finally:
        save(output/'index.json', index)


if __name__ == '__main__':
    main()
