"""Sequential Isaac frozen-suite campaign over several prepared resource trees.

One Isaac process per (condition, resource label); labels run back to back for
each condition so both sets see the same machine state. Physics failures never
stop the campaign. Before every process the GPU compute-process list is read;
if any compute process exists (ours have all exited by then), the campaign stops
with status 'stopped_gpu_busy' instead of competing.

Layout under --root: code/ (git archive), helpers/ (this directory),
resources/<label>/, output/<label>/<condition>/, logs/<label>/<condition>.log.
Existing final results are kept unless --force; `--only` takes comma-separated
condition-id prefixes. `--code` selects another checkout and `--entry` another
per-condition script or module (for example tests.acceptance.isaac.stick_click). Conditions: readback fixed/free, T1, T2, T3P, T4 (26).
"""
import argparse
import json
import os
import subprocess
import time
from pathlib import Path

FINAL = {'passed', 'failed_physics', 'execution_error'}


def conditions(code):
    acc = code / 'tests/acceptance/isaac'
    p = json.loads((acc / 'stick_click_protocol.json').read_text())
    p3 = json.loads((acc / 'stick_click_t3_point_v2.json').read_text())
    history = json.loads((acc / 'data/source_native_20261107.json').read_text())
    protocol, point = str(acc / 'stick_click_protocol.json'), str(acc / 'stick_click_t3_point_v2.json')
    rows = [(f'readback_{m}', ['--protocol', protocol, '--test', 'readback', '--root-mode', m]) for m in ['fixed', 'free']]
    for side in ['left', 'right']:
        for angle in p['T1']['angles_deg']:
            rows.append((f'T1_{side}_{angle}', ['--protocol', protocol, '--test', 'T1', '--side', side, '--angle', str(angle)]))
    for side in ['left', 'right']:
        for multiplier in p['T2']['force_multipliers']:
            rows.append((f'T2_{side}_{multiplier}', ['--protocol', protocol, '--test', 'T2', '--side', side, '--multiplier', str(multiplier)]))
    for side in ['left', 'right']:
        for force in p3['vertical_forces_n']:
            rows.append((f'T3P_{side}_{force}', ['--protocol', point, '--test', 'T3P', '--side', side, '--normal-force', str(force)]))
    for case in [c['case'] for c in history['T4']['cases']]:
        rows.append((f'T4_{case}', ['--protocol', protocol, '--test', 'T4', '--case-id', case]))
    return rows


def gpu_state():
    apps = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name,used_memory', '--format=csv,noheader'],
                          capture_output=True, text=True).stdout.strip()
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,utilization.gpu', '--format=csv,noheader'],
                         capture_output=True, text=True).stdout.strip()
    return apps, gpu


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--labels', default='baseline,r7')
    parser.add_argument('--only')
    parser.add_argument('--force', action='store_true')
    parser.add_argument('--name', default='campaign')
    parser.add_argument('--code', type=Path, help='code checkout (default ROOT/code)')
    parser.add_argument('--entry', help='script path or module run per condition (default ROOT/helpers/stick_click_r7.py)')
    a = parser.parse_args()
    root = a.root.resolve()
    labels = a.labels.split(',')
    code_dir = (a.code or root / 'code').resolve()
    entry = a.entry or str(root / 'helpers/stick_click_r7.py')
    rows = conditions(code_dir)
    if a.only:
        prefixes = a.only.split(',')
        rows = [r for r in rows if any(r[0].startswith(x) for x in prefixes)]
    summary_path = root / (a.name + '.json')
    summary = {'status': 'running', 'labels': labels, 'code': str(code_dir), 'entry': entry, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'runs': []}

    def save():
        summary_path.write_text(json.dumps(summary, indent=2) + '\n')

    save()
    for name, extra in rows:
        for label in labels:
            output = root / 'output' / label / name
            result_path = output / 'result.json'
            if not a.force and result_path.exists():
                previous = json.loads(result_path.read_text())
                if previous.get('status') in FINAL:
                    summary['runs'].append({'id': name, 'label': label, 'skipped_existing': True,
                                            'status': previous.get('status'), 'passed': previous.get('passed')})
                    save()
                    continue
            apps, gpu = gpu_state()
            if apps:
                summary.update(status='stopped_gpu_busy', stopped_at=[name, label], compute_apps=apps, gpu=gpu)
                save()
                print('STOP gpu busy', apps, flush=True)
                return 2
            logs = root / 'logs' / label
            logs.mkdir(parents=True, exist_ok=True)
            env = {'XGP_R7_KIT_LOG': str(logs / ('kit_' + name + '.log')), 'XGP_R7_CODE': str(code_dir)}
            command = ['bash', str(root / 'helpers/run_remote.sh'), entry,
                       '--resources', str(root / 'resources' / label), '--output', str(output), *extra]
            start = time.time()
            with (logs / (name + '.log')).open('w') as log:
                code = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                                      env={**os.environ, **env}).returncode
            result = json.loads(result_path.read_text()) if result_path.exists() else {'status': 'missing_result', 'passed': None}
            summary['runs'].append({'id': name, 'label': label, 'exit': code, 'duration_s': round(time.time() - start, 1),
                                    'gpu_before': gpu, 'status': result.get('status'), 'passed': result.get('passed'),
                                    'error': result.get('error')})
            save()
            print(name, label, code, result.get('status'), result.get('passed'), flush=True)
    summary['status'] = 'completed'
    summary['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
    save()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
