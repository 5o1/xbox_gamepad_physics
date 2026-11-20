"""Recompute ST-1/ST-2 distributions, matched-round ratios and behavior metrics."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from experiments.robotwin.snap_prototype.station.matrix import CONFIGS, CONDITIONS


def stats(values):
    return dict(median_us=float(np.median(values)/1000),
                p95_us=float(np.percentile(values, 95)/1000), max_us=float(np.max(values)/1000),
                over_800us_steps=int(np.count_nonzero(values > 800000)), measured_steps=len(values))


def spread(values):
    return dict(median=float(np.median(values)), range=[min(values), max(values)], rounds=values)


def tracking(state, rb):
    result = {}
    for side in ('left', 'right'):
        for kind in ('arm', 'hand'):
            mask = [i for i, name in enumerate(rb['joint_names'][side])
                    if (name in rb['arm_joint_names'][side]) == (kind == 'arm')]
            qpos = state[f'{side}_qpos'][:, mask]
            targets = state[f'{side}_targets'][:, mask]
            error = qpos-targets
            result[f'{side}_{kind}'] = dict(rms_rad=float(np.sqrt(np.mean(error**2))),
                max_rad=float(np.max(np.abs(error))), indices=mask, joints=len(mask))
    return result


def owners(path):
    contacts = json.loads(path.read_text())
    return sorted({tuple(c['owners']) for step in contacts for c in step})


def first_difference(left, right):
    # Bit identity includes signed zeros; arrays are saved native values in float64.
    diff = np.any(left.view(np.uint8).reshape(len(left), -1) != right.view(np.uint8).reshape(len(right), -1), axis=1)
    return int(np.flatnonzero(diff)[0]) if np.any(diff) else None


def summarize(root):
    index = json.loads((root/'st2/index.json').read_text())
    cells, receipts, timed_tracking = {}, {}, []
    for run in index['runs']:
        path = root/'st2'/run['label']
        if not (path/'summary.json').exists():
            continue
        receipt = json.loads((path/'summary.json').read_text())
        receipts[run['label']] = receipt
        state = np.load(path/'states_0.npz')
        tracks = tracking(state, receipt['runtime'][0])
        if run['behavior']:
            continue
        arrays = np.load(path/'step_times.npz')
        calculated = {}
        for timer in ('native', 'total', 'native_cpu', 'total_cpu'):
            values = arrays[f'{timer}_0_ns']
            if len(values) != 3000:
                raise RuntimeError(f'bad measured step count: {run["label"]}')
            calculated[timer] = stats(values)
            old = receipt['distribution'][timer]['trials'][0]
            if any(calculated[timer][key] != old[key] for key in calculated[timer]):
                raise RuntimeError(f'raw distribution mismatch: {run["label"]}/{timer}')
        cells[(run['condition'], run['round'], run['config'])] = calculated
        timed_tracking.append(dict(label=run['label'], tracking=tracks))
    timings = []
    for condition in CONDITIONS:
        for config in CONFIGS:
            row = dict(condition=condition, config=config, clocks={}, quiet_estimates=None)
            for timer in ('native', 'total', 'native_cpu', 'total_cpu'):
                trials, ratios = [], {'median': [], 'p95': []}
                for r in range(1, 4):
                    cell = cells.get((condition, r, config))
                    base = cells.get((condition, r, 'base'))
                    if cell is None:
                        continue
                    trials.append(dict(round=r, **cell[timer]))
                    if base is not None:
                        for metric in ratios:
                            ratios[metric].append(cell[timer][metric+'_us']/base[timer][metric+'_us'])
                if trials:
                    row['clocks'][timer] = dict(trials=trials,
                        median_us=spread([t['median_us'] for t in trials]),
                        p95_us=spread([t['p95_us'] for t in trials]),
                        max_us=max(t['max_us'] for t in trials),
                        over_800us_steps=sum(t['over_800us_steps'] for t in trials),
                        measured_steps=sum(t['measured_steps'] for t in trials),
                        ratios_to_same_round_base={k: spread(v) for k,v in ratios.items() if v})
            if 'total_cpu' in row['clocks']:
                ratios = row['clocks']['total_cpu']['ratios_to_same_round_base']
                ref = dict(static=327., active=520., contact=389.)[condition]
                row['quiet_estimates'] = dict(condition_stability_passed=index['stability'].get(condition,{}).get('passed'),
                    median_us=ref*ratios['median']['median'],
                    median_range_us=[ref*x for x in ratios['median']['range']],
                    contact_p95_us=412.6*ratios['p95']['median'] if condition == 'contact' else None,
                    contact_p95_range_us=[412.6*x for x in ratios['p95']['range']] if condition == 'contact' else None,
                    method='published base full-step value x median of matched-round full-step thread CPU ratios; estimates only')
            timings.append(row)
    behavior, wheel_identity, targets = [], [], []
    for condition in CONDITIONS:
        paths = {c: root/'st2'/f'behavior-{condition}-{c}' for c in CONFIGS}
        states = {c: np.load(p/'states_0.npz') for c,p in paths.items() if (p/'states_0.npz').exists()}
        if 'base' in states:
            for c,state in states.items():
                differences = {side:first_difference(states['base'][f'{side}_targets'],state[f'{side}_targets']) for side in ('left','right')}
                targets.append(dict(condition=condition, config=c, first_differing_step_0based=differences,
                                    identical=all(v is None for v in differences.values())))
        for candidate,reference in [('flag','base'),('flag_32','it32')]:
            if candidate not in states or reference not in states:
                continue
            ref, flag = states[reference], states[candidate]
            rb = receipts[f'behavior-{condition}-{reference}']['runtime'][0]
            ref_t, flag_t = tracking(ref, rb), tracking(flag, rb)
            errors = {}
            for split in ref_t:
                r,f = ref_t[split],flag_t[split]
                side = split.split('_')[0]
                threshold = max(.10*r['rms_rad'], 1e-4)
                errors[split] = dict(reference=r, candidate=f, tolerance_rad=threshold,
                    absolute_rms_difference_rad=abs(f['rms_rad']-r['rms_rad']),
                    unchanged=abs(f['rms_rad']-r['rms_rad']) <= threshold,
                    trajectory_deviation_max_rad=float(np.abs(flag[f'{side}_qpos'][:,r['indices']]-ref[f'{side}_qpos'][:,r['indices']]).max()))
            fraction = float(np.mean(ref['pair_count'] == flag['pair_count']))
            ref_owners = owners(paths[reference]/'contacts_0.json')
            flag_owners = owners(paths[candidate]/'contacts_0.json')
            ref_impulse, flag_impulse = float(np.mean(ref['robot_pad_impulse_Ns'])), float(np.mean(flag['robot_pad_impulse_Ns']))
            behavior.append(dict(condition=condition, comparison=f'{candidate} vs {reference}', tracking=errors,
                contact_pair_count_equal_fraction=fraction, contact_pair_counts_pass=fraction >= .99,
                reference_owner_pairs=ref_owners, candidate_owner_pairs=flag_owners,
                owner_pair_sets_equal=ref_owners == flag_owners,
                reference_mean_robot_pad_impulse_Ns=ref_impulse, candidate_mean_robot_pad_impulse_Ns=flag_impulse,
                mean_impulse_relative_difference=(flag_impulse-ref_impulse)/ref_impulse if ref_impulse != 0 else None,
                impulse_relative_difference_reason='zero reference mean' if ref_impulse == 0 else None,
                unchanged=all(v['unchanged'] for v in errors.values()) and fraction >= .99 and ref_owners == flag_owners))
        if 'base' in states and 'wheel_ctrl' in states:
            differences = {name: first_difference(states['base'][name],states['wheel_ctrl'][name])
                           for name in ('left_qpos','right_qpos','pad_qpos')}
            firsts = [v for v in differences.values() if v is not None]
            wheel_identity.append(dict(condition=condition, bit_identical=not firsts,
                first_differing_step_0based=min(firsts) if firsts else None, per_articulation=differences))
    files = {str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
             for top in ('raw','st2','st2-attempt1') for p in sorted((root/top).rglob('*')) if p.is_file()}
    return dict(status=index['status'],failure=index.get('failure'),timings=timings,
        stability=index['stability'],behavior=behavior,wheel_identity=wheel_identity,target_identity=targets,
        timed_tracking=timed_tracking,run_index=index,raw_sha256=files,
        readbacks={label:dict(runtime=r['runtime'],provenance=r['provenance'],source_hash=r['source_hash'],allowlist=r['allowlist']) for label,r in receipts.items()})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    a = p.parse_args()
    result = summarize(a.root)
    (a.root/'summary-st2.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(status=result['status'],timing_cells=sum(bool(r['clocks']) for r in result['timings']),
                         behavior_pairs=len(result['behavior']),stability=result['stability'])))


if __name__ == '__main__':
    main()
