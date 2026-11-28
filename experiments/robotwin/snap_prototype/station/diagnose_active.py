"""Analyze the existing ST-2 active bases; no simulation or mutable external input."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from experiments.robotwin.snap_prototype.station.matrix import counters


def correlation(x, y):
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if np.ptp(x) == 0 or np.ptp(y) == 0:
        return dict(pearson=None, reason='constant input; correlation undefined')
    return dict(pearson=float(np.corrcoef(x, y)[0, 1]), reason=None)


def describe(x):
    return dict(mean=float(np.mean(x)), median=float(np.median(x)), p95=float(np.percentile(x,95)),
                min=float(np.min(x)), max=float(np.max(x)))


def current_sibling_sample(core):
    text = Path(f'/sys/devices/system/cpu/cpu{core}/topology/thread_siblings_list').read_text().strip()
    siblings = []
    for item in text.split(','):
        if '-' in item:
            start, stop = map(int,item.split('-'))
            siblings.extend(range(start,stop+1))
        else:
            siblings.append(int(item))
    before = counters()
    started = time.time()
    time.sleep(1)
    after = counters()
    idle = {}
    for c in siblings:
        d = [y-x for x,y in zip(before[c],after[c])]
        idle[str(c)] = (d[3]+d[4])/sum(d[:8])
    return dict(pinned_core=core, topology_text=text, sibling_cores=[c for c in siblings if c!=core],
                timestamp=started, sample_seconds=1, idle_shares=idle,
                historical_per_run_sibling_idle_share=None,
                limitation='Historical per-run samples recorded only the pinned core. This sample is current, not retrospective.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('root', type=Path)
    a = p.parse_args()
    source = a.root/'st2'
    index = json.loads((source/'index.json').read_text())
    results, arrays, hashes = [], {}, {}
    for repetition in range(1,4):
        cell = source/f'timing-active-r{repetition}-base'
        state = np.load(cell/'states_0.npz')
        times = np.load(cell/'step_times.npz')
        receipt = json.loads((cell/'summary.json').read_text())
        rb = receipt['runtime'][0]
        features, splits = {}, {}
        for side in ('left','right'):
            for kind in ('arm','hand'):
                mask = [i for i,n in enumerate(rb['joint_names'][side])
                        if (n in rb['arm_joint_names'][side]) == (kind=='arm')]
                q = state[f'{side}_qpos'][:,mask]
                target = state[f'{side}_targets'][:,mask]
                travel = np.abs(np.diff(q,axis=0)).sum(axis=1)
                delta = np.abs(np.diff(target,axis=0)).sum(axis=1)
                update = np.any(np.diff(target,axis=0)!=0,axis=1)
                key = f'{side}_{kind}'
                splits[key] = dict(total_joint_travel_rad=float(travel.sum()),
                    per_joint_travel_rad=np.abs(np.diff(q,axis=0)).sum(axis=0).tolist(),
                    target_update_transitions=int(update.sum()), distinct_target_vectors=int(len(np.unique(target,axis=0))),
                    total_target_travel_rad=float(delta.sum()), step_travel_rad=describe(travel))
                features[key+'_travel_rad'] = travel
                features[key+'_target_delta_rad'] = delta
                features[key+'_target_update'] = update.astype(int)
        for kind in ('arm','hand'):
            features[kind+'_travel_rad'] = sum(features[s+'_'+kind+'_travel_rad'] for s in ('left','right'))
            features[kind+'_target_delta_rad'] = sum(features[s+'_'+kind+'_target_delta_rad'] for s in ('left','right'))
        features['pair_count'] = state['pair_count'][1:]
        native, full = times['native_cpu_0_ns'][1:]/1000, times['total_cpu_0_ns'][1:]/1000
        features['full_minus_native_cpu_us'] = full-native
        correlations = {timer:{name:correlation(cpu,value) for name,value in features.items()}
                        for timer,cpu in [('native_cpu',native),('full_cpu',full)]}
        results.append(dict(repetition=repetition, measured_steps=3000, increments=2999,
            full_cpu_us=describe(times['total_cpu_0_ns']/1000), native_cpu_us=describe(times['native_cpu_0_ns']/1000),
            split_metrics=splits,
            total_arm_joint_travel_rad=sum(splits[s+'_arm']['total_joint_travel_rad'] for s in ('left','right')),
            total_hand_joint_travel_rad=sum(splits[s+'_hand']['total_joint_travel_rad'] for s in ('left','right')),
            contact_pair_count=describe(state['pair_count']), contact_pair_count_histogram={str(k):int(v) for k,v in zip(*np.unique(state['pair_count'],return_counts=True))},
            correlations=correlations,
            cpu_native_full_correlation=correlation(native,full),
            aq_wall_component_means=receipt['result']['trials'][0]))
        arrays[repetition] = {s:state[f'{s}_targets'].copy() for s in ('left','right')}
        for file in ('states_0.npz','step_times.npz','summary.json'):
            hashes[str((cell/file).relative_to(a.root))] = hashlib.sha256((cell/file).read_bytes()).hexdigest()
    pairs = []
    for left,right in [(1,2),(1,3),(2,3)]:
        pairs.append(dict(repetitions=[left,right], sides={side:dict(
            equal_step_fraction=float(np.mean(np.all(arrays[left][side]==arrays[right][side],axis=1))),
            max_target_difference_rad=float(np.max(np.abs(arrays[left][side]-arrays[right][side])))) for side in ('left','right')}))
    selection = json.loads((source/'host-selection.json').read_text())
    sibling = current_sibling_sample(index['core'])
    sibling['initial_matrix_selection_samples'] = [r for r in selection['all_cores'] if r['core'] in [index['core'],*sibling['sibling_cores']]]
    output = dict(runs=results, target_sequence_pairwise=pairs, smt=sibling, input_sha256=hashes,
        definitions=dict(travel='sum_j sum_t abs(qpos[t,j]-qpos[t-1,j]); 2999 within-measurement intervals; missing warmup-to-first-measured increment excluded',
            updates='Recorded native drive-target transitions and unique target vectors, not unrecorded AQ 100-Hz incoming packet events',
            correlation='Pearson on 2999 aligned same-step CPU samples and qpos/target increments; no causal claim or independent-sample significance test',
            target_input_limitation='Old runs did not record raw AQ command event timestamps; smooth drive targets may change every step between 100-Hz commands'))
    (a.root/'active-diagnosis.json').write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps(dict(runs=[dict(repetition=r['repetition'],cpu_median_us=r['full_cpu_us']['median'],arm_travel_rad=r['total_arm_joint_travel_rad'],hand_travel_rad=r['total_hand_joint_travel_rad'],contacts=r['contact_pair_count'],full_correlations={k:v for k,v in r['correlations']['full_cpu'].items() if k in ('arm_travel_rad','hand_travel_rad','arm_target_delta_rad','pair_count')}) for r in results],smt=sibling),indent=2))


if __name__ == '__main__':
    main()
