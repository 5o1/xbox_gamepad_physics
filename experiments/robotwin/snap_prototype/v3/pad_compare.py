"""Offline comparison of unchanged pad-suite output; never starts physics."""
import argparse
import json
from pathlib import Path

from ..rc.report_full import case_key, passed
from ..run_sapien import save_json
from .run import differences

SUITES = ('T1', 'T2', 'cone', 'T3v2', 'T4')


def compare(current, reference, reproduction):
    cells, mismatches, improvements, regressions = [], [], [], []
    for suite in SUITES:
        old = json.loads((reference/suite/'results.json').read_text())['results']
        new = json.loads((current/suite/'results.json').read_text())['results']
        old = {case_key(suite,r):r for r in old}
        new = {case_key(suite,r):r for r in new}
        if old.keys() != new.keys():
            mismatches.append(dict(suite=suite, membership_old=list(old), membership_new=list(new)))
        for name, before in old.items():
            if name not in new:
                continue
            after = new[name]
            delta = differences(after, before, f'{suite}.{name}') if reproduction else []
            cell = dict(suite=suite, case=name, baseline_passed=passed(before), current_passed=passed(after),
                        baseline=before, current=after, differences=delta)
            cells.append(cell)
            if delta:
                mismatches.append(dict(suite=suite,case=name,differences=delta))
            if passed(before) and not passed(after):
                regressions.append(dict(suite=suite,case=name))
            if not passed(before) and passed(after):
                improvements.append(dict(suite=suite,case=name))
    return dict(comparison='S7 baseline reproduction' if reproduction else 'l2_flag vs current a3 baseline',
                cells=len(cells), baseline_passed=sum(r['baseline_passed'] for r in cells),
                current_passed=sum(r['current_passed'] for r in cells),
                critical_gate_passed=not mismatches if reproduction else None,
                nonregression_passed=not regressions, mismatches=mismatches,
                improvements=improvements, regressions=regressions, cases=cells)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--current',type=Path,required=True)
    p.add_argument('--reference',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--reproduction',action='store_true')
    a=p.parse_args()
    record=compare(a.current,a.reference,a.reproduction)
    save_json(a.output,record)
    print({k:v for k,v in record.items() if k!='cases'},flush=True)
    if a.reproduction and not record['critical_gate_passed']:
        raise SystemExit(2)


if __name__=='__main__':
    main()
