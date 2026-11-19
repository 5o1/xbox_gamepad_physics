"""Reviewer aggregation: one pass/fail table (backend x dt x button x K1..K6) from per-case metrics.

Inputs: Track B per_case.csv (SAPIEN groups) and Track A trackA_tables.json (MuJoCo groups, references).
Point-force cases only in the main table; probe cases in a second table. No criterion is recomputed here;
this only combines the per-case outputs of the shared metrics.evaluate.
"""
import csv, json, sys, collections
from pathlib import Path

A_JSON, B_CSV, OUT = map(Path, sys.argv[1:4])
EXTRA = [Path(x) for x in sys.argv[4:]]  # extra Track A diagnostic tables (rows with metrics)
rows = []
for r in csv.DictReader(open(B_CSV)):
    rows.append(dict(backend='SAPIEN', group=r['group'], dt=float(r['dt']), button=r['button'], case=r['case_id'],
                     m={k: json.loads(r[k]) for k in ('K1', 'K2', 'K3', 'K4', 'K5', 'K6')}))
for r in json.load(open(A_JSON))['rows']:
    be = r['backend']
    if be in ('continuous_reference', 'reduced_reference'):
        backend, group = 'reference', be
    else:
        backend, group = 'MuJoCo', r.get('group') or be
    rows.append(dict(backend=backend, group=group, dt=float(r['dt']), button=r['button'], case=r['case_id'], m=r['metrics']))

for x in EXTRA:
    d = json.load(open(x)); d = d['rows'] if isinstance(d, dict) else d
    for r in d:
        rows.append(dict(backend='MuJoCo', group=r.get('group') or 'click_limit', dt=float(r['dt']), button=r['button'], case=r['case_id'], m=r['metrics']))

BUTTONS = ['A', 'Guide', 'LB', 'Dpad_up']
cells = collections.defaultdict(list)
for r in rows:
    cells[(r['backend'], r['group'], r['dt'], r['button'], r['case'].startswith('C5'))].append(r)

def verdict(ms):
    flags = [m['pass'] for m in ms if m.get('applicable')]
    if not flags:
        return 'N/A'
    return 'PASS' if all(flags) else 'FAIL'

def fmt(x, p=3):
    return 'n/a' if x is None else f'{x:.{p}g}'

def point_row(rs):
    by = {r['case']: r['m'] for r in rs}
    c1 = by.get('C1_ramp', {})
    k1 = c1.get('K1', {})
    w = k1.get('windows', {})
    K1 = f"{verdict([k1])} H {fmt(w.get('H', {}).get('rms_pct_Fp'))} / L {fmt(w.get('L', {}).get('rms_pct_Fp'))}" if k1 else 'n/a'
    k2s = [m['K2'] for m in by.values() if m['K2'].get('applicable')]
    if k2s:
        nc = [k['N_cross'] for k in k2s]
        miss = sum(x is None for x in nc)
        K2 = f"{verdict(k2s)} N {max([x for x in nc if x is not None], default=None)}" + (f" ({miss} no snap)" if miss else '') + f", rest {max(k['Rest'] for k in k2s)}"
    else:
        K2 = 'N/A (fine step)'
    k3s = [m['K3'] for m in by.values() if m['K3'].get('applicable')]
    rel = c1.get('K3', {}).get('release_P_over_Fr')
    holds = [k for k in k3s if k.get('component') == 'hold']
    K3 = f"{verdict(k3s)} rel {fmt(rel, 4)} Fr, holds {sum(bool(k['pass']) for k in holds)}/{len(holds)}"
    k4s = [m['K4'] for m in by.values() if m['K4'].get('applicable')]
    K4 = f"{verdict(k4s)} {sum(bool(k['pass']) for k in k4s)}/{len(k4s)} cases" if k4s else 'n/a'
    k5s = [m['K5'] for m in by.values()]
    K5 = f"{verdict(k5s)} {fmt(max(k['overtravel_pct_T'] for k in k5s))}%T, reb {max(k['max_rebounds'] for k in k5s)}"
    k6s = [m['K6'] for m in by.values()]
    ratios = [k['growth']['ratio'] for k in k6s if k.get('growth') and k['growth'].get('ratio') is not None]
    gok = all(k['growth']['pass'] for k in k6s if k.get('growth'))
    K6 = (f"{verdict(k6s)} fin {'Y' if all(k['finite'] for k in k6s) else 'N'}, growth {'ok' if gok else 'FAIL'}"
          f" (max {fmt(max(ratios, default=None))}), R {fmt(max(k['max_energy_residual_pct_FpT'] for k in k6s))}%FpT")
    return [K1, K2, K3, K4, K5, K6], len(by)

def probe_row(rs):
    by = {r['case']: r['m'] for r in rs}
    k1s = [m['K1'] for m in by.values() if m['K1'].get('applicable')]
    h = max(k['windows']['H']['rms_pct_Fp'] or 0 for k in k1s); l = max(k['windows']['L']['rms_pct_Fp'] or 0 for k in k1s)
    k5s = [m['K5'] for m in by.values()]; k6s = [m['K6'] for m in by.values()]
    return [f"{verdict(k1s)} H {fmt(h)} / L {fmt(l)}", f"{verdict(k5s)} {fmt(max(k['overtravel_pct_T'] for k in k5s))}%T, reb {max(k['max_rebounds'] for k in k5s)}",
            f"{verdict(k6s)} R {fmt(max(k['max_energy_residual_pct_FpT'] for k in k6s))}%FpT"], len(by)

ORDER = [('SAPIEN', 'main'), ('SAPIEN', 'cfm0'), ('SAPIEN', 'implicit_load'), ('SAPIEN', 'implicit_load_cfm0'),
         ('MuJoCo', 'mujoco_discrete'), ('MuJoCo', 'discrete'), ('MuJoCo', 'mujoco'), ('MuJoCo', 'click_limit'), ('MuJoCo', 'mujoco_click_limit'),
         ('reference', 'continuous_reference'), ('reference', 'reduced_reference')]
groups = sorted({(k[0], k[1]) for k in cells}, key=lambda g: ORDER.index(g) if g in ORDER else 99)
out = ['| Backend / group | dt ms | Button | K1 branch RMS %Fp (<=5) | K2 snap steps (<=5) / rest (<=2) | K3 hysteresis | K4 no chatter | K5 overtravel %T (<=1) / rebounds | K6 finite / growth / energy residual %FpT (<=2) | cases |',
       '|---|---|---|---|---|---|---|---|---|---|']
for g in groups:
    for dt in sorted({k[2] for k in cells if k[:2] == g}):
        for b in BUTTONS:
            rs = cells.get((g[0], g[1], dt, b, False))
            if not rs:
                continue
            vals, n = point_row(rs)
            out.append(f"| {g[0]} {g[1]} | {dt*1000:g} | {b} | " + ' | '.join(vals) + f" | {n} |")
out += ['', '| Backend / group | dt ms | Button | K1 probe ramp RMS %Fp | K5 overtravel %T | K6 energy residual %FpT | cases |', '|---|---|---|---|---|---|---|']
for g in groups:
    for dt in sorted({k[2] for k in cells if k[:2] == g}):
        for b in BUTTONS:
            rs = cells.get((g[0], g[1], dt, b, True))
            if not rs:
                continue
            vals, n = probe_row(rs)
            out.append(f"| {g[0]} {g[1]} | {dt*1000:g} | {b} | " + ' | '.join(vals) + f" | {n} |")
OUT.write_text('\n'.join(out) + '\n')
print('\n'.join(out))
print('groups', groups)
