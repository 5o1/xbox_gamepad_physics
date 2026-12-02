"""Shared preregistered scoring for both checkout-only backend probes."""
import math


def score(rows, protocol):
    # Each row: t_s, force_N, q_m (post physics tick).
    travel = protocol['travel_m']
    valid = all(math.isfinite(float(r[k])) for r in rows for k in ('t_s', 'force_N', 'q_m'))
    up = [r for r in rows if r['t_s'] <= 3.0 + 1e-10]
    onset = None
    for i in range(len(up) - 4):
        if all(r['q_m'] > 1e-7 for r in up[i:i+5]):
            onset = up[i]['force_N']
            break
    def crossing(signal):
        target = signal * travel
        for a, b in zip(up, up[1:]):
            if a['q_m'] < target <= b['q_m']:
                f = (target-a['q_m'])/(b['q_m']-a['q_m'])
                return a['force_N'] + f*(b['force_N']-a['force_N'])
        return None
    low, high = crossing(.05), crossing(.95)
    window = None if low is None or high is None else high-low
    end_ramp = min(rows, key=lambda r: abs(r['t_s']-6.0))
    at78 = min(up, key=lambda r: abs(r['force_N']-7.8))
    out = dict(valid=valid, onset_N=onset, crossing_05_N=low, crossing_95_N=high,
               window_N=window, reset_end_ramp_signal=end_ramp['q_m']/travel,
               reset_final_signal=rows[-1]['q_m']/travel,
               min_q_m=min(r['q_m'] for r in rows), max_q_m=max(r['q_m'] for r in rows),
               peak_signal=max(r['q_m'] for r in rows)/travel,
               signal_near_7_8N=at78['q_m']/travel,
               onset_pass=onset is not None and 7.03 <= onset <= 7.77,
               window_pass=window is not None and 0 <= window <= 1.0,
               reset_pass=rows[-1]['q_m']/travel <= .05)
    out['pass'] = valid and all(out[k] for k in ('onset_pass','window_pass','reset_pass'))
    return out
