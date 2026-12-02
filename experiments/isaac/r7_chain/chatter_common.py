"""Backend-neutral end-stop chatter metrics over a hold window (numpy only).

Inputs are per physics step: time (s), click q (m), click upper limit (m), probe position
along the press axis (m, increasing = deeper), contact force magnitude on the stick (N)
and the probe's commanded force along the press axis (N, positive = pushing).
"""
import numpy as np


def metrics(t, q, upper, probe_depth, contact, command):
    t, q, probe_depth = (np.asarray(x, dtype=float) for x in (t, q, probe_depth))
    contact, command = np.asarray(contact, dtype=float), np.asarray(command, dtype=float)
    dt = float(np.median(np.diff(t))) if len(t) > 1 else None
    at_stop = q >= upper - 1e-9
    dip = q < upper - 1e-6
    out = {'steps': int(len(q)), 'dt_s': dt,
           'q_min_mm': float(q.min() * 1e3), 'q_max_mm': float(q.max() * 1e3),
           'q_peak_to_peak_mm': float((q.max() - q.min()) * 1e3), 'q_std_mm': float(q.std() * 1e3),
           'fraction_steps_at_stop': float(at_stop.mean()), 'fraction_steps_below_stop_by_1um': float(dip.mean()),
           'contact_min_n': float(contact.min()), 'contact_max_n': float(contact.max()),
           'fraction_steps_without_contact': float((contact <= 1e-6).mean()),
           'probe_depth_peak_to_peak_mm': float((probe_depth.max() - probe_depth.min()) * 1e3),
           'command_min_n': float(command.min()), 'command_max_n': float(command.max())}
    # Dip events: maximal runs of steps below the stop by more than 1 um.
    starts = np.flatnonzero(dip & ~np.r_[False, dip[:-1]])
    out['dip_events'] = int(len(starts))
    out['dip_mean_spacing_steps'] = float(np.diff(starts).mean()) if len(starts) > 2 else None
    out['dip_mean_spacing_ms'] = out['dip_mean_spacing_steps'] * dt * 1e3 if out['dip_mean_spacing_steps'] and dt else None
    x = q - q.mean()
    if len(x) > 8 and x.std() > 0:
        spectrum = np.abs(np.fft.rfft(x))
        freq = np.fft.rfftfreq(len(x), dt)
        k = int(spectrum[1:].argmax()) + 1
        out['fft_dominant_period_ms'] = float(1e3 / freq[k])
        out['fft_dominant_period_steps'] = float(1 / (freq[k] * dt))
        p = probe_depth - probe_depth.mean()
        if p.std() > 0:
            lags = range(-12, 13)
            corr = [float(np.corrcoef(x[max(0, -L):len(x) - max(0, L)], p[max(0, L):len(p) - max(0, -L)])[0, 1]) for L in lags]
            best = int(np.nanargmax(np.abs(corr)))
            out['probe_vs_q_corr_lag0'] = corr[12]
            out['probe_vs_q_best_lag_steps'] = list(lags)[best]
            out['probe_vs_q_best_corr'] = corr[best]
        c = contact - contact.mean()
        if c.std() > 0:
            out['contact_vs_q_corr_lag0'] = float(np.corrcoef(x, c)[0, 1])
    else:
        out['fft_dominant_period_ms'] = None
    return out
