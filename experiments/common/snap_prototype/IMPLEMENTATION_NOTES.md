# Implementation decisions and bug budget

The registered JSON is unchanged. A1 synthetic falsification: 21 checks pass.
A1 uses per-case K3 components; the suite must conjoin C1 and all four holds.
Physical curve parameters are placeholders, with the applicability and uncertainty
stated by protocol.json. No hardware model validation is claimed.

A1 correction 1 (code review before engine execution): the report-only impact
quantity selected the maximum limit impulse over the first-arrival neighborhood,
which could select subsequent sustained limit support in an engine. It now takes
the first nonzero native limit impulse after first bottom arrival. Fine-reference
values are unchanged because each inelastic bottom arrival has one impulse.
Synthetic criterion checks pass again. Full-resolution scoring was later vectorized/chunked for
memory efficiency, with the same synthetic checks rerun successfully. The first
serial reference attempt was stopped for performance and restarted completely
with two workers. That incomplete attempt is not acceptance evidence.

A2 correction 1 (code review before probe execution): the moving-probe constraint
could repeatedly locate a zero-time top-stop event while the probe crossed q=0,
and could leave positive velocity at the exact final bottom endpoint. The fix
waits at the stop until probe arrival and applies the bottom inelastic impulse at
the endpoint. Point-force calculations are unchanged. Validation: the complete
probe suite will be run after the point-force convergence gate; verify q>=s,
q in [0,T], and zero final bottom velocity using full-resolution traces. The
kernel source fingerprint names the compiled library, allowing a fresh runner to
load the corrected kernel. The already-running parent predates this loader change;
its probe outputs will be regenerated in a fresh process before reporting.

Unspecified implementation choices: classical fixed-step RK4; 42 bisections for
stop events; accepted-step-start relay/memory; piecewise linear probe position
between prescribed samples, with unilateral force and inelastic impulses;
Simpson integration of sustained probe force; at most 8 events per fine step;
two workers; 131072-sample energy chunks; stored reference plots at 2 kHz. The
1.25 us candidate requires a 0.625 us comparison run, which is a diagnostic h/2,
not an additional selectable h. No case durations or sample counts are reduced.

The q comparison uses every fine-step sample: exact coarse endpoints and linear
interpolation at the intervening fine endpoints. Memory switch times use the
accepted step-start event times. Report-only dynamics use full-resolution states
and located stop impulses. Values near zero use the frozen 1e-6 SI absolute test.

A2 validation executed: all 184 h-vs-h/2 comparisons pass at h=1.25 us;
all 32 probe references were regenerated with the corrected kernel in a fresh
process. Full-resolution q>=max(0,s(t+h)) and [0,T] bounds hold to the
1e-9 T numerical verification tolerance; the stored validation maxima are zero.
No further A2 corrections were needed.
