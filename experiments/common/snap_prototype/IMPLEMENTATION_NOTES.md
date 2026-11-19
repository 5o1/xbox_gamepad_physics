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

A3 correction 1 (startup, before engine cases): installed MuJoCo 3.16 exposes
packed inertia as data.M rather than older data.qM. The inertia readback was
updated to M[0] for this single-DOF model. No physics value changed.

A3 correction 2 (runtime check serialization): numpy comparison booleans were
not JSON serializable. Pass fields are now explicitly converted to Python bool
in runtime-write and expressibility results. No threshold changed.

A3 validation executed: all four alternating same-step spring writes exactly
match the implicit scalar formula; all 16 branch-equilibrium checks pass (max
error/T 1.590282003313127e-16). All 184 point runs were evaluated before all
32 probes. Engine-projected contact force agrees with the independent contact
constraint-row generalized force on every probe step. No third A3 fix was
needed. All 216 MuJoCo cases fail K5; these are reported without tuning limits.
All other applicable engine criteria pass. Eight fine-reference C2b K3
components fail under the literal five-fine-step condition; all full 10 s hold
states persist. Pinned-core overhead uses 20000 measured steps per loop.

A1 correction 2 (final interface review): scalar force/potential calls originally
returned zero-dimensional numpy arrays. They now return native float exactly as
the fixed interface declares; vector calls retain arrays. The numeric formulas
and full-trace metrics are unchanged. All 21 self-checks pass after this change.

A1 correction 3 (final energy review): max_t R omitted the initial R(0)=0,
so wholly dissipative engine runs reported a negative maximum. The maximum
now includes the zero initial baseline. No pass/fail result changes. Existing
metrics were updated by max(old_max,0), which is exactly equivalent to adding
the initial sample; engine and regenerated reference rows are recomputed as
independent checks. This exhausts the A1 implementation-bug correction budget.
