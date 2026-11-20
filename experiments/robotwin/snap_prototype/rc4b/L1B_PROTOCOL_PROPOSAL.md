# L1b: finite-mass fingertip protocol proposal (not adopted)

Ruling R-1's post-hoc drive-mechanism gate finds the deficit absent in all 48
dynamic-sphere holds and all 48 articulation-fingertip holds. The largest
absolute deviation of ratio_q from 1 is 2.383e-6 and 1.572e-6, respectively.
The kinematic path is confirmed under the revised gate (48/48), while its
original commanded-depth gate stays mixed (33/48).

The finite-mass fixtures retain substantial commanded-depth errors: up to
9.349% T for the world-pinned dynamic sphere and 9.413% T for the fingertip.
An absent drive deficit does not mean an exact positional hold or contact GO.
The sphere centers stay within 4.577e-10 m and 2.029e-7 m of their requested
centers in the tail, respectively. The button's contact response is distinct
from the presser servo's positional error.

For a station whose fingertips are dynamic articulation links, these holds
support testing the real contact path before paying for a whole-pad iteration
boost. They do not establish that a full robot, moving contact, snap relay,
friction, limits, or the complete frozen matrix is correct. No engine or station
change follows automatically from this result.

Proposed owner decision: register a future protocol that uses a finite-mass,
position-driven one-link articulation fingertip as the station-representative
contact presser, and reports actual button displacement and commanded presser
depth separately. Keep the present kinematic v2 matrix as a separately labeled
regression/control result. Register any new trajectory, servo settings, and
criteria before executing a replacement acceptance matrix. Do not rewrite v2
or report the current static holds as 32/32 probe passes.

The measured fixture is a 4 mm sphere, mass 0.02 kg, uniform-sphere inertia,
and one prismatic DOF along the inward normal at the requested contact point.
Its force position drive has k=1e7 N/m, c=2*sqrt(k*m)=894.427 N*s/m, target zero,
and force cap 1e6 N. These are diagnostic servo choices, not calibrated robot
or fingertip material parameters. Gamepad physical parameters are unchanged.

Source basis: the public PhysX 5.6.1 tag places dynamic contacts before the
articulation drive in `DyTGSDynamics.cpp:2566-2588`, whereas kinematic contacts
are solved internally after the drive in
`DyFeatherstoneArticulation.cpp:4570-4733`. These are different solver paths.
The experiment separates their measured behavior; it does not isolate solver
ordering from every other path difference.

Station cost for this option is the unmodified project-policy station baseline.
No proxy architecture, feedback coupling, new engine setting, or protocol
change is implemented. The final report carries the independently measured
baseline timing and its workload limits.
