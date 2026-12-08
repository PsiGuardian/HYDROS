# OPTIMUM VI — COMPATIBILITAS / FUNDAMENTA

Base: 8646176379a6b7e37635ac525a10c96cccc4a9fa (CONCORDANTIA).
ANGLE — ENERGIE — SYMETRIE — PERTE — TEMPS.
Research candidate; no production transition, material law, release metadata
or Origins vendor change. Historical RSL-04/05 acceptance unchanged.

## OPT-EXP-15 — mass-metric compatibility (ANGLE, ENERGIE, SYMETRIE, PERTE, TEMPS)

Audit: reuse rigid-contact.js native mixed inertia, inverse inertia and
directional row primitives, numeric-kernel.packDirectionalJacobian and
articulatedJointFrame for native experiment geometry. PRAEVISIO's existing
Gram-Schmidt is a fixed-dimension, scaled locomotion condition indicator,
not a mechanical projection. No second contact or articulated solver.

New read-only query exported through index.js:
observeConstraintCompatibleMotion(bodies,rows). Up to 32 bodies, 64 scalar
rows. Rows explicitly declare {a,b,kind:'point',pointM,direction} for
relative point velocity along a unit world direction at one common world
point, or {a,b,kind:'angular',direction} for relative angular velocity.
Body IDs must be unique; a fixed-fixed row is refused. Fixed bodies have
zero mobility and are excluded from accessibleDof. Existing primitive and
convex body validation applies; convex bodies require native coefficients.
Returns detached compatible velocities/angular velocities, hypothetical
per-body linear/angular impulses, numerical rank, accessibleDof, indices
of discarded dependent rows, before/after scalar rates and normalized
residual, total/compatible/incompatible kinetic energies and closure error.
Point rates in m/s; angular rates in rad/s. Impulses in N s and kg m²/s.

For homogeneous bilateral equalities Jv=0 at one frozen configuration,
positive definite mobile mass matrix M, minimize
    0.5*(vc-v)^T M (vc-v) subject to Jvc=0.
The real-arithmetic solution is
    vc = v - M^-1 J^T (J M^-1 J^T)^+ Jv.
The corresponding impulse on mobile bodies is M(vc-v). It minimizes
the inverse-mass quadratic impulse norm, not Euclidean impulse magnitude,
work debit or actuator effort. For fixed bodies the implementation uses
zero mobility and reports representative constraint reactions; reaction
distribution among redundant rows need not be unique.

Implementation: normalize each covector q by sqrt(q M^-1 q^T); twice
orthogonalize against accepted covectors in the inverse-mass metric.
Ordered normalized residual length <=1e-10 is treated as dependent.
Projection sums the orthonormal directions; report energy of the removed
component directly, and independently evaluate energy of the compatible
velocities. Refuse nonfinite results, negative incompatible energy, or
normalized velocity/energy closure residual above the explicit 1e-8
relative checks. This is floating numerical rank, not certified exact
rank, and near-degenerate geometry can depend on ordering/tolerance.
Complexity O(rows^2*bodies) and bounded input; no measured speed claim.
No state mutation, time advance, pose correction or energy debit.

The rows are an explicit idealization, not automatic extraction of all
native constraints. In native joints away from stops: ball uses three
point rows; hinge adds two angular rows; slider uses two transverse point
rows and three angular rows. A six-row rigid connection leaves six
collective DOFs for two mobile bodies. A point row treats opening and
closing alike; actual unilateral contacts, compliant cohesion, friction,
motor targets, stop limits, fatigue, preload and force/torque caps require
the native solver. Incompatible means incompatible with the DECLARED
equality, not necessarily destructive. No arbitrary impulse is committed.
Compatible velocity at one instant does not imply future equilibrium,
stress safety or actuator reachability. Research symbol is referenced in
plugin.js; qualified selective vendor ABI unchanged.

## OPT-EXP-16 — native STABILIS and damaged-state diagnostics (all five)

Reuse the same RSL fixture. For each of four active grips, build three
common-midpoint velocity rows from the existing articulatedJointFrame.
For each surviving cohesive patch with nonzero gap, add one point row at
the midpoint along the separation direction. Its scalar rate matches the
native gap derivative: shifting the two material anchors to the midpoint
only changes the relative velocity by a cross-product perpendicular to
the separation. These extra rows model frozen gap rates, not a rigid
replacement for the native cohesive material. Broken patches excluded.
Compare grip-only projection and combined projection. Replay 12.5 ms
loading prefix, 32 ms constant and two-phase corrections from STABILIS.

| State | Explicit rows | Numerical rank | Mobile DOFs retained | Incompatible kinetic uJ |
|---|---:|---:|---:|---:|
| Preventive start |16|10|8|554.060639163|
| Original recovered state |15|9|9|1084.955067078|
| Constant correction release |16|10|8|359.382554765|
| Two-phase correction release |16|10|8|0.007173410|

All grip-only ranks are 6 from 12 rows. Grip-only incompatible energies
at the four states, in J: 4.0634978085e-14, 1.3319066684e-13,
2.1456218372e-15, 1.6527457437e-29. Thus the grip velocity constraints
are nearly satisfied; adding the declared gap-rate rows explains the
dominant incompatible energy in the sampled states. Original recovered
whole-assembly relative kinetic energy (CONCORDANTIA) 1782.497376 uJ:
the projection here removes 1084.955067 uJ, not every relative mode.
This is not a claim that the remaining modes are safe over time.

Maximum observed absolute energy closure residual across the four states
1.31e-18 J, maximum normalized row residual 1.87e-15 in sqrt(J) units
(with the conventional kinetic factor of 1/2 outside the norm).
Native patch gap rates match the projection's input rates within 1e-10 m/s.
Original recovered state ideal corrective linear impulse on A:
[.02202146245,-.01453366068,~0] Ns, on B:
[.02096701505,-.01454424609,~0] Ns, on right:
[-.04298847750,.02907790677,~0] Ns. These are simultaneous hypothetical
pair-reaction impulses, not directly available external wrenches or
a lower bound on the actual actuator effort.

## OPT-EXP-17 — original RSL amplitude search (all five)

Hypothesis: varying force magnitude or sign across phases may improve
the best ANTICIPATIO trajectory. Same original recovered state. Four
8 ms phases, each 16 native commands of dt=.5 ms, two substeps, 48
iterations, skin .001 m. Direction angle -.55 rad, Z torques
[-.1,-.1,-.075,+.275] Nm. Start with force magnitude 9.999999999 N
in all phases. For k=0..3, test replacing the best amplitude at
coordinate k by 5,0,-5,-9.999999999 N, retaining strict improvement
in minimum sampled max gap. Negative values reverse the direction.
Each independent trial starts from the same unmodified recovered state.
Observe all 64 steps, or stop if original gap criterion and positive
bounded debit met. 17 trajectories (one repeated reference plus 16
alternatives). All remain within the original force/torque and work
limits; stock ledger and unchanged initial snapshot checked.

Reference: minimum gap .511351144057 mm at command 64, work debit
6172 uJ, four broken patches. Four first-phase variations reach minimum
gaps .534229396, .534359856, .534479807 and .534590565 mm (all at step 1).
Other 12 variants have minimum .534076542 mm at step 1. No improvement.
Original target .485316468 mm. Restricted search, no proof of
infeasibility. No RSL success, and no repair or stability witness.
Exploratory local test passed (it checks accounting, not success),
wall 33.06 s; do not promote it to a production success test.

## Qualification

Node 22.16.0:
    node --test tests/compatible-motion.test.js tests/collective-motion.test.js tests/rigid-contact.test.js tests/convex-contact.test.js tests/articulated-world.test.js tests/vendor-plugin.test.js
33 passed, 0 failed, 0 skipped. Seven new unit tests: analytical two-mass
projection; redundant rows/order; fixed support and empty rows;
native ball/hinge/slider free modes; convex inertia, reciprocal impulse
and idempotence; invalid/bounded requests; 128 seeded independent
two-sphere directional effective-mass oracle comparisons.
CONCORDANTIA module, numeric kernel and plugin base hashes checked.
COMPATIBILITAS-01 passed locally (1/1, 5.38 s wall), complete original
archive + ECONOMIA patch + matching CONCORDANTIA sources and extracted
verbatim RSL fixture; exact new test body appended to remote test file.
The complete remote test file and native suite were not rerun this turn.
Version check and diff whitespace check pass. No vendor integration.

## Register / decision

OPT-01/02/03: bounded ideal bilateral rank, compatible velocity projection
and energy decomposition implemented and qualified on targeted cases.
OPT-04/05: compatible free modes and selected cohesive gap-rate diagnosis;
future destructive modes require constitutive and temporal analysis.
OPT-06/07: ideal minimum mass-metric impulse and conservation of compatible
velocity calculated, not applied as a physical correction.
OPT-08: constrained actuator synthesis remains open; 17 restricted native
trajectories tested without improvement. OPT-09: targeted rigid and
articulated tests pass; general active-set regimes and geometry/material
trajectory qualification remain open. OPT-10: RSL unresolved.

Next: identify achievable finite-duration wrench-to-mode response using
existing native observations and budgets. Construct feasible control
sequences with terminal gap-rate, damage and hold conditions; verify
native replay and reject infeasible commands without imposing impulses.
Keep geometric closure, preservation and sustained stability distinct.
