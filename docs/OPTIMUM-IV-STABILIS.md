# OPTIMUM IV — STABILIS / FUNDAMENTA

Base: f42926bb5d26fa5c2a7512c8598f8849c1acba5a (ANTICIPATIO).
ANGLE — ENERGIE — SYMETRIE — PERTE — TEMPS.
Research witnesses only. No new solver, change to RSL-04/05, constitutive
law, release metadata or Origins vendor.

## OPT-EXP-11 — terminal braking (all five)

Reuse the existing RSL fixture, observeCohesiveAlignment,
observeCohesiveDamage, mixedRigidInertia, and native world transactions.
The existing reconstruction-stability witness requires a damaged
interface; do not broaden that contract for preventive trials.
Start at sample 50 of original loading (12.5 ms, dt=.25 ms).
Initial max gap 145.771205 um, max relative anchor speed 26.564753 mm/s,
max damage .1144280134, four intact patches, area .005 m² and four
active grips. Each corrective command uses dt=.5 ms, two substeps,
48 iterations, skin=.001 m, max 10 N/2 Nm, 1 J budget, 64 commands.
Then remove external wrench for 64 samples (32 ms), stopping at rupture.

Nine candidates: first force P=(8,-6,0) N, reverse R=(-4,3,0) N.
Each two-phase candidate uses 16 ms per phase. Tuple is (F1,Tz1;F2,Tz2).

| Candidate | First rupture after release ms | Terminal max gap um | Terminal max speed mm/s | Debit uJ |
|---|---:|---:|---:|---:|
| P,0;P,0 | 10 | 252.850930 | 27.482366 | 8124 |
| P,0;-P,0 | 19.5 | 141.764357 | 22.094610 | 2220 |
| P,0;0,0 | 11 | 296.422395 | 21.056441 | 1311 |
| P,-.1;0,+.1 | 7 | 377.825073 | 19.465869 | 1593 |
| P,-.1;R,+.1 | none in 32 | 215.905996 | 2.638790 | 1478 |
| P,0;P/2,0 | 23 | 182.643209 | 17.870207 | 4048 |
| P,0;R,0 | none in 32 | 138.819559 | .131170 | 1311 |
| P,0;0,-.1 | 6 | 343.357669 | 27.227589 | 1311 |
| P,-.1;P,+.1 | rupture during control | 511.792266 | 55.271390 | 7415 |

Extend both successful paths to 256 zero-wrench steps (128 ms).
Both preserve all four patches and four grips with no increased maximum
damage. Both checkpoint replays succeeded. No continuous-time or
infinite-horizon guarantee; constraints and cohesive interactions remain
active during the unforced hold. This replaces the original loading,
not a demonstration of carrying out its task safely.

| Quantity | Force only | Force and couple |
|---|---:|---:|
| Maximum gap during control um | 252.016763 | 248.818414 |
| Max damage after control and hold | .380041907 | .372256275 |
| Maximum gap during hold including release um | 138.819559 | 215.905996 |
| Gap at end of 128 ms hold um | 82.696072 | 122.941735 |
| Relative anchor speed at end mm/s | 1.588161 | 1.986245 |
| Work debit uJ | 1311 | 1478 |

Force-only path reduces terminal relative speed by 99.52% and debit by
83.86% vs constant correction. Its net commanded linear impulse during
correction is (0.064,-0.048,0) N s. This is not a zero-momentum state.
COM-frame kinetic energy (translation relative to COM plus each body's
rotational kinetic energy) is 2.975324 mJ before control, 1.552543 mJ
at release and 1.552222 mJ after hold. This quantity includes collective
rotation; do not call it purely internal deformation energy. The constant
force alternative has lower COM-frame kinetic energy at release
(.466401 mJ) but much greater relative anchor speed. Scalar kinetic
energy minimization alone is thus not a sufficient stability criterion.

STABILIS-01 native energy ledger for the force-only 32 ms control +
128 ms hold, in uJ: energy change -1036.230405; external change
-979.702815; fracture loss 8.827894; impulse change -47.078042;
split residual -.621654; projection/free drift zero. Native work debit
1311 uJ is nonnegative, not the signed mechanical energy change.
The fracture loss includes damage without complete patch rupture.
No claim of energy recovery into the actuator budget.

## OPT-EXP-12 — original recovered state (all five)

Nine trajectories from original recovered.state, same 32 ms and force/
torque/work caps. Use four equal Z torque phases [-.1,-.1,-.075,+.275]
Nm, force magnitude 9.999999999 N, two 16 ms directions (radians):
(-.55,-.55),(-.55,-.3),(-.55,-.8),(-.3,-.55),(-.8,-.55),
(-.3,-.8),(-.8,-.3),(-.55,0),(-.55,-1.1).
No improvement over ANTICIPATIO's .511351144 mm; target .485316468 mm.
All end with four broken patches. No original RSL success or proof of
infeasibility.

## Qualification / decision

New STABILIS-01 passed on Node 22.16.0 (1/1, 36.904 s wall).
Local complete archive plus ECONOMIA cumulative patch, original RSL
fixture extracted into a temporary test with the exact published new
test body. Full remote test file and native suite not rerun this turn.
Test checks bounded commands and debit, 64 control steps, 256 hold
steps, unchanged maximum damage and active area, all four grips,
material ledger, detached initial state and checkpoint replay.
Reproduce on candidate:
    node --test --test-name-pattern=STABILIS-01 tests/physical-world.test.js

OPT-04/05/06/08/09: finite preventive witness and terminal velocity
comparison. OPT-07: debit and native signed energy ledger measured;
no recovery mechanism. OPT-01/02/03: general constrained response,
directional rupture and braking bounds remain open. OPT-10: unresolved.
Next: identify finite-horizon terminal constraints and qualified local
response, rather than hardcode the measured two-phase sequence as a
general controller. Validate across geometry, initial state and
material variants; distinguish prevention, repair and stability.
