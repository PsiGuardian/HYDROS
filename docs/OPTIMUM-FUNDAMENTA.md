# OPTIMUM — FUNDAMENTA / RSL-04/05 initial investigation

Base executable tree: ECONOMIA 206a9bc29d53d740dd5837226adb4326d95804f4.
FUNDAMENTA: ANGLE, ÉNERGIE, SYMÉTRIE, PERTE, TEMPS.
No solver modification or qualification claim. All experiments use detached
copies of the native recovered state; the original regression test is unchanged.

## OPT-EXP-01 — geometry and cause of opening (ANGLE, ÉNERGIE, TEMPS)

Objective: separate centre translation and anchor rotation. Hypothesis:
rotation dominates the worst gap rate. Reproduce the setup of RSL-04/05 in
tests/physical-world.test.js through recovered.state, then read
fabrica.observeCohesiveAlignment and mechanics.bodies before prepareMotus.
Each of the three homogeneous 0.1 m cubes a, b and right has mass 2 kg
and principal inertia 0.003333333333 kg m². Four active grips connect a
(the actuator) to b; b-right has a partially ruptured cohesive interface.
At patch 1 (broken), points A/B in metres:
[0.04998678715,0.02391450478,0], [0.05027998402,0.02349615927,0].
Gap 0.510859440 mm; normal misalignment 0.003960946 rad.
Projected relative centre translation -15.097614 mm/s; projected rotation
+62.245476 mm/s; sum +47.147861 mm/s. Angular speeds about world z:
a,b 0.874039028 rad/s; right 0.525300100 rad/s.
Translational/rotational kinetic energies in mJ:
a 4.728610/1.273240; b 0.480400/1.273240; right 1.785656/0.459900.
Residual cohesive stored energy 0.017154526 mJ. Zero gravity fixture,
not a complete thermodynamic ledger. Opening is kinematically explained;
the relative contributions of past loading, grip reactions and cohesive
forces to its creation still require a dynamic ledger.

Free two-body normal effective mass at patch 1: 0.470927 kg, from
1/(1/m_b+1/m_right+(r_b×n)^T I_b^-1(r_b×n)+
(r_right×n)^T I_right^-1(r_right×n)). This excludes the four grip constraints,
the actuator and residual contacts; it is not the true controlled mass.

## OPT-EXP-02 — single command probes (ANGLE, ÉNERGIE, SYMÉTRIE, TEMPS)

Hypothesis: a locally favourable wrench can be identified from the native
response, not only from a proportional error. From the same recovered.state,
execute one detached v.step with kind advance, duration .0005 s,
substeps 2, iterations 48, skin .001 m, actor agent, zero wrench or one
signed axis at 10 N or 2 Nm. Observe all gaps afterwards.
Table: maximum gap in mm, rate of patch 1 in mm/s.

| Command | Gap | Rate |
|---|---:|---:|
| zero | .534324436 | 47.136562 |
| Fx -10 | .534467778 | 48.264589 |
| Fx +10 | .534182868 | 46.023004 |
| Fy -10 | .533970081 | 46.116793 |
| Fy +10 | .534543106 | 48.156628 |
| Fz -10 | .534324447 | 47.136736 |
| Fz +10 | .534324447 | 47.136736 |
| Tx -2 | .532963717 | 47.136297 |
| Tx +2 | .532963717 | 47.136297 |
| Ty -2 | .534352103 | 47.491265 |
| Ty +2 | .534352103 | 47.491265 |
| Tz -2 | .534218275 | 45.557524 |
| Tz +2 | .533213008 | 49.111941 |

No isolated saturated command reverses the opening in one step. The
asymmetry and equal-response cases require care: finite perturbations
across a contact regime are not an infinitesimal Jacobian or a proof of
global reachability. Tz -2 improves terminal gap rate, but Tz +2 improves
the first-step gap; an instantaneous criterion is insufficient.

## OPT-EXP-03 — constant trajectories (all five)

Hypothesis: applying a fixed force toward the worst patch and/or fixed
torque could reach the original goal. Use dynamic.diagnose on the original
plan, replacing only the move primitive node with a native advance node
and fixed wrench. Omit optional observeInterfaceLinks from command:
an initial attempt with that explicit observation was refused by EXSECUTIO
before execution; correction does not change mechanical parameters.
Maintain 64 commands, 129 transitions, .032 s, .0005 s per command,
2 substeps, 48 iterations, 10 N, 2 Nm and 1,000,000 uJ budget. Original
goal unchanged: gap <= .485316468 mm, speed <=100 m/s, angular momentum
<=1e9 kg m²/s, contact count >=0, depth <=.1 m.
F = 9.999999999 N times unit vector from patch 1 A to B (approximately
[5.7392866,-8.1890530,0] N).

| Wrench | End gap mm | Work uJ |
|---|---:|---:|
| F, zero torque | .666672190 | 7276 |
| F, Tz -2 | 5.613111527 | 116847 |
| F, Tz +2 | 2.496620853 | 112486 |
| Fy -10, Tz -2 | 5.580527500 | 91104 |
| Fx +10, Tz -2 | 5.229679629 | 137172 |
| zero force, Tz -2 | 5.098397825 | 76226 |

All six returned command-limit, all best observed gaps exceed the goal.
Original PD controller ends at .961227693 mm, work 1657 uJ.
No fixed tested policy succeeds. Do not equate this with infeasibility.
The tested policies have not exhausted admissible time-varying commands.

## Decision / remaining questions

Existing assets: cohaerentia.observeCohesiveAlignment (world anchors and
velocities), rigid-contact.mixedRigidInertia (native inertia),
compositio primitive and native bounded interpreter, EXSECUTIO budget
and acceptance checks, reconstruction-stability contact/hold witnesses.
Reuse these rather than create a second mechanics engine.

The 32 ms constant acceleration scalar illustration needs -2.99663 m/s²
to hit the position alone, and ends with a negative signed rate. It does
not include transverse velocity, direction change, grip reactions or
nonlinear contact. It is not a force requirement of the native system.

Next: assemble or identify the constrained response of the full three-body
system; verify action-to-anchor acceleration against native small
perturbations; solve finite-horizon admissible wrench sequences, with
native replay and budget checks; distinguish goal attainment from sustained
stability; give a witness of feasibility or a rigorous lower bound before
declaring infeasibility. No relaxation of RSL-04/05, no stable release.
