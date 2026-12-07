# OPTIMUM II — RELATIO / FUNDAMENTA

Base: ECONOMIA executable tree at 206a9bc29d53d740dd5837226adb4326d95804f4;
research branch head dec25119909b794f2343c582ab79dd30e371bf90.
See OPTIMUM-FUNDAMENTA.md for initial state and constraints. No production
solver change, no release promotion and no Origins vendor change.

## OPT-EXP-04 — native local response (ANGLE, ENERGIE, SYMETRIE, TEMPS)

Reuse the existing IDENTITAS/PRAEVISIO counterfactual method, native
cohesive observations and physical-world step; no separate physical solver.
Existing numeric-kernel directional Jacobian maps generalized velocity to
instantaneous gap rate. For g=|pB-pA|>0, n=(pB-pA)/g and v=vB-vA,
g'=n.v and g''=n.a+(v.v-(n.v)^2)/g. The second term is geometric and
cannot generally be discarded. Grip/contact responses and cohesion must
also be accounted for. The following finite-step empirical matrix is
not a proved instantaneous constrained mass inverse.

Same recovered RSL-04/05 state, native dt=0.0005 s, substeps=2,
iterations=48, skin=0.001 m. Six wrench components Fx,Fy,Fz,Tx,Ty,Tz,
normalization caps 10 N and 2 N m; symmetric probes at 0.1%, 1%, 10%,
100% of each cap. One zero-wrench baseline, 48 signed axis probes.
For each output component y (four gap rates and twelve relative velocity
components), store R=(y(+delta)-y(-delta))/(2*delta*dt), and both one-sided
slopes. Every trial is detached and original state is unchanged.

Gap-rate rows at 0.1%, rounded (columns per N or N m respectively):

| Patch | Fx | Fy | Fz | Tx | Ty | Tz |
|---|---:|---:|---:|---:|---:|---:|
|0|-.18394|.22492|.06414|1.26812|1.28173|1.87391|
|1|-.22560|.20402|0|0|0|1.97591|
|2|-.18394|.22492|-.06414|-1.26812|-1.28173|1.87391|
|3|-.15473|.24140|0|0|0|1.81087|

Rows 0 and 2 have an approximate mirror relationship in this state only.
Worst patch 1 Z-torque central slope: 1.97591, 1.88134, 1.78699, 1.77721
across the four amplitudes. Even the observed contact count/grip/broken
signature does not uniquely characterize the response. At full amplitude,
some probes change contact count. No globally constant Jacobian or
certified force requirement can be inferred.

Five independent combined-wrench validations of the 0.1% matrix, using
baseline+dt*R*u. Maximum absolute error over four gap rates, mm/s:
0.00000000196, 0.00553529, 0.02702132, 0.00000685, 0.00342646.
These are local observations, not a uniform error bound or multi-step proof.

## OPT-EXP-05 — bounded trajectories (all five)

70 completed exploratory trajectories (64 commands each; some repeats)
using in-plane constant force direction and constant, two-phase or
four-phase Z torque; six additional damage-observation trajectories.
Limits unchanged: 10 N, 2 N m, 1,000,000 uJ, 32 ms, 64 commands.
No trajectory found satisfying original position goal 0.485316467612 mm.
Search is restricted, not exhaustive; no infeasibility certificate.
Best observed final gap 0.512358440552 mm with force magnitude
9.999999999 N at angle -0.55 rad, four equal 8 ms phases with torque
Z [-0.1,-0.1,0,+0.1] N m. Debited work 6116 uJ, peak gap
0.875968977942 mm, final patch 1 rate -39.2972445308 mm/s. Four grips
remain active, all four cohesive patches broken. Original controller
0.961227693434 mm. Best result reduces the latter gap by about 46.7%,
but misses the goal by about 5.57% and is not repair or sustained stability.

## OPT-EXP-06 — spontaneous damage (PERTE, ENERGIE, SYMETRIE, TEMPS)

Hypothesis: residual rupture is driven by the initial dynamic state, not
necessarily by the correction commands. Zero-wrench detached trajectory:

| Time ms | Broken patch count |
|---:|---:|
|0|1|
|0.5|1|
|1|3|
|1.5|3|
|2|4|

At 0.5 ms patches 0 and 2 have damage 0.9645388771, patch 3
0.8833916785. At 1 ms patches 0 and 2 are broken; patch 3 damage
0.9342133444. At 1.5 ms patch 3 damage 0.9850680778, then fails by 2 ms.
Native fracture-loss ledger over zero-wrench run: 19.5443820297 uJ;
zero debited work. At 32 ms max gap 2.043607402594 mm. The best controlled
trajectory has the same observed broken counts at the first four commands
and fracture loss 19.5270989186 uJ. Thus geometric optimization alone
can conceal loss of remaining cohesion. These observations concern the
synthetic constitutive model, not an experimentally calibrated material.
No conclusion that all admissible commands necessarily cause rupture.

## Qualification and decision

Shared rslRecoveryFixture extracted verbatim from original RSL setup;
all its assertions and original RSL acceptance conditions preserved.
Two native diagnostic tests pass (RELATIO-01 and RELATIO-02), Node 22.16.0:

    node --test --test-name-pattern=RELATIO tests/physical-world.test.js

Checks: 49 baseline/axis probes, five held-out combined commands, two
64-command trajectories, native stock audits, immutable initial state,
force/torque/work bounds and checkpoint replay. Initial test attempt
observing a fully broken link was correctly refused by the native port;
observation request is now omitted once the link is broken. The original
RSL-04/05 separately still fails with native command limit. No full suite
rerun and no new solver qualification; tests are research witnesses.

OPT-01/02/04: local response measured; OPT-03: constraint sensitivity
observed, exact constrained inertia unresolved. OPT-05: bounded trial
commands validated, reachable set not characterized. OPT-06: one-step
prediction validated on held-out examples; long horizon requires refreshed
responses. OPT-07: debit measured but work minimization not solved.
OPT-08/09: no admissible success trajectory. Next: determine damage-aware
reachability, distinguish original geometric acceptance from preservation
of remaining cohesion, separate instantaneous and sustained alignment,
identify native constraint reactions and limits before changing controller.
