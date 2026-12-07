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

## OPT-EXP-07 — early damage and adaptive response (all five)

Reprise of published RELATIO commit 03efec83cb328e125b8737911f7243311ea0ec13.
Hypothesis: early state-dependent native commands can delay the remaining
ruptures. Same original recovered state and native constraints; no change
to the controller, material law, or RSL-04/05 acceptance criteria.

The existing mixed cohesion law computes rho=hypot(kn*dn/Fbreak,
kt*norm(dt)/(Fbreak*tangentialStrengthRatio)). Here both tangential ratios
are 0.5, kn=875 N/m and Fbreak=0.4375 N, so for each unbroken patch
rho=gap/0.0005 m. The non-fatigue damage update is irreversible:
Dnew=max(Dold,clamp((rho-0.2)/0.8,0,1)). Rupture occurs at Dnew=1.
This scalar reduction is specific to the equal ratios in this fixture;
it is not a general mixed-mode constitutive law.

| Patch | Initial gap mm | Rate mm/s | Damage | Remaining margin um |
|---|---:|---:|---:|---:|
|0|0.464300945|43.268879|0.910752362|35.699055|
|1|0.510859440|47.147861|1|already broken|
|2|0.464300945|43.268879|0.910752362|35.699055|
|3|0.433134700|40.699685|0.832836749|66.865300|

At unchanged gap rate the margin is exhausted in 0.825 ms (0/2) or
1.643 ms (3). A scalar constant deceleration model needs strictly more
than v^2/(2*margin), about 26.222 m/s² (0/2) or 12.387 m/s² (3), to
stop before the threshold. In the initial small-perturbation matrix, the
maximum linearized corrective contribution under the separate Euclidean
force and torque caps is 10*norm(R_force)+2*norm(R_torque), about 8.176
and 6.489 m/s² respectively. This extrapolates a local finite-step model
well outside its measured small-signal region: it is not a rigorous bound
on native accelerations or a proof of infeasibility.

RELATIO-03: 27 constant commands, each executed for four 0.5 ms steps,
including zero, eight planar force directions of magnitude 9.999999999 N
with Z torque in {-2,0,+2} Nm, and the two isolated Z torques. Then evaluate
all 27 from the current selected state at each of four steps and choose
lexicographically by broken count, sum of damage, maximum gap, debited
work and candidate index. This is a one-step greedy native lookahead, not
an exhaustive four-step search or a globally optimal controller. Total
216 detached advance evaluations (108 constant, 108 adaptive).
All 27 trajectories and the adaptive path have broken counts [1,3,3,4].
Adaptive chooses essentially Fy=-10 N, Tz=+2 Nm at all four steps;
its final gap is 0.601430307 mm, work 4340 uJ. Best final gap among the
constant trials is 0.594399783 mm (force angle -pi/4, Tz=-2 Nm),
work debit zero; a zero debit is not zero physical work. Zero command
ends at 0.605042004 mm. No sampled state meets the original gap goal.
Damage-aware ranking and gap minimization select different commands.

| Time ms | Zero wrench broken | 27 fixed trials broken | Adaptive broken |
|---:|---:|---:|---:|
|0|1|1|1|
|0.5|1|1|1|
|1|3|3|3|
|1.5|3|3|3|
|2|4|4|4|

Qualification: Node 22.16.0, `node --test --test-name-pattern=RELATIO tests/physical-world.test.js`,
3 passed, 0 failed, 0 skipped, 26.486 s. The new test verifies native
force/torque/work budgets, exact constituent ledger, adaptive checkpoint
replay and immutable initial state. No complete suite rerun in this reprise.
The original RSL failure remains unresolved; no production code changed.

Decision: distinguish closure of a damaged interface, survival of its
remaining cohesion and sustained stability. Neither a positive reachability
witness nor an impossibility certificate has been obtained. Next investigate
an earlier observation/intervention point during loading, as a separate
preventive scenario, and establish a constrained acceleration bound or
multi-step search from the original recovered state. Do not weaken the
historical test, change its initial conditions, or conflate preventive
success with repair of its original failure.
