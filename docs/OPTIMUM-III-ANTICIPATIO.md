# OPTIMUM III — ANTICIPATIO / FUNDAMENTA

Base candidate: b4fde417e663efc82e80f510e9ac862db7b79c60 (RELATIO).
ANGLE — ENERGIE — SYMETRIE — PERTE — TEMPS.
Research only: existing native solver, material law, commands and RSL-04/05
acceptance unchanged. Prevention is a distinct scenario, not a repair witness.

## OPT-EXP-08 — loading chronology (ANGLE, PERTE, TEMPS)

Reproduce the existing rslRecoveryFixture and replay its loading from w
with F=[-1,0,0] N, T=[0,0,1] Nm, dt=0.25 ms, one substep, 48 iterations,
skin 0.001 m. First damage at sample 42 (10.5 ms, gap 100.564 um,
D=0.00141094); first rupture at sample 92 (23 ms, gap 510.859 um).
Native material in this fixture has equal tangential stiffness/strength ratios;
its utilization is rho=|d|/0.0005. Onset 0.1 mm, rupture 0.5 mm.

General mixed-mode instantaneous utilization has quadratic form
rho^2=d^T Q d with Q=(kn/Fbreak)^2 [nn^T +
(tangentialStiffnessRatio/tangentialStrengthRatio)^2 (I-nn^T)].
For fixed n, material parameters and relative velocity v, the first forward
intersection with rho=1 is the positive root of (d+tv)^T Q(d+tv)=1.
This predicts frozen kinematics only: moving normal, acceleration, contact,
fatigue and previous damage require the native constitutive evolution. It is
not a general certified lower bound or an alternative physical law.

For the equal-ratio fixture the 4 per-anchor ray predictions of the earliest
threshold crossing are compared with the first sampled rupture at 23 ms:

| Observation time ms | Predicted remaining ms | Observed remaining ms (sampled) |
|---:|---:|---:|
|10|19.027359|13|
|15|9.131372|8|
|20|2.818145|3|
|22.75|0.008516|0.25|

The first two predictions are late; the last estimate is below the sampling
interval. Constant velocity is not a safe warning bound. Actual crossing time
within the last 0.25 ms is not resolved.

## OPT-EXP-09 — preventive interventions (all five)

At selected loading samples switch to a constant wrench for at most 64
commands, each 0.5 ms, two substeps, 48 iterations, skin 0.001 m, same
10 N / 2 Nm / 1 J budgets as the original correction. Stop on first additional
rupture or at 32 ms. No mutation of the loading states. Finite exploration:
- 72 late trials: indices 81..92 (20.25..23 ms), six commands: zero,
  Tz=-1, Tz=-0.1, Fy=-10, F=(8,-6,0), F=(8,-6,0) with Tz=-0.1.
  All fail to preserve remaining patches.
- 36 earlier trials: indices 0,20,40,50,60,65,70,75,80; zero, Tz=-0.1,
  F=(8,-6,0) with and without Tz=-0.1. Ten survive 32 ms.
- 15 refinement trials: indices 40,50,60,65,70..80; F=(8,-6,0), T=0.
  All five survivors are additionally followed with zero wrench for up to
  32 ms. Each suffers rupture after release.
- 10 zero-wrench trials at indices 4,8,...,40. The 1 ms switch shows
  no damage at 32 ms, 8 ms switch survives with D=0.960242, 9 ms switch
  fails after 27 ms. This is stopping the original load, not completing it.

| Switch ms | F=(8,-6,0) survival | Damage at correction end | First new rupture after release ms |
|---:|---|---:|---:|
|10|32 ms|0.554517|7|
|12.5|32 ms|0.382127|10|
|15|32 ms|0.953353|0.5|
|16.25|32 ms|0.811542|2|
|17.5|32 ms|0.987099|4|
|17.75|fails after 9.5 ms|1|not tested|

Latest sampled success for this fixed policy: 17.5 ms. This is not a global
latest intervention instant, a monotonic reachability proof, or a stable
assembly. At 17.5 ms switch, correction debit 8087 uJ, final gap 281.332 um;
all four patches survive correction, then all four rupture by 4 ms of zero
wrench. Earlier switch at 1 ms to zero: final gap 51.970 um, no damage in the
32 ms observation. Not proof of infinite stability.

## OPT-EXP-10 — original recovered state (all five)

31 additional coordinate-search trajectories from original recovered.state,
force magnitude 9.999999999 N with constant planar direction a, four 8 ms
Z torque phases. Start [-0.55,-0.1,-0.1,0,+0.1]; iterate coordinates in order
(angle then four torques), negative then positive perturbation, step sizes
0.1, 0.05, 0.025; retain strict improvement in minimum sampled max gap.
64 commands max, stop on positional success with positive bounded debit.
Best observed minimum gap 0.511351144 mm at command 64, direction -0.55 rad,
Z torques [-0.1,-0.1,-0.075,+0.275] Nm, debit 6172 uJ. All four patches
broken, all grips active. Original target 0.485316468 mm missed by 5.36%.
No success, no global infeasibility certificate. A zero native debit in
other trials is not a zero mechanical work assertion. The exploration is
restricted to planar commands; no certified constrained acceleration or
braking distance is available yet.

## Qualification / decisions

One new ANTICIPATIO-01 native research test passed locally (Node 22.16.0,
33.34 s wall, no failures or skips), using the archive plus ECONOMIA
cumulative patch, the verbatim existing RSL fixture extracted in a temporary
test file, and the exact new test body. The full remote test file and full
suite were not rerun in this session. Native force/torque/work caps, material
ledger, checkpoint replay, unchanged initial states and the 17.5/17.75 ms
counterexample are checked. Published test reuses rslRecoveryFixture; run:

    node --test --test-name-pattern=ANTICIPATIO tests/physical-world.test.js

No solver or plugin change, no release promotion, no Origins update.
OPT-02: instantaneous directional threshold defined, qualified on special
fixture only. OPT-04/05/07: finite intervention comparison and prediction
counterexample. OPT-01/03/06: constrained acceleration, actual braking
and redistribution models remain open. OPT-08/09: no original success.
Next: identify multi-step constrained response and terminal velocity control;
seek a trajectory with a verified post-command hold, distinguish safety
margin from physical repair and keep original acceptance unchanged.
