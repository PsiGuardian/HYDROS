# POTENTIA v1 — GENERALIZATIO IV · candidate 1.5.17

Base DYNAMICA 1.5.16. Framework sources only. No Origins vendor changes.

## Public contract

`contact.projectCompositeActuation(handle, options)` reuses the admitted
composite response handle (`buildCompositeContactResponse`, 1–32 generalized
degrees of freedom and 1–32 contact frames) and the existing shared
`solveSmallLinearMany` / `solveSmallLinear`. It is a read-only candidate query.

- Required: `generalizedVelocity`, `biasGeneralizedForce`, `targetVelocity`
  (one per generalized coordinate), `generalizedForceColumns` (1–6 columns,
  one generalized-force vector per actuator unit), `actionLower`,
  `actionUpper`, `commandWeights` (strictly positive) and `velocityWeights`
  (nonnegative), `horizonS` in [1e-6,32], and one `minNormalVelocityMps` per
  admitted contact. Caller owns the physical unit conversion of generalized
  coordinates, force columns, constraints and objective weights. No default
  forces, mass, inertia or material values.
- Optional: up to eight `velocityConstraints` of the form `{row,min,max}`
  on terminal generalized speed, `speedToleranceMps`, `actionTolerance`
  in [1e-12,1e-6], `maxActiveSets` (1–65536, default 4096), and
  `maxPositiveActuatorWorkJ` (optional explicit budget). 
- Frozen model: `a=M^-1(Bu+f)`, `vT=v0+T*a`, `dq=T*(v0+vT)/2`.
  Convex objective is one-half weighted squared terminal-speed error plus
  one-half weighted squared command amplitude, **not physical work**.
  The admitted mass and contact Jacobian are fixed. Contact rows constrain
  terminal normal speed, not geometric separation or contact complementarity
  during an evolving trajectory; no new reaction force is fabricated.
- Small KKT enumeration of linearly independent active constraint subsets:
  inequalities are normalized for the numerical linear solve; original
  inequalities and scaled stationarity/dual residuals are checked. Singular
  subsets are skipped, budgets explicit. Failure or timeout does NOT prove
  physical infeasibility. No formal interval certificate. Returned commands
  are clamped to literal box bounds then independently rechecked; the
  KKT residual is for the pre-clamp candidate.
- Returned candidate includes action values, acceleration directions, terminal
  speed, displacement, normal speed before/after, endpoint constraints,
  numerical work closure and active-set diagnostics. `normalFloorThroughoutFrozenModel`
  checks only the linear normal-speed interpolation with frozen J, not real
  geometry or collision. Optional positive actuator work budget is a
  **post-filter**, not an optimization constraint. Positive work is
  integrated per actuator over the affine power curve, without cancelling
  negative power or other actuators. Net work and bias work are separately
  reported, and checked against kinetic change. No inference of heat, fuel
  demand or dissipation from the numerical residual. A balancing force at
  rest is only an equilibrium candidate for the frozen system, not a proof
  of stability or a durable world hold.
- No world state, physical clock, inventory, topology or external
  revision is changed. Caller must revalidate all assumptions and use the
  authoritative native transition.

## Existing impact solver upgraded (PTE-06)

`contact.solveCompositeNormalImpact` now uses the same bounded KKT search
on the positive-semidefinite Delassus normal block with each impulse bounded
in [0, cap]. It preserves the frictionless plastic instantaneous model and
8-contact limit. The earlier unconstrained-active-subset implementation is
removed, not used as a fallback. The output retains `activeContactIndices`
and `work.activeSets`; the latter now counts KKT subsets and adds
`singularSets`. Default budget 65536. The candidate must satisfy original
normal complementarity, literal impulse caps, non-closing velocities,
non-increase of kinetic energy and impulse-work closure. An optimum of the
box problem that violates complementarity is explicitly refused. Refusal
reasons change to `search-budget-exhausted`,
`no-numerically-admitted-kkt-candidate` or
`candidate-fails-impact-complementarity-or-energy`. Consumers must not infer
global infeasibility from any refusal.

The former negative test for two redundant contacts with 0.5 N·s cap each
is replaced by an analytic acceptance test: 1 kg, incident 1 m/s, impulse
sum 1 N·s, 0.5 N·s each, final velocity zero, loss 0.5 J. Two 0.49 N·s
caps remain refused. The existing public capability and plugin loader are
preserved; only the solver implementation is replaced.

## FUNDAMENTA

ANGLE: action directions, contact normals, allowed generalized speeds.
ÉNERGIE: kinetic energy, actuator and external work; no fictitious ledger.
SYMÉTRIE: symmetric mass and Delassus matrices, redundant constraints.
PERTE: kinetic loss, numerical residuals and computational cost distinguished.
TEMPS: explicit horizon, no hidden loop or native state advancement.

## Qualification

74/74 targeted HYDROS tests (9 new), including the original contact,
continuous-collision, equilibrium, persistent-contact, OPTIMUM and isolated
selective plugin tests. The DYNAMICA redundant-contact test now verifies
the analytic improved result and an insufficient-cap refusal. Independent
analytic scalar oracle: 256 inputs; 2D clipped-polygon edge oracle: 128
inputs, 116 feasible and 12 refused. 5 repetitions of 1000 operations in the
local microbenchmark; no claim of general real-time performance.

PTE-16: original RSL-04/05 test rerun unmodified; still fails after 64
commands, 1657 µJ, identical trajectory. A detached native diagnostic uses
the original test fixture and `cinematicaPhysicalWorldPort.step` from the
same recovered state. Thirteen constant commands (zero, each of six
individual axes at positive and negative cap) were examined at 1,4,8,16,32
commands. The 64-command sweep was interrupted by a 30-second execution
limit and is not included in the comparison. The initial maximum gap is
0.510859 mm, maximum gap rate 47.15 mm/s at the most distant anchor. Best
after one command: 0.532964 mm. After four commands (2 ms) all four cohesive
patches have ruptured in every sampled trajectory (one broken initially).
The set of sampled commands is not exhaustive and proves neither
unreachability nor a continuous-time safety limit. No alteration of material
strength, force/torque caps, work, duration or acceptance target. No
candidate promoted into the native controller.

PTE-01,08,11–17 remain open/partial; see delivery report. No native
exhaustive campaign or Origins runtime integration in this lot.
