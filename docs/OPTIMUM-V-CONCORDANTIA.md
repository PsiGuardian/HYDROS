# OPTIMUM V — CONCORDANTIA / FUNDAMENTA

Base: 708f00eb366c23d246dcca91acb01a474e9eebd1 (STABILIS).
ANGLE — ENERGIE — SYMETRIE — PERTE — TEMPS.
Research candidate, no change to physical transitions or RSL-04/05 acceptance.

## OPT-EXP-13 — mass-metric decomposition (ANGLE, ENERGIE, SYMETRIE)

The public native-source query observeCollectiveRigidMotion(bodies) in
rigid-contact.js reuses mixedRigidInertia and solveSmallLinear from
numeric-kernel.js. One to 128 mobile bodies with unique IDs, existing
validated shapes and state format. Fixed bodies are refused; mobile bodies
can be constrained, but this query does not solve their constraints.
No state changes, no persistent cache, no time advancement. Available
through index.js existing exports; referenced in plugin.js as a research
query, not part of the qualified selective vendor ABI.

For M=sum m_i, C=sum m_i*x_i/M, V=sum m_i*v_i/M, r_i=x_i-C,
and world inertia I_i at each body's centre, define:
J=sum [I_i+m_i*(|r_i|^2 Id-r_i*r_i^T)],
L=sum [l_i+r_i cross m_i*(v_i-V)], Omega=J^-1 L.
The collective velocity is V+Omega cross r_i, collective angular velocity
Omega. Residuals are dv_i=v_i-V-Omega cross r_i and dw_i=omega_i-Omega.
In real arithmetic with positive definite inertias this is the unique
mass-metric least-squares rigid velocity projection. The residual total
linear momentum and residual angular momentum about C vanish.
K_total = .5*M*|V|^2 + .5*L dot Omega +
sum [.5*m_i*|dv_i|^2+.5*dw_i^T I_i dw_i].
Implementation evaluates residual energy directly, not by subtracting
large energies; reports floating energy and momentum closure errors.
Uses bounded native inertia and a 3x3 solve; refuses ill-conditioned
pivot or nonfinite result. No certified interval arithmetic or universal
floating error bound. Complexity linear in the number of bodies apart
from bounded convex geometry validation. No performance benchmark.

At a material point of body i, residual velocity is dv_i+dw_i cross
(p-x_i). Subtracting the collective contribution removes Omega cross
(pB-pA) from the relative anchor velocity. This term is orthogonal to
the gap vector and does not change its instantaneous scalar gap rate.
Relative kinetic energy is a useful diagnostic, not a proof of
constraint compatibility, stress, future gap evolution or safety.
Collective rotation can itself load an assembly through inertia; actual
cohesion, contact and external reactions remain native authorities.

## OPT-EXP-14 — compare STABILIS trajectories (all five)

Repeat the previous 12.5 ms loading prefix, 32 ms constant or two-phase
control and up to 128 ms unforced hold. Same native force, torque,
substeps and material law as STABILIS. The constant path breaks at hold
step 20, the two-phase path completes 256 hold steps with four intact
patches. Values in microjoules, rounded:

| State | Collective translation | Collective rotation | Relative | Total |
|---|---:|---:|---:|---:|
| Initial preventive state | 13.020833 | 2421.262996 | 554.060639 | 2988.344469 |
| Original RSL recovered state | 44.083333 | 8174.466122 | 1782.497376 | 10001.046832 |
| Constant at release | 8013.020833 | 107.018503 | 359.382556 | 8479.421892 |
| Two-phase at release | 413.020833 | 1552.535996 | .007173410 | 1965.564003 |
| Two-phase after 128 ms hold | 413.020833 | 1551.376307 | .845823159 | 1965.242963 |

The constant correction has a lower total COM-frame kinetic energy but
about 50,100 times greater relative kinetic energy at release. The
two-phase path preserves much of its collective rotation; relative
energy can subsequently increase without additional damage during the
observed hold. This supports a selective objective, not a universal
energy threshold, guaranteed permanent stability or recovery of work.

## Qualification

Node 22.16.0:
- node --test tests/collective-motion.test.js tests/rigid-contact.test.js
  tests/convex-contact.test.js tests/vendor-plugin.test.js:
  20 passed, 0 failed, 0 skipped. Five new unit tests: exact rigid motion
  across unequal masses and shapes, counter-rotation and separation,
  Galilean invariance and detached reports, single body and invalid
  admissions, convex full tensor and spatial rotation covariance.
- CONCORDANTIA-01 native experiment: 1 passed in 14.66 s, same original
  RSL fixture extracted in a temporary local test with the exact body
  of the published experiment. Tests energy/momentum closure to
  absolute 1e-12 on measured states, exact constituent ledgers and
  reproduction of both hold outcomes. The full remote physical-world
  file and full suite were not rerun. No new RSL repair search this turn.

## Register / decision

OPT-01/02/03: collective and relative velocity/energy decomposition
implemented and locally qualified; general constrained response and
braking bounds still open. OPT-04/05/06/07: diagnostic distinction
supported by native observations; compatibility and selective control
not yet implemented. OPT-08/09: prior two-phase witness reproduced,
automatic terminal-condition synthesis and broader material/geometry
trajectory qualification remain open. OPT-10: historical RSL unresolved.

Next: construct the existing contact Jacobian's admissible velocity
subspace and mass-metric decomposition of constraint-relative modes,
distinguish collective inertial loads from actual strain rates, then
identify commands that control those modes with native verification.
Do not hardcode the two-phase witness, force all bodies into a rigid
motion, or conflate finite survival with repair.
