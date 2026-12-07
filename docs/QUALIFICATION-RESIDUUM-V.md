# RESIDUUM V / ADAPTATIO — candidate for HYDROS 1.5.15

Published base: `45b568b2adbff19830d96dd72e4dd1367691ea7e` (1.5.13).
Development base: the local GRADIENTIA 1.5.14 candidate patch, not a release.
The existing residual modules and plugin distribution remain the authorities.
No version bump, vendor changes, external dependencies or new solver.

## Contract

`exactResidualGradients:true` (with `residualTransport:true`) now defaults to
`adaptiveResidualArithmetic:true`. The explicit false setting keeps the
GRADIENTIA arithmetic for differential qualification. The standard and
rounded residual modes remain unchanged. No general Float64 population
storage replacement is claimed.

For equal-volume edges unequal nearest-even mass projections prove unequal
exact masses, by monotonicity of rounding. Equal projections are ambiguous:
check the exact integer gradient. Unequal-volume edges use the exact cross
product. Static coefficients are shared for identical represented endpoint
volumes and conductance, and the reduced ratio incorporating the represented
step duration is cached per coefficient identity for the most recent duration
only. The closure and stability bound remain those of GRADIENTIA.

`prepareResidualRatio(n,d)` reduces a positive integer ratio. The frozen
result must be passed to `applyResidualRatio(value,ratio)`, with nonnegative
integer `value`. This returns exact quotient and remainder relative to the
reduced denominator, plus `path`. Safe integer operands permit binary64
quotient evaluation with an independently checked integer product and
remainder; otherwise a power-of-two denominator permits exact shifts; other
cases use integer division. No tolerance-based physical shortcut. The
BigInt mass ledger remains authoritative. The counters `float64Quotients`,
`dyadicQuotients`, `integerQuotients` count evaluated nonzero gradients.

`residualCarry:true` additionally requires adaptive exact mode. A sparse
signed numerator per edge records unapplied requests in the fixed denominator
of the edge's GRADIENTIA ratio. The reduced per-duration remainder is scaled
back to that denominator. Base floored requests retain priority; eligible
whole-tick carry is allocated in deterministic edge order out of the donor's
remaining initial stock, never same-step incoming credits. Unfunded requests
are retained. The sign of a carry release must match the current gradient.
At exact equilibrium no transfer is requested; pending fractions are retained
but do not independently wake the edge. `setCell` explicitly invalidates
incident requests. `residualRequests()` returns detached records with BigInt
numerators and denominators in mass ticks, oriented a -> b; not extra mass.
The `carriedTicks` counter is BigInt and needs explicit conversion for JSON.
`subTickInterfaces` still counts zero *base* quotients, even if carry releases
an integer tick. `inexactQuotients` describes base request quantization.

For each edge, signed pending request equals accumulated ideal discrete
requests (evaluated at actual states) minus executed signed integer transfers,
since construction or last incident external replacement. Mass and represented
basis weights are conserved by the existing donor-first transaction. Pending
changes commit only after successful validation of all candidate transfers and
pressures, including steps with no mass transfer. Cache updates are derived,
not physical state. Persistent pending requests can exceed one tick if donor
funding is unavailable. This is not arbitrary-precision sub-tick mass storage.
Carry can cause microscopic oscillation, does not guarantee monotone density
relaxation or convergence, and changes trajectories. The previous cumulative
flooring error bound applies only without carry; no new uniform carry trajectory
bound is claimed. Existing pressure projection range, grouped conductance and
statistical approximation limitations remain. Carry is opt-in.

## Local qualification

Node 22.16.0. `node --test tests/*.test.js` in the reconstructed local subset:
33 passed, 0 failed, 0 skipped (10 new, 23 prior). This is not the full native
suite. The adaptive paths agree with integer reference for 12,000 generated
cases and safe-integer boundary cases, and all three paths are exercised.
1024 nonunit variable-duration steps compare per-cell weights after every step.
4096 and 16384 steps on eight volumes compare local/adaptive and full/reference
ordered weights every 64 steps and at the final state; initial basis totals
are preserved. Carry tests cover two half ticks, variable duration, reversal,
competing donors, invalid step atomicity, and independent signed rational
accounting over 512 steps. Whole-suite, Android and Origins qualification
remain open: Git clone cannot resolve github.com in this environment.

## Benchmark

`node examples/fluids-adaptatio-benchmark.js` and `... --irregular`.
128 volumes, 127 edges, 256 steps at .125 s; five independent processes per
mode and class count, alternating order. CPU median includes construction,
steps and snapshot. RSS is whole-process peak, not live object memory.
Each trial audits exact total mass and represented class totals. Adaptive and
reference final ordered per-cell class weights have equal SHA-256 digests.
Reference is the retained GRADIENTIA arithmetic path in this candidate.
Irregular case uses repeating volumes [1,3,7], conductance .3 and slope .4;
uniform case uses unit values. Measurements from this local environment:

| Geometry | Classes | Reference CPU ms | Adaptive CPU ms | Carry CPU ms | Reference / adaptive / carry RSS KiB |
|---|---:|---:|---:|---:|---|
| Uniform | 1 | 201.332 | 152.434 | 150.395 | 43940 / 44128 / 45120 |
| Uniform | 3 | 403.367 | 382.414 | 353.697 | 53916 / 52372 / 53568 |
| Irregular | 1 | 242.658 | 193.992 | 259.408 | 46008 / 45016 / 56600 |
| Irregular | 3 | 386.027 | 346.558 | 381.058 | 49852 / 50784 / 56424 |

Uniform: 28543 evaluated/transferred edges, all adaptive quotients dyadic,
zero base remainders. Irregular: 32512 evaluated/transferred edges, all
adaptive quotients use general integer division, all have base remainders;
carry retains 127 pending records at the end. Neither workload selects the
safe-integer quotient path (it is covered by targeted tests). Timing is noisy;
no claim of universal speedup or persistent heap reduction. Carry overhead
is visible on irregular geometry. No full-suite or release qualification.

Next: compact authoritative dyadic mass storage, local precision promotion and
demotion of that storage, bounded pending requests with a qualified policy
near equilibrium, longer heterogeneous performance and full native suite.
