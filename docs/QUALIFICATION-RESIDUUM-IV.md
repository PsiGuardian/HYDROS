# RESIDUUM IV / GRADIENTIA — candidate for HYDROS 1.5.14

Base: `45b568b2adbff19830d96dd72e4dd1367691ea7e` (1.5.13).
Opt-in reference closure, not a release or vendor qualification. The existing
package version and plugin manifest remain unchanged: the existing plugin
already distributes the three modified source modules.

## Contract

`HydrosPressureRelaxation({...config, residualTransport:true,
exactResidualGradients:true})` enables the new closure. The standard and
previous residual modes retain their existing contract. No new physical state,
solver or scheduler is introduced. Existing `sampleCell().pressurePa` remains
an approximate observation (and its existing range checks still apply).

Let U=2^-1074 and M_i=m_i/U, V_i=v_i/U, S=s/U, G=g/U, D=dt/U,
where m is the exact authoritative mass, v the represented volume, s the
represented pressure slope, g the compiled Float64 conductance, and dt the
represented time step. All tick counts are integers. The sign of
`M_a*V_b - M_b*V_a` is the sign of the physical model's represented pressure
difference for positive common slope. The absolute ideal transfer in ticks is

    |M_a*V_b - M_b*V_a| * S*G*D / (V_a*V_b*2^2148).

Static factors are reduced by their GCD once per edge. The exact quotient and
remainder are evaluated using integer arithmetic, and the positive magnitude
is floored. The existing residual transport transaction consumes the resulting
integer tick count; all debits are funded before any credit. No Float64 rate
projection occurs between the gradient and the transfer. Geometry, grouped
conductance compilation, input observations and moments are not made exact by
this change. The pre-existing projected pressure range restrictions remain.

The local scheduler tests the exact gradient, not the projected pressure.
A nonzero gradient below one transferable mass tick remains active;
`subTickInterfaces` counts such interfaces, `inexactQuotients` counts nonzero
remainders (including those interfaces). A zero gradient remains inactive.
The remainder is computed, not retained as persistent sub-tick mass or debt.
No claim of progress for permanently sub-tick flows. Float64 observations
remain available, but no adaptive demotion or promotion of the closure yet.

The exact-mode stability check additionally enforces
`S*sum(G)*D <= V_i*2^2148` for each nonisolated cell via a precomputed minimum
rational bound. The legacy Float64 bound is still enforced, so some otherwise
admissible boundary steps can be refused. No rounding-induced overdraw in the
new closure under this exact condition: each outgoing ideal flux is bounded
by its donor contribution and flooring cannot increase a debit.

## Error bound (mass only)

Each floored transfer differs from its unquantized reference by less than U kg;
paired debit and credit therefore contribute less than 2U kg to the L1 norm of
local mass error. At fixed geometry and conductances, with the same sequence of
admissible time steps, the ideal explicit linear mass update is a nonnegative
column-stochastic map, hence L1-nonexpansive. Starting at identical masses,
`2*U*sum(inexactQuotients)` is a conservative cumulative bound on the L1 mass
vector difference from that unquantized represented-coefficient reference
(compute the count in integer arithmetic for prolonged simulations). This is
not a bound against a continuous PDE, against real-valued pre-rounding input
parameters or on distribution moments. No trajectory certificate for those
quantities. Quantization can still prevent eventual convergence to a specific
ideal equilibrium. Existing statistical partition limits remain.

## Local qualification

Node 22.16.0. All five executable dependency files from the base were retrieved
via the repository connector and matched by Git blob SHA before modification.
The three historical test files also matched their remote blob SHAs. The local
subset was reconstructed because git clone could not resolve github.com.

`node --test tests/fluids-gradientia.test.js tests/fluids-residuum.test.js tests/fluids-compensatio.test.js tests/fluids-compensatio-storage.test.js`
23 passed, 0 failed, 0 skipped: 9 new and 14 unchanged historical tests.
512 steps with three distribution classes; local/full scans agree exactly on
cell masses and ordered class weights, and all initial class totals are
conserved. The test also covers hidden sub-ULP gradients, nonunit geometry,
sub-tick stalling, reverse flow, atomic refusal and an upward-rounded
Float64 stability limit. No full native suite, Android or Origins validation.

`node examples/fluids-gradientia-benchmark.js`: 128 volumes, 127 edges,
256 steps, dt=.125 s, seven independent Node processes per mode/class count,
alternating order, median process CPU during construction+steps+snapshot,
peak RSS of whole process up to end of timing (not live object bytes), excluding
final audit. Every process independently checks total mass and class weights.

| Classes | Closure | CPU ms | Peak RSS KiB | Examined and transferred |
|---:|---|---:|---:|---:|
| 1 | Rounded | 141.729 | 40796 | 22885 |
| 1 | Exact | 212.211 | 41272 | 28543 |
| 3 | Rounded | 283.811 | 49216 | 22885 |
| 3 | Exact | 426.328 | 48452 | 28543 |

Different trajectories and active counts are expected; this is not a
same-workload microbenchmark. The exact mode executes additional physically
nonzero gradients, and arithmetic is more expensive. RSS differences are not
proof of a persistent heap reduction. No release promotion, GitHub publication
or Origins vendoring. Next: precision filters certified against the reference,
compact local representations, accumulation below one tick with explicit
stability policy, long-run and full native qualification.
