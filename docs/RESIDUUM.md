# RESIDUUM — exact dyadic accumulation and reference moment transport

PARSIMONIA XIV, experimental. No runtime CHAOS dependency. The generic `residuum.js` module accepts finite binary64 values and encodes them as signed BigInt multiples of 2^-1074 (the least positive binary64). `binary64Ticks(x)` is exact for all finite binary64 values, with signed zero collapsed to zero. `ticksBinary64(q)` rounds to nearest, ties to even, and rejects overflow. `HydrosResidualSum(values)` is an immutable accumulator of width 1–64; `add(values)` returns a new sum; `exactTicks()` returns detached BigInt values; `report()` gives rounded observations and residual tick strings. Components can represent independent scalar, vector or tensor quantities in caller-defined units. Addition and cancellation of encoded inputs are exact; products, divisions and errors introduced before encoding are not recovered. BigInt cost is not constant; no claim of bounded storage for unrestricted inputs.

## Reference transport

Explicit opt-in `new HydrosPressureRelaxation({...configuration,residualTransport:true})`. Default remains the original Float64 FLUXUS contract. The same interface compiler, pressure law, stability guard and local scheduler are used. `plan.stepResidualSparse(read,dt)` uses the compiled directed edge list; `stepResidualTransport` is an internal helper requiring validated edges. Read returns immutable HydrosResidualPopulation or null. The state owns exact positive masses per immutable original DISPERSIO distribution; each initial cell or externally replaced cell creates a distinct basis identity. There is no duplicate authoritative dense state. The original distribution stores its normalized statistical shape implicitly, not individual velocities. Observations via `sampleCell` and `snapshot` expose HydrosResidualPopulation instead of HydrosVelocityMoments in this mode. Inputs to the constructor and setCell remain HydrosVelocityMoments or null. setCell is an externally authorized replacement, not a closed-system transfer; do not treat it as a conservation operation.

A basis b has fixed specific momentum and raw second-moment coefficients derived mathematically from its original mass, mean and extensive dispersion. Its exact weight is an integer q_b. Every transfer debits and credits the same weight. Consequently, in a closed domain, the sum of q_b for each basis is invariant, which proves conservation in real arithmetic of total mass and all nine associated extensive first and second moments of the represented distributions. Kinetic energy follows from the trace. This is not a full thermodynamic or pressure-work ledger. No claim that rounded observation reports themselves sum exactly.

Requested transfer mass is the finite binary64 product rate*dt encoded exactly. For a donor with total ticks T and requested ticks q, proportional splitting is performed by cumulative floor: prefix P receives floor(P*q/T) ticks. Each prefix differs from ideal proportional allocation by less than one tick, individual allocations remain nonnegative and do not exceed inventory, and the final allocation sums exactly to q. Successive outgoing splits use the remaining donor distribution in compiled order; in exact real proportional algebra this is equivalent to sampling the initial distribution, but finite tick quantization introduces order dependence. All debits precede credits, so no same-step forwarding. Overdraw, zero/overflowed flux products and invalid inputs still refuse. Caller of the low-level population API must ensure disjoint funded inventories and stable initial reads; identities are not authenticated ownership credentials. Atomic pressure update only after all resulting pressures and transfers validate.

`massTicks` is authoritative, `massKg` its nearest binary64 projection, `weights()` a detached map of immutable basis identities and exact weights. `report()` uses the existing DISPERSIO merge and portion operations to construct a rounded observation, with `exactMassTicks`, `massProjectionKg`, `massProjectionResidualTicks` and `basisCount`. Its conventional mass and moment fields may differ from the exact ledger projection because separately projected portions are merged. Extreme ratios may fail in the observation path (e.g. underflow of a massPortion ratio), without modifying the ledger. Do not feed rounded observations back into the reference state. No durable serialization of basis identities yet.

## Limits and next step

The pressure gradient, mobility and rate product remain binary64. Equal projected pressure can hide a nonzero exact mass difference; local wake remains based on the computed pressure law. Underflow in generating a requested mass is not solved, nor is a rigorous bound on the time-evolved field. The local partition bound and exact conservation certificate do not certify trajectory accuracy. This is a more expensive reference transport, not a production CPU optimization: per-cell basis entries can grow with the number of initial or externally supplied populations. No compacting of equal shapes, adaptive promotion/demotion, exact physical pressure forces, AMR or MAC coupling. No Origins vendor changes. Do not enable by default. Next: compact exact-equivalent distributions, adaptive small residual representation with differential comparison against this reference, pressure evaluation with controlled errors and ECONOMIA admission.

Reproduce with `node --test tests/fluids-residuum.test.js` and `node examples/fluids-residuum-benchmark.js`.

## RESIDUUM II — COMPENSATIO

Optional exact statistical shape interning, cached mass projection and
single-basis split reduction are implemented. The original source-identity
representation remains available when provenance is needed. See
[COMPENSATIO](COMPENSATIO.md) for precise equivalence, bounded pool and
local tick-quantization contract. Pressure/rate precision remains open.

## RESIDUUM IV–VII — experimental exact pressure transport

GRADIENTIA adds exact represented-input pressure gradients; ADAPTATIO
compiles ratios and optionally carries signed fractional requests; COMPACTIO
adds lossless mass storage; OPERATIO adds direct dyadic gradients and exact
Float64 singleton operations. All are experimental, opt-in and retain the
same tick ledger. See [qualification VII](QUALIFICATION-RESIDUUM-VII.md)
for contracts, benchmark results and limits; earlier reports describe IV–VI.

## RESIDUUM VIII — ECONOMIA

The existing opt-in exact transport retains canonical mass encodings and
ordered class weights, but avoids unnecessary projections, partition
allocations and ratio conversions. Deterministic active-edge order is
cached until membership changes. See [qualification VIII](QUALIFICATION-RESIDUUM-VIII.md)
for the measured cost and outstanding release blockers.
