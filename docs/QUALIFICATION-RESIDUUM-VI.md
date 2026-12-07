# HYDROS candidate 1.5.16 — RESIDUUM VI / COMPACTIO

Published base: 45b568b2adbff19830d96dd72e4dd1367691ea7e (1.5.13).
Development base: candidate ADAPTATIO 1.5.15 cumulative patch. The five
source blobs and three inherited test blobs of the local 1.5.13 subset
match the published base. The cumulative patch deliberately excludes the
three already-published test files (included as additions in the preceding
local-subset delivery), so it applies to the actual published paths. No
release metadata or vendor changes; no new capability or dependency.

## Representation and public contract

`HydrosPressureRelaxation({..., compactResidualStorage:true})` requires
`residualTransport:true`. Default false. `HydrosResidualPopulation.fromMoments`
accepts a third optional boolean after the existing basis pool argument.
The representation is immutable, selected per mass/weight, and does not
change exact audit APIs (`massTicks`, `weights()`, `residualRequests()`).
A binary64 projection is stored as the authoritative scalar only when its
integer tick round trip equals the original. Otherwise, a positive raw tick
integer is used when fewer than 16 trailing zeros are available, or a negative
encoded mantissa/exponent with 16 low exponent bits. The sign of the latter
is a storage tag, not a negative mass. Signed pending numerators use the
existing fixed denominator and a signed packed integer. Packing may expand
an odd numerator by 16 bits; this is not universal compression. The exponent
codec refuses shifts above 65535; binary64 mass tick inputs and compiled
edge denominators fit well inside that range. The mass quantum is unchanged.
The current implementation expands compact values for exact arithmetic;
no claim of compressed-domain arithmetic or lower CPU. Cached massKg is
an observation; no second independently mutable mass is introduced.
`storageReport()` counts population scalar representations, including cached
multi-basis totals; integerBits is logical bit length, not heap usage.
Mixed representation merges inherit the receiver's storage policy.

`residualCarryNonCrossing:true` is optional and requires `residualCarry:true`.
After all base transfers and earlier extras, a proposed extra is limited to
floor(signed tentative gradient/(left+right)) ticks (nonnegative), plus the
existing initial-donor funding constraint. It cannot itself reverse its edge's
instantaneous tentative density difference. Other edges can subsequently change
that gradient; no universal monotonic trajectory or exact equilibrium claim.
Base transfers are unchanged. An odd total on two equal cells may leave a
one-tick density difference; signed deferred requests remain accounted for and
can grow without limit. Optional `maxResidualRequestTicks` (positive bigint)
refuses an entire step if an updated edge exceeds the specified absolute
request magnitude; this is explicit failure, not truncation or silent loss.
Validation and packing occur before physical commit. Local caches of compiled
coefficients are nonauthoritative. Default behavior is unchanged.

## Qualification

Node.js 22.16.0, AMD EPYC 9V74. `node --test tests/*.test.js` in the retrieved
source subset: 43 passed, 0 failed, 0 skipped; 33 inherited, 10 new. Tests cover
signed codec round trips, finite powers of two, nonrepresentable ticks,
maximum and overflow, promotion/demotion, multiple bases, mixed storage,
16,384 differential steps over eight volumes, 512 steps with carry and
irregular geometry, signed requests, atomic rejection, two-cell one-tick
oscillations, admissible extras, and local/full equivalence under the guard.
The legacy mode and compact mode agree exactly in the differential tests;
the guard intentionally changes the carry trajectory.

## Benchmarks

`node examples/fluids-compactio-benchmark.js /path/to/ADAPTATIO [size] [repeats]`
Three alternating independent processes per mode, dt=.125. Sparse: one
perturbation in homogeneous chain, 64 steps, no carry. Dense: three velocity
classes and volumes 1,3,7, carry enabled, 32 steps at 1024 cells and 8 steps
at 16384. Both use unguarded carry where enabled; guard is not benchmarked.
CPU time excludes construction, GC and audit. Retained heap is heapUsed after
three explicit GCs minus a before-construction heap measurement with inputs
retained. It includes the solver graph, caches, populations and pending
requests, not solely scalar storage. RSS is process high-water mark, including
construction and evolution, not isolated retained memory. All runs match
ordered final per-cell class weights and signed pending requests (SHA-256),
and preserve exact total class weights. No Android or whole-game measurements.

| Cells | Case | Steps | Base CPU ms | Compact CPU ms | Base retained bytes | Compact retained bytes | Base peak RSS KiB | Compact peak RSS KiB |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
|1024|sparse|64|43.721|88.080|748624|701896|42012|42296|
|1024|dense|32|489.028|738.113|1510720|1449184|86124|94380|
|16384|sparse|64|39.753|77.583|8657456|6534544|86508|86108|
|16384|dense|8|2103.929|3212.424|18939936|16419496|270980|232572|

At 16384 sparse, 16255 of 16384 scalar masses are Float64, the remaining
129 integer payloads total 26192 logical bits (baseline 17612800 bits).
Retained heap falls by about 24.5% sparse and 13.3% dense, but step CPU
increases by about 95% and 53% respectively. The compact policy remains
opt-in, not a qualified production default. Future work: compute directly
on normalized mantissas and exponents; separate cold storage from active
operands using measured access frequency and exact invalidation; reduce
signed rational request overhead without changing accounting; qualify
bounded carry behavior and investigate accumulation growth near equilibrium.

Full upstream clone is unavailable in this environment (DNS failure).
The repository connector confirms the published base but cannot supply a
complete native checkout here. Full native tests, version promotion,
publication and Origins integration are not performed.
