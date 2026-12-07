# HYDROS candidate 1.5.17 — RESIDUUM VII / OPERATIO

Published base: 45b568b2adbff19830d96dd72e4dd1367691ea7e (1.5.13).
The supplied complete archive has Git tree aa28d442811f524507d080d1f72126c72c36651f,
identical to that commit. The cumulative COMPACTIO patch applies cleanly.
Candidate includes GRADIENTIA, ADAPTATIO, COMPACTIO and OPERATIO.
Package/release metadata stays 1.5.13 until qualification. Existing plugin
module declarations cover the changed files; no new qualified vendor ABI.

## Contract

Transient operands are {mantissa: bigint, exponent: bigint}, representing
an integer count of existing mass ticks as mantissa * 2^exponent. Exponents
are nonnegative. They are not kilograms or a second mass authority. Signed
normalized operands have odd mantissas except zero. Dense raw storage can
retain exponent zero; binary64 storage exposes its encoded significand and
exponent directly. Add/subtract align the smaller exponent, multiplication
adds exponents, comparison uses the exact sign of the difference. Generic
integer division can still expand the operand. Dyadic ratio division avoids
materializing the full shifted numerator and preserves the exact quotient,
remainder, denominator and legacy path counters. No claim of closed compact
arithmetic for every population operation.

For equal-volume edges, equality of canonical compact mass storage certifies
sleep without expanding ticks. Unequal-volume gradients combine weighted
mantissas directly; adaptive exact transport retains all prior accounting.
Initial compact singleton masses come directly from validated moments.
Same-basis Float64 merge and eligible split use error-free TwoSum; if a
residual remains, the existing integer path is used. General multi-basis
partition still uses the established integer ledger. No lossy demotion.
Signed pending requests now encode dense numerators as tagged raw integers
and compress sparse numerators; exact denominator and signed value remain
unchanged. No separate cache of authoritative mass or time scheduler.

The existing opt-in noncrossing policy is retained, not made mandatory.
A new cyclic irregular-volume case checks nonincreasing sum(mass^2/volume)
for 512 steps, with exact total mass. This is a quadratic density functional,
not physical total energy, and not a proof of universal network convergence.
Pending requests can still grow, and explicit budget refusal remains valid.

## Qualification

Node.js 22.16.0. All 153 targeted native tests passed with no skips:
`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`.
Version check passed. Seven new OPERATIO tests include 4096 signed dyadic
comparisons, 3008 mixed storage gradient cases with two ratios per case,
4096 signed request codec cases, TwoSum limits, singleton storage, wake-up,
and guarded cyclic evolution. Historical COMPACTIO differential tests run
16384 steps without carry and 512 variable-duration steps with carry.

An earlier complete run during the development session reported 897 tests:
894 passed, one failed, two skipped (external MORPHOS/COUPLING pins).
RSL-04/05 fails in COMPOSITIO with `native command limit`. The same test
was reproduced in the unmodified 1.5.13 archive using
`node --test --test-name-pattern='RSL-04/05' tests/physical-world.test.js`.
The final complete rerun was interrupted by a runtime reset; do not claim
full final qualification. No alteration to the failing test or command limit.

## Matched benchmarks

`node examples/fluids-operatio-benchmark.js /path/to/COMPACTIO [size] [repeats]`.
Both modes enable compact residual storage; only OPERATIO differs. Hashes of
ordered per-cell class weights and exact signed requests agree, total mass
and class ledgers close. CPU time is user+system; heap retained after GC.
1024: three alternating process pairs, medians. 65536: one process pair,
preliminary only. Other test workloads ran during measurement; timing noise
is not controlled. No general CPU or memory improvement is established.

| Cells | Activity | Steps | COMPACTIO CPU ms | OPERATIO CPU ms | COMPACTIO heap B | OPERATIO heap B |
|---:|---|---:|---:|---:|---:|---:|
|1024|sparse|64|103.768|102.406|691640|703104|
|1024|dense|32|814.421|766.922|1445168|1494688|
|65536|sparse|64|64.595|92.350|24597632|24559384|
|65536|dense|8|10842.021|11079.017|63854936|63927120|

At 65536 cells the sparse case examines 4160 interfaces, dense 524280.
Both have identical examined/transfer counts between modes. Construction CPU
65536 sparse 701.345 -> 635.532 ms; dense 978.049 -> 603.136 ms. Peak RSS
KiB sparse 137992 -> 140064; dense 636532 -> 680116. The final sparse state
has 65407 Float64 masses and 129 integer masses in both modes. Candidate
remains opt-in via compactResidualStorage and exactResidualGradients.

## Remaining work

ADP-04/02/03/07: direct operands and exact shortcuts qualified locally;
ADP-10: active/inactive distinction partially addressed by canonical
comparison, no separate hot/cold data layout. ADP-05: request codec improves
logical storage but general rational arithmetic remains; ADP-06: additional
stability witness, general convergence and bounded backlog still open.
ADP-08: differential checks pass. ADP-10: 65536-cell benchmark completed,
no overall performance qualification. ADP-11: final complete suite open;
pre-existing COMPOSITIO failure and external pin skips. ADP-12: candidate
branch only, no stable release or Origins vendor update.
