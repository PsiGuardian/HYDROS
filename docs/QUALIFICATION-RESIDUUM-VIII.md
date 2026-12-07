# HYDROS candidate 1.5.18 — RESIDUUM VIII / ECONOMIA

Base: 5967af16d6b04e2ccbc89e0bb5ced1afc7b9a9be (OPERATIO candidate).
The supplied archive plus cumulative OPERATIO patch matches base Git tree
`a55e4a92244efd6dc296b33c413329b78e424ba0`. Release metadata remains 1.5.13.
No new module, external dependency, vendor ABI or physical state authority.

## COMPOSITIO diagnostic (RSL-04/05)

Reproduced the historical refusal with the unmodified test and controller.
Initial maximum anchor gap 0.0005108594395911675 m; target at most
0.0004853164676116091 m; final 0.0009612276934342801 m after 64 commands
and 0.032 s. Force and torque bounds 10 N and 2 N m, work budget 1000000 uJ;
1657 uJ spent in the detached candidate. First observed relative anchor
speed 0.045625962197841465 m/s, final 0.0019176277690764595 m/s. Initial
worst gap rate positive (0.04714786145270246 m/s). The command limit is a
valid refusal of this controller trajectory, not evidence that the limit
implementation is defective, nor proof that no admissible control exists.

Diagnostic-only alternatives, all rejected and reverted: wrench application
at the estimated two-body assembly COM (final gap 0.0009932309030394365 m);
127 commands / 0.0635 s (0.0008874684690649742 m); rotational damping based
on the assembly directional inertia and braking horizon
(0.0008923215418435904 m); critically damped translational gains estimated
from assembly mass and braking horizon (0.0006960453211364677 m). None
reaches the original goal. Neither COMPOSITIO nor its test is modified.
A coupled control feasibility analysis is still required; no release promotion.

## Allocation and arithmetic changes

A sampled CPU profile on the OPERATIO dense 1024-cell benchmark, including
setup, GC and audit (633 samples, 734.508 ms sample deltas), identified
`ticksBinary64` (20.05% self time), GC (13.72%), `split` (8.03%),
HydrosResidualPopulation constructor (6.48%), `binary64Ticks` (4.52%).
Heap sampling was coarse and does not measure total allocation volume.
Reproduce from the base checkout with
`node --cpu-prof --heap-prof --expose-gc examples/fluids-operatio-benchmark.js --trial compact 1024 dense .`.
Profiling is separate from timed comparisons.

* A positive tick integer with bit length >=70 and fewer than 16 trailing
  zero bits cannot fit a 53-bit binary64 significand. Store it directly,
  without rounded projection. Small integers and short normalized mantissas
  are projected exactly. Refuse at the binary64 overflow midpoint before
  returning any representation. Canonical encoding is unchanged for valid
  inputs (including near overflow).
* Construct private immutable partitions with their known exact totals.
  Preserve existing encoded weights for unmodified bases and copy the map
  once. Last cumulative-floor allocation equals the requested quantity;
  omit the redundant division. Same-basis Number sums use the existing
  TwoSum certificate. Unchanged weights are not re-projected; only altered
  weights are encoded. Public audit maps remain detached; mixed modes retain
  the receiver's representation and original insertion order.
* Cache sorted active-edge indices until membership actually changes. If
  all interfaces are active, traverse the already ordered edge array.
  No extra state updates, no tolerance sleep or unordered transfer path.
* Cache the exact fixed-denominator conversion factor in the prepared edge
  ratio, shared by equivalent edges, invalidated on dt changes. Zero remainder
  retains its existing signed request. The public rational ledger and
  noncrossing/budget policy are unchanged. This is not a new rational codec.

## Native qualification

Node 22.16.0. `node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`:
156 passed, no failures or skips. New tests: 5008 canonical codec cases
(including overflow boundaries), mixed-mode exact merge/partition with
immutable inputs, 200 steps comparing active-order cache to full scans
including dense, sparse and empty frontiers. Historical 16384-step and
variable-duration differential tests pass. `node tools/release-version.mjs --check`
and `git diff --check` pass.

Complete final native run `node --test tests/*.test.js`: 907 tests,
904 passed, one failed (RSL-04/05), two skipped (external pins), 187.481 s.
No new failure observed; stable qualification remains blocked.

## Isolated matched benchmarks

`node examples/fluids-operatio-benchmark.js /path/to/OPERATIO [size] [repeats]`.
Existing benchmark reused unchanged. Sequential alternating independent
processes; no concurrent qualification or profiling jobs during timing.
Five pairs at 1024 cells, three pairs at 16384 and 65536. Medians of CPU
(user+system) and post-GC retained heap. Benchmark asserts matching hashes
of ordered per-cell class weights and signed requests for every trial,
exact total mass and class ledger. Equal examined interface/transfer counts.

| Cells | Activity | Steps | OPERATIO CPU ms | ECONOMIA CPU ms | OPERATIO retained B | ECONOMIA retained B |
|---:|---|---:|---:|---:|---:|---:|
|1024|sparse|64|87.190|81.137|706136|706080|
|1024|dense|32|719.122|480.676|1490920|1467376|
|16384|sparse|64|78.229|69.093|6468728|6457872|
|16384|dense|8|3117.582|2298.128|16481400|16374360|
|65536|sparse|64|86.002|78.247|24560344|24549944|
|65536|dense|8|10771.626|7830.213|63925832|63557704|

Dense 65536: 524280 transfers, CPU -27.31%, retained heap -0.58%; peak
RSS 582956 -> 582980 KiB, effectively unchanged. Sparse 65536: 4160 transfers,
CPU -9.02%, retained heap -0.04%. CPU benefits on this benchmark are not
universal and do not demonstrate mobile or whole-game performance. No
separate hot/cold physical storage; no general bounded-backlog convergence
proof; no changed behavior for the optional carry policy. No Origins update.

## Existing task register

* RSL-04/05: diagnosed, unresolved; physical control feasibility and a
  qualified replacement remain required.
* ADP-04/10: multibasis conversion reduction, canonical mass codec, active
  order cache and measured CPU benefit on matched benches; separate hot/cold
  layout and further allocation profiling remain open.
* ADP-05: denominator conversion cache complete; rational representation
  compression and general deferred-request arithmetic remain open.
* ADP-06: unchanged guarded policy, convergence and bounded backlog open.
* ADP-08: targeted differential qualification completed.
* ADP-11: qualification blocked by historical failure/external pin checks.
* ADP-12: candidate publication only; main and release version unchanged.
