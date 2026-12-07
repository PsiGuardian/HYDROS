# HYDROS 1.5.13 — RESIDUUM III / COMPENSATIO: compact storage

Base: 65d8102df46d97c1295bb41831b6ae2e4d237839 (II).
All seven changed executable/test/release files of II were matched against
the remote commit before developing III. Six new/changed executable,
test, benchmark and release files matched native-tested local blob hashes.

The singleton population uses a basis reference and exact total weight
rather than a one-entry Map. Multi-basis populations keep their existing
ordered Map and cumulative-floor splitting algorithm. Split and merge
automatically choose the representation; no duplicate authoritative mass
or change to public types. Detached weights() retains its Map API and
insertion order. Projection uses hexadecimal digit count and the leading
nibble to obtain exactly the same integer bit length as the previous
binary-string calculation; rounding to nearest-even and overflow checks
are unchanged. No new module or plugin capability.

Native Node.js 22.16.0, AMD EPYC 9V74.
`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`:
117 passed, 0 failed, 0 skipped, 3858.230 ms. Version check passed.
Three new tests: 29414 signed projection comparison cases (including
duplicates, ties, subnormals and overflow) versus the previous implementation;
singleton/multiple storage transitions and detached audit view; overflow
atomicity. Initial candidate had three historical report() failures due to
reading the absent Map size; corrected and full targeted rerun passed.

`node examples/fluids-compensatio-storage-benchmark.js /path/to/HYDROS-1.5.12`.
Same compact residual policy enabled in both versions, 128 volumes, 127
interfaces, dt=.125 s, unit geometry/slope/mobility, initial mass 1 kg per
cell and cell 64 replaced by 2 kg. Seven alternating trials after two
warmups per mode. CPU median includes construction, replacement, updates
and state-array snapshot, excludes input generation and final audit.
Exact ordered per-cell class weights compared in all trials; equal
interface counts, exact total mass 129 kg. This is stronger than only
comparing total mass for these particular uniform-velocity bases.

| Classes | Steps | II CPU ms | III CPU ms | Entries | Single-basis cells | Examined interfaces |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 256 | 110.669 | 60.471 | 128 | 128 | 22885 |
| 3 | 64 | 32.809 | 27.222 | 262 | 60 | 2848 |
| 128 | 64 | 106.515 | 105.392 | 1318 | 60 | 2848 |

Projection microbenchmark: 81920 projections of representative mass ticks
with small residuals, 102.779 -> 42.095 CPU ms (2.44x). Equal summed
projections, separate differential test for per-value equality.
Trials show substantial variability; the distinct-case gain is not
meaningful evidence of speedup. The singleton representation removes
128 persistent one-entry Maps in the uniform final state, not measured
heap bytes. No actual peak memory/RSS, Android, GPU or whole-game benchmark.

Both versions remain opt-in residual transport, with the same limitations:
rounded pressure gradients and rate products, extreme-ratio observation
failures, growing heterogeneous basis support. No general trajectory
certificate, precision promotion/demotion or compact BigInt word encoding.
Full native suite not rerun; historical COMPOSITIO failure and external
pin skips remain open. No Origins vendor changes.
