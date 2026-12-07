# HYDROS 1.5.12 — RESIDUUM II / COMPENSATIO

Base cf3e10e5e887a11872f3623e10a6f96c4b2f4171 (XIV).
Native Node.js 22.16.0. All seven changed executable/test/release files
matched local Git blob hashes before publication.

`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`:
114 pass, 0 fail, 0 skip, 4227.591 ms (109 historical + 5 new).
Version consistency check passed. Tests cover exact rational equivalence,
pool bounds/isolation, 256-step homogeneous and 64-step heterogeneous
exact mass comparisons and global class audits, and exact sub-ULP split.
A preliminary test used an input perturbation already erased by DISPERSIO
rounding; the final test uses a difference that survives moment construction.
No claim of microscopic equality.

`node examples/fluids-compensatio-benchmark.js /path/to/HYDROS-1.5.11`.
Reference: XIV executable sources; candidate: XV-independent RESIDUUM II.
128 volumes and 127 interfaces, unit geometry, slope and mobility,
dt=.125 s, initial masses 1 kg, external replacement of cell 64 by 2 kg.
Five alternating measured trials after one warmup each. CPU median includes
construction, replacement, initial class audit, steps and final state-array
snapshot. Input generation, final audit, exact mass comparison and energy
comparison excluded in both. The benchmark includes shared improvements
(single-basis splitting and cached mass projection), not only interning.

| Velocity classes | Steps | XIV CPU ms | II CPU ms | XIV entries | II entries | Max entries/cell before/after |
|---:|---:|---:|---:|---:|---:|---|
| 1 | 256 | 1521.739 | 128.847 | 3964 | 128 | 58/1 |
| 3 | 64 | 107.103 | 32.965 | 1318 | 262 | 35/3 |
| 128 | 64 | 123.652 | 113.865 | 1318 | 1318 | 35/35 |

All final per-cell exact mass ticks equal; total 129 kg, exact global
class weight audits pass. Identical interface examination counts (22885,
2848, 2848). Distinct active basis identities before/after: 128/1, 128/3,
128/128. In the three-class case, maximum absolute local difference in
twice the kinetic-energy ledger is 134 units of 2^-1074 J, approximately
3.3e-322 J in energy. Other two cases zero. This uses exact integer
velocity squares for this benchmark's uniform bases; not a bound for
general nonuniform tensors. The first benchmark attempt exposed the
historical report() massPortion underflow refusal; final benchmark audits
exact weights instead of relying on rounded report() output.

CPU trials (ms), sorted:
- one class: [1489.670,1512.540,1521.739,1607.295,1761.266] / [115.921,121.581,128.847,130.951,162.741].
- three classes: [100.971,102.131,107.103,117.831,185.914] / [30.487,32.318,32.965,33.825,44.957].
- 128 classes: [106.969,120.638,123.652,124.369,132.630] / [105.039,108.673,113.865,117.364,128.344].

Structural entry counts, not measured heap bytes or RSS. Distinct-case
modest timing improvement is not robust evidence of a universal speedup.
No native full campaign, Android, GPU or game benchmark. Historical
COMPOSITIO failure and external pin skips remain open. No Origins vendor
changes. Experimental mode remains explicit, not default.
