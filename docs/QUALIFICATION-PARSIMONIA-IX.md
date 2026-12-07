# HYDROS 1.5.6 — PARSIMONIA IX / DISPERSIO

Base: fcb0d2b50f0551de88ceccf978653f7d2551a17c (VIII).
CODEX: b288c389bd927fb71e5a3d2a111a3909df02c8df (Le-Cartel).

Targeted: `node --test tests/fluids*.test.js tests/dispersio.test.js tests/vendor-plugin.test.js`: 79 passed, 0 failed (73 historical, 6 new). Version consistency check passed. Full campaign not rerun; historical COMPOSITIO failure remains open. No vendor or Origins change.

`node examples/dispersio-benchmark.js`, Node.js 22.16.0, AMD EPYC 9V74, 100 common affine velocity updates, seven alternating measured repetitions after two warmup runs per variant. Median process CPU ms includes generating samples, creating the summary (at beginning for compact, end for dense), updates and final report. Identical moment observables required, not identical per-particle output.

| Samples | Dense total ms | Aggregate total ms | Dense updates ms | Aggregate updates ms |
|---:|---:|---:|---:|---:|
| 10000 | 5.651 | 2.050 | 1.480 | 0.652 |
| 100000 | 21.828 | 7.417 | 13.757 | 0.231 |
| 1000000 | 217.332 | 72.401 | 140.280 | 0.247 |

Maximum observed normalized error: 2.777e-13 (absolute error divided by max(1, abs(reference), abs(candidate))). For one million samples, 3 million individual velocity values are replaced by ten physical scalar moments plus count metadata. Initial sample creation still allocates a dense array; peak memory and actual JS heap use are not measured. Microbenchmark shows constant-size common affine evolution; not a benchmark of Navier-Stokes or Origins. No closure for nonuniform interactions or certified floating-point error bounds. See DISPERSIO.md for explicit caller obligations and missing physical information.
