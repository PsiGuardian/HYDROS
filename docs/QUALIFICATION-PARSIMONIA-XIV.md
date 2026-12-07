# HYDROS 1.5.11 — PARSIMONIA XIV / RESIDUUM

Base: 5dc32bca9621d9b4df5a7ee4c79a5f3f5e75b783 (XIII). Local XIII executable sources verified against remote blob hashes; candidate executable sources, test, benchmark and release files verified against local Git blob hashes. Node.js 22.16.0.

`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`: 109 passed, 0 failed, 0 skipped, 3437.376 ms. 103 historical + 6 new. Version consistency check passed. Six tests cover binary64 encoding/projection and ties, exact vector/tensor addition, sub-ULP paired transfer preserving basis weights, 100 mixed-distribution transport steps, historical refusal at step 18 versus 256 successful reference steps, and local/full-scan equivalence and atomic refusal. Full native campaign not rerun; historical COMPOSITIO failure and external pin skips remain open.

`node examples/fluids-residuum-benchmark.js`: 128 volumes, 127 interfaces, unit geometry/slope/mobility, uniform velocity (1,0,0), initial mass 1 kg per cell then external replacement of cell 64 with 2 kg, dt=.125 s. Seven alternating trials after warmup, CPU median includes construction, replacement, updates and state-array snapshot; input generation, full moment reports, audit and projected-mass comparison excluded for both modes.

| Common admissible horizon | Standard | Reference residual |
|---|---:|---:|
| 12 steps, CPU ms | 3.674 | 8.553 |

Maximum observed difference in projected cell masses after 12 steps: 0 kg (not a general bitwise-equivalence claim). Residual mode cost ratio 2.33. Standard refuses at step 18. Separate residual run completes 256 steps (32 s simulated), 1557.478 CPU ms, 22885 interface examinations, 3964 basis entries across 128 cells, max 58 bases in one cell, 103 cells with nonzero exact mass projection residual. Exact ledger mass 129 kg, zero difference. Independent test audits exact conservation of every basis weight after 256 steps. This is not a matched long-horizon CPU comparison. No peak heap/RSS or target Android/game measurements. The reference mode is not economically qualified for production; source-basis growth and rounded pressure remain limitations. No general trajectory-error certificate, no full physical energy balance, no Origins vendor changes.
