# HYDROS 1.5.7 — PARSIMONIA X / INTENSIFICATIO

Base: 293761fd62b5d09c6e4d9e9831be156544e459b2 (IX), exact base tree d92dbf331ceab95475880efa4d1cf99690a79f03.

`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`: 84 passed, 0 failed (79 historical + 5 new). Version consistency check passed. The first strict energy equality assertion showed a 2e-15 J rounding difference and was replaced by the same explicit numerical tolerance as the other moment comparisons. Dense reconstruction is compared exactly, including signed zeros. Full campaign not rerun; historical COMPOSITIO failure remains open.

`node examples/dispersio-tree-benchmark.js`: Node.js 22.16.0, 64^3 = 262144 equal-mass samples initially zero; 100 point replacements in a small region, full moment report after every replacement. Five rotating-order trials after one warmup per variant; process CPU median includes initialization, edits and moment reports; final dense snapshot/verification excluded from timing for all variants.

| Method | CPU ms |
|---|---:|
| Dense, full moment scan after each edit | 203.597 |
| Dense, incrementally maintained raw moments | 2.578 |
| Hierarchical exact uniform blocks | 10.168 |

All final individual velocity values are identical. Maximum normalized moment error over all reports: 8.727e-14. Tree ends with 169 leaves and visits 699 ancestor-path nodes in the 100 edits (not all operations or allocations). Leaf count is not actual heap usage; parent summaries and objects remain. Dense incremental control is faster; its raw-moment subtraction can lose precision for large offsets, not explored in this benchmark. No full CFD, Android, peak memory or game benchmark. Experimental storage and observation only, no vendor changes. Do not enable by default for heterogeneous fields.
