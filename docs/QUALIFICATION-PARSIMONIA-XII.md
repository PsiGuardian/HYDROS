# HYDROS 1.5.9 — PARSIMONIA XII / FLUXUS

Base e1dd9533076b3344b43ed6e805fac556d70dc5f3 (XI). Seven FLUXUS test bodies and sixteen existing DISPERSIO, INTENSIFICATIO and ELECTIO test bodies executed successfully using the available JavaScript evaluator, with local test/assert adapters. This is 23 targeted checks, not a native Node.js test-runner execution. Native full suite and plugin test not rerun. Network DNS blocked cloning the repository into the local execution container; no target Android/game measurements. Historical COMPOSITIO failure remains open.

Benchmark source executed in the same JavaScript evaluator: 300 synchronous updates, four volumes in a ring, five alternating trials after warmup. Date.now wall milliseconds, not process CPU. Initial mass 100 kg per volume; 0.1 s step; 0.001 kg/s per subface. Reference executes an independent raw-moment loop over each explicit face; candidate groups identical ordered pairs. Final ten extensive moment values per volume compared with normalized tolerance 1e-8.

| Represented faces | Grouped transfers/step | Reference median ms | FLUXUS median ms | Maximum normalized error |
|---:|---:|---:|---:|---:|
| 256 | 4 | 77 | 15 | 8.716e-14 |
| 2048 | 4 | 561 | 14 | 5.406e-13 |
| 8192 | 4 | 2436 | 12 | 2.827e-12 |

Reference trial times: 61,71,77,91,98; 482,550,561,611,614; 2398,2430,2436,2488,2623 ms. Compact: 12,14,15,20,21; 12,13,14,19,20; 12,12,12,12,13 ms. Sorted per mode. Intentionally favourable repeated-interface workload; no implication of equivalent speedup for arbitrary fluids. No pressure, flux closure, real mesh geometry or adaptive physical evolution. See FLUXUS.md. Published experimental native sources only; Origins vendors unchanged.
