# HYDROS 1.5.10 — PARSIMONIA XIII / fluidic AEQUILIBRIUM

Remote base 68ce1d6ba4ab8c1d382b6f0d4fb6b8e85c6b9a6f (XII), tree eeba3bd2c9bc22bec632d945af71d3885d192bdb. Local source reconstructed from the verified staged XI tree bb69abd1fa115182a5cb8a7fc2690bfd561ee0d3, with the XII DISPERSIO source and FLUXUS test restored by exact Git blob hashes and the candidate XIII source, benchmark and release metadata verified by Git blob hashes. XII documentation and old benchmark not needed for this execution. Native Node.js v22.16.0.

`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`: 103 passed, 0 failed, 0 skipped, 2139 ms. Includes seven historical XII checks (first native run in this series), seven new XIII checks, and 89 previous targeted checks. Version consistency check passed. Full native campaign not rerun; historical COMPOSITIO failure and two external-pin skips remain open from XI.

Benchmark: `node examples/fluids-aequilibrium-benchmark.js`, AMD EPYC 9V74, Node.js 22.16.0, 4096 volumes on a chain, 4095 interfaces, 12 steps of .125 s. Seven alternating trials after warmup. Same exact final moment reports via assert.deepEqual. Same grouped FLUXUS arithmetic in both modes; reference scans every interface, candidate uses active cache. Median process CPU milliseconds include construction, external local wake if applicable, all updates and full final observation; input generation, equality check and reporting excluded in both. Phase medians need not sum to total median.

| Case | Scan total ms | Local total ms | Scan update ms | Local update ms | Examined scan/local | Rechecked local | Transfers each |
|---|---:|---:|---:|---:|---|---:|---:|
| Equilibrium | 7.771 | 6.523 | 1.015 | .005 | 49140/0 | 0 | 0 |
| Local perturbation | 14.645 | 4.701 | 1.183 | .854 | 49140/156 | 180 | 156 |
| Alternating density | 192.794 | 174.614 | 183.576 | 169.586 | 49140/49140 | 49140 | 49140 |

Total CPU trials (ms) scan/local:
- Equilibrium: [12.981,26.680,5.008,8.379,7.771,1.831,1.889] / [13.686,6.644,6.523,2.747,1.396,8.313,1.546].
- Local: [18.295,14.645,12.810,3.986,3.175,19.083,15.405] / [4.701,4.091,14.638,10.435,2.524,20.743,3.331].
- Dense: [137.859,192.794,195.708,196.645,228.775,129.474,126.369] / [174.614,179.519,192.878,202.450,148.538,133.414,134.327].

Timing variability is substantial: no reliable dense-regime speedup or general speedup claim. A prior wall-time run gave 113/117 ms in the dense case. Deterministic work counters show no gain with all interfaces active and an extra recheck per interface. For local disturbance, 156 examinations + 180 rechecks versus 49140 examinations; these counts do not measure FLOPs. Full memory/RSS and Android/game performance unmeasured.

Initial 24-step benchmark refused an unrepresentable donor debit; a separate native 128-cell reproduction fails on step 18, unchanged source references and 36 active interfaces. The comparison uses a common admissible 12-step horizon. This is a known blocking precision issue for prolonged evolution, not a passed endurance test. No physical pressure work, inertial coupling, adaptive mesh, fine-grid CFD comparison or stable release qualification. No Origins vendor changes.
