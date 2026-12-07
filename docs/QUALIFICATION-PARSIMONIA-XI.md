# HYDROS 1.5.8 — PARSIMONIA XI / ELECTIO

Base: 665c226b385e556f73d72d760f1a6aaac21bef65 (X), base tree 51ed9bdff7b1f41eeddcc6807d6dc49aacbfe314.

`node --test tests/fluids*.test.js tests/dispersio*.test.js tests/vendor-plugin.test.js`: 89 passed, 0 failed (84 historical + 5 new). Version consistency check passed. Tests include dense local updates vs independent full scan, large common offset and return to uniform, conversion preserving exact velocities including signed zeros, cost threshold and atomic invalid update.

`node examples/dispersio-field-benchmark.js`: Node.js 22.16.0, AMD EPYC 9V74, 32^3 equal-mass samples, 1000 point edits and moment observations. Five alternating trials after one warmup per mode/scenario. Median process CPU milliseconds. Setup includes field construction; total includes setup, edits and moment observations. Input generation, snapshots and explicit conversions excluded from total; conversion separately timed, including its internal snapshot. Exact final sample comparison and normalized moment tolerance 1e-9 against full scan and after conversion. Tests were executed while general campaign was running; timing is not hardware-independent.

| Initial field | Tree total ms | Dense total ms | Tree update ms | Dense update ms | Tree to dense ms | Dense to tree ms |
|---|---:|---:|---:|---:|---:|---:|
| Implicit zero | 41.714 | 21.896 | 41.686 | 17.519 | 3.902 | 14.720 |
| Heterogeneous | 142.368 | 22.195 | 45.607 | 14.373 | 5.036 | 87.130 |

Uniform tree setup median 0.027 ms; dense 1.628 ms. Heterogeneous tree setup 96.742 ms; dense 5.933 ms. End node counts: 5449/37449 tree summaries vs 2047 dense summaries in both cases (plus 98304 dense velocity scalars). No actual heap/peak memory or Android measurements. No direct comparison with raw-moment incremental method from X at this new workload; no full CFD or game speedup claim. Selection requires caller-supplied costs and explicit evaluation. Physical flux, pressure coupling and packed node allocator are open. Experimental only; no Origins vendor changes.

## General native campaign I–XI

`node --test tests/*.test.js`: 840 tests, 837 passed, 1 failed, 2 skipped, 222.305 s. The failure is the historical RSL-04/05 case in tests/physical-world.test.js (`HYDROS COMPOSITIO: native command limit`). Skipped: CFL and ONT-C02 requiring external framework pins. The failure matches the previous full campaign reported in QUALIFICATION-PARSIMONIA-IV.md; no other failure observed. No fresh full baseline comparison was run. Stable release qualification remains incomplete. The experimental ELECTIO module is independent of COMPOSITIO and not activated in Origins.
