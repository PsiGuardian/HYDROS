# HYDROS 1.5.2 — PARSIMONIA V / CORRECTIO

Base: `dcb2146db3ea63a9526a16a27073e83a98031457` (PARSIMONIA IV).
CODEX: Le-Cartel `b288c389bd927fb71e5a3d2a111a3909df02c8df`.
Native preview only; not a stable-release certification or vendor update.

57/57 targeted tests pass (50 historical, seven new), Node.js 22.16.0,
AMD EPYC 9V74. Release version check passes. The full native campaign was
not repeated in this increment; previous COMPOSITIO failure and two external
pin skips are not resolved. The vehicle FINALISATIO candidate is separate.

`node --test tests/fluids*.test.js tests/vendor-plugin.test.js`

Benchmark: `node examples/fluids-correctio-benchmark.js /absolute/path/to/IV/fluids-preview3d.js`.
Five alternating process-CPU measurements after one warm-up per mode,
24³ cells, eight steps of 0.01 s, construction/diagnostics/restitution included.
Historical path is the exact published IV tree. Same substep count per case;
maximum velocity/marker field discrepancy < 2e-8, max divergence < 1e-6.
Pressure gauges may differ in disconnected domains; gradient tests are separate.

| Scenario | IV ms | V cold ms | V warm ms | V cold CG | V warm CG |
|---|---:|---:|---:|---:|---:|
| Obstacle/current | 359.43 | 431.01 | 218.56 | 865 | 731 |
| Obstacle/eddy | 343.68 | 210.43 | 172.96 | 808 | 628 |
| Channel | 159.32 | 107.46 | 112.64 | 293 | 267 |
| Nonradix periodic | 119.93 | 80.38 | 79.53 | 215 | 202 |

Timing variability is visible (especially cold obstacle/current); the results
are local, not guaranteed speedups. Warm start alone can be slightly slower
(e.g. channel); the measured combined warm path is faster than IV in these
four cases. All seven eligible warm guesses after the first step were admitted
in each benchmark case. Largest field discrepancy was about 1.32e-11;
max divergence was below 5e-10 for the final warm path. No new persistent
pressure workspace. An exact accepted guess requires one matvec and zero CG
iterations in a manufactured disconnected graph. A wrong guess is rejected.
No claim of a directed-rounded certificate or continuum trajectory bound.

Jacobi prototype: in an earlier five-trial comparison on these same cases,
CPU was higher than the unpreconditioned warm path in all four cases; it was
removed before final qualification. Stronger preconditioners and ORBITA for
obstacle graphs remain research tasks. No Android or whole-game benchmark.
