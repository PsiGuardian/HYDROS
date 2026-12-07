# HYDROS 1.5.5 — PARSIMONIA VIII / RECONSTRUCTIO (kernel increment)

Base: 275ec6db0a39b4578f0bafadddaf94ae6a02a89b (VECTORIALIS VII).
CODEX: b288c389bd927fb71e5a3d2a111a3909df02c8df (Le-Cartel).

73 targeted tests pass (68 historical + 5 new), version consistency checked.
Tests cover 216 divisor triples for exact gradient application, detached snapshots,
point queries, changed time steps, warm starts after symmetry loss and recovery,
and rejection atomicity. No full native campaign; historical COMPOSITIO open.

Benchmark: `node examples/fluids-aggregatio-benchmark.js [path-to-VII-module]`.
Node.js 22.16.0, AMD EPYC 9V74, 24^3 grid, 16 steps of 0.01 s, three warmup
runs per version/scenario, seven alternating measured repetitions. Median
process CPU ms includes construction, simulation, diagnostics and snapshot.
All nine scenarios in the direct VII comparison have identical final velocity,
marker and pressure values including signed zeros, equal substep counts and
admissible residuals. Max absolute divergence 5.598e-10 /s.

| Scenario | VII ms | Compact ms | Stored pressure values |
|---|---:|---:|---:|
| Repeated 3D obstacles | 73.156 | 130.483 | 216 |
| Repeated pipes | 69.894 | 64.198 | 24 |
| Repeated slabs | 44.904 | 42.749 | 6 |
| Extruded obstacle | 70.916 | 65.117 | 576 |
| Slab | 63.307 | 57.874 | 12 |
| Spherical obstacle/current | 357.835 | 341.201 | 13824 |
| Spherical obstacle/eddy | 301.568 | 308.410 | 13824 |
| Channel | 72.492 | 69.602 | 576 |
| Nonradix periodic | 68.818 | 63.895 | 576 |

Earlier same-build dense/compact comparison measured repeated 3D obstacles
76.292 / 74.174 ms; the reversal against VII prevents a robust CPU claim.
Default remains dense; `pressureCompact:true` exposes the experimental kernel
for controlled memory-oriented use. No automatic cost selection yet. For the
repeated 3D case the stored pressure is 1,728 vs 110,592 bytes, and total owned
persistent typed arrays are 831,192 vs 940,056 bytes. Peak heap/RSS not measured.
Transient gradient scratch, dense velocity/marker and global checks remain.
No physical aggregation, rotations/reflections, AMR, mobile or Origins tests.
