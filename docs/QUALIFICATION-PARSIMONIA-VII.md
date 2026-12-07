# HYDROS 1.5.4 — PARSIMONIA VII / VECTORIALIS (first increment)

Base: c8d9c5e9f3540c4b185db5e194c926a99c56ad9e (ORBITA).
CODEX reference: b288c389bd927fb71e5a3d2a111a3909df02c8df (Le-Cartel).

Targeted: `node --test tests/fluids*.test.js tests/vendor-plugin.test.js`:
68 passed, 0 failed (63 historical + 5 new). The historical slab test now
expects 6 rather than 12 representatives; its field tolerances are unchanged.
Version consistency check passed. Full native campaign not rerun; historical
COMPOSITIO remains open.

Benchmark: `node examples/fluids-vectorialis-benchmark.js /absolute/path/to/VI/fluids-preview3d.js`.
Node.js 22.16.0, AMD EPYC 9V74, 24^3 grid, 16 steps of 0.01 s, three warmup
runs per version/scenario, seven alternating measured repetitions. Median
process CPU ms includes construction, simulation, diagnostics and snapshot.
All nine scenarios satisfy the benchmark's same-step-count, field-difference
and divergence checks. Earlier shorter runs gave unstable timing, including
reversals; the longer run below is not a universal or hardware-independent gain.

| Scenario | VI ms | VII ms | VI cells/projection | VII cells/projection |
|---|---:|---:|---:|---:|
| Repeated 3D obstacles | 140.408 | 89.596 | 13824 | 216 |
| Repeated extruded obstacles | 83.649 | 75.024 | 576 | 24 |
| Repeated slabs | 49.304 | 47.444 | 24 | 6 |
| Extruded obstacle | 76.256 | 75.939 | 576 | 576 |
| Slab | 65.347 | 64.919 | 24 | 12 |
| Spherical obstacle/current | 367.351 | 373.442 | 13824 | 13824 |
| Spherical obstacle/eddy | 307.426 | 307.386 | 13824 | 13824 |
| Channel | 72.528 | 72.053 | 576 | 576 |
| Nonradix periodic | 73.698 | 75.870 | 576 | 576 |

Max field difference 5.985e-17; max absolute residual 5.598e-10 /s.
Small timing differences are not robust evidence of a speedup. Two controls
show overhead. Geometry cache is instance-local and contains only period
lists. Dense velocity and marker storage, full pressure reconstruction,
transient quotient arrays, and global divergence checks remain. No measured
peak memory or Android/game benchmark. Rotational/reflection reductions,
vector orbits, adaptive aggregation and dynamic topology are not qualified.
Experimental 3D only; no Origins vendor update or stable release certification.
