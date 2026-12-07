# HYDROS 1.5.3 — PARSIMONIA VI / ORBITA

Base: bcd67f0800aaf5ec533d41399b2e5c407b6bfff6 (PARSIMONIA V).
CODEX reference: b288c389bd927fb71e5a3d2a111a3909df02c8df (Le-Cartel).

Targeted: `node --test tests/fluids*.test.js tests/vendor-plugin.test.js`:
63 passed, 0 failed (57 historical + 6 new). Version consistency check passed.
Full native campaign not rerun; historical COMPOSITIO failure remains open.

Benchmark: `node examples/fluids-orbita-benchmark.js`, Node.js 22.16.0,
AMD EPYC 9V74, 24³ grid, 8 steps of 0.01 s, five alternating repetitions,
median process CPU ms including construction, simulation, diagnostics and
snapshot. Reference disables only ORBITA. All six scenarios satisfy the
benchmark's same-step-count, field-difference and divergence checks.

| Scenario | Dense ms | ORBITA ms | Cells summed over 8 projections | Max velocity/marker difference |
|---|---:|---:|---:|---:|
| Extruded obstacle | 148.622 | 48.856 | 4608 | 5.56e-17 |
| Slab | 42.018 | 36.602 | 192 | 1.87e-15 |
| Spherical obstacle/current | 195.272 | 194.626 | 110592 | 0 |
| Spherical obstacle/eddy | 168.301 | 176.739 | 110592 | 0 |
| Channel | 85.574 | 37.403 | 4608 | 1.12e-16 |
| Nonradix periodic | 74.791 | 38.195 | 4608 | 3.68e-15 |

The maximum absolute divergence observed for ORBITA was 4.325e-10 /s.
Iteration counts are unchanged in these tests. The non-reducible eddy shows a
5% CPU overhead in this run; small differences are not robust speedups.
No extra persistent numerical arrays, but temporary quotient arrays are built
and full pressure fields reconstructed. Peak memory, Android performance and
end-to-end Origins savings are not measured. Experimental 3D preview only;
no change to the stable 2D model or Origins vendors. No general qualification
of rotational symmetry, conservative adaptive mesh or turbulence closure.
