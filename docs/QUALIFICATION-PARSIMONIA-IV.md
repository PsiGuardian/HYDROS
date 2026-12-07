# HYDROS 1.5.1 — PARSIMONIA I–IV / MEMORIA SPECTRALIS

Native source publication: experimental FLUIDS 3D PROVISORIA and targeted
optimizations, isolated from the unpublished FINALISATIO vehicle candidate.
No Origins vendor update or stable-release certification. The earlier local
1.5.1 vehicle candidate is a different tree and must be rebased and qualified.

Base remote commit: `380b2fa5594dde67411215c45590bcbb81d5ac9d`.
Mathematical reference: Le-Cartel `b288c389bd927fb71e5a3d2a111a3909df02c8df`.
The local source tree tested before adding this qualification note is
`a86f3305880ce4deea4fc87d2c58caa8fc2be823`.

## Native tests

Node.js 22.16.0, AMD EPYC 9V74. `node --test tests/*.test.js`:

| Source | Total | Passed | Failed | Skipped | Duration |
|---|---:|---:|---:|---:|---:|
| PARSIMONIA I–III, isolated on remote base | 800 | 797 | 1 | 2 | 298.14 s |
| PARSIMONIA I–IV, isolated on remote base | 801 | 798 | 1 | 2 | 293.74 s |

Both runs fail the historical RSL-04/05 case (`tests/physical-world.test.js`,
`HYDROS COMPOSITIO: native command limit`). Skipped: CFL and ONT-C02 with
external framework pins. The runs were concurrent; their wall times are not
performance comparisons. No additional failed case was observed. General
qualification remains incomplete. The 50 targeted FLUIDS and vendor-plugin
cases pass. The release version consistency check passes.

## FFT coefficient reuse

`tests/fluids-fft.test.js`: 36 forward/inverse cases, lengths 4–128, strides
1, 2 and 7, with nonzero offset. Both output arrays compare bitwise against
the previous FFT kernel in these cases. No additional persistent coefficient
table. The old kernel is retained only as a test oracle. The 2D zero-divergence
shortcut is also tested by the historical FLUIDS suite.

CPU microbenchmark, five alternating trials after warmup, median process CPU
milliseconds for 20,000 forward/inverse alternating transforms of one line:

| Length | III | IV |
|---:|---:|---:|
| 8 | 4.897 | 2.361 |
| 16 | 9.396 | 4.542 |
| 32 | 19.905 | 9.930 |
| 64 | 40.937 | 18.692 |
| 128 | 96.439 | 44.040 |

These are kernel measurements, not end-to-end game speedups; no mobile claim.
The 3D preview remains limited to periodic cubes and fixed voxel obstacles,
with conservative passive marker transport, not a physical free surface.
Pressure with obstacles, sparse storage, AMR, local clocks, compressibility,
and moving fluid–solid coupling are not qualified. The native source may be
used for experiments; do not activate an unqualified vendor in Origins.
