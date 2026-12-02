# COMPILATOR — measured validation and remaining gates

Source of numerical benchmarks: c9830cc5b6f3c9134805b9e149036eae1ff3eaa3. Historical structural compiler benchmark and test suite restored byte-for-byte; new rigid benchmark and tests have separate filenames. Final source validation: [Native tests](https://github.com/PsiGuardian/HYDROS/actions/runs/46858426351).

## Exact arithmetic modes
[Microbenchmark](https://github.com/PsiGuardian/HYDROS/actions/runs/46857680431), Linux x64 Node 22.23.5 Intel Xeon Platinum 8370C: 30 identical initial samples per mode after five warmups.

| Mode | Mean elapsed ms | Mean CPU ms |
|---|---:|---:|
| EFFICIENTIA reference | 44.859854 | 53.791333 |
| Scalar | 29.455206 | 50.079667 |
| WebAssembly dot3 | 26.665155 | 32.393833 |

Work count 7968 unchanged. 92 compiled directional rows in the two actuation slices. State equality checked. WebAssembly covers only ordered f64 dot3. Fixed direction effective mass caching and scalar inverse inertia shared with scalar mode.

## Population and complete gait
[Benchmark](https://github.com/PsiGuardian/HYDROS/actions/runs/46858206377), Linux x64 Node 22.23.5 AMD EPYC 9V74. Each population sample advances 4 ms with five repetitions after two warmups.

| Chains | Reference ms | Scalar ms | WASM ms | Warm+residual ms |
|---:|---:|---:|---:|---:|
| 1 | 54.635226 | 35.666996 | 45.477826 | 46.191372 |
| 2 | 103.313622 | 63.322663 | 65.512126 | 80.479202 |
| 4 | 201.609607 | 127.796782 | 127.336418 | 158.774224 |
| 8 | 404.340125 | 251.439251 | 253.068037 | 318.393480 |

Exact modes match native state/report excluding execution/work. Approximate modes also matched here because zero joint warm guesses were admitted and zero islands stopped by residual. This is a negative optimization result on active chains, not a general equivalence proof. Work count at 8 chains rises from 64588 to 165068 with warm/residual checks. Independent ledgers sum to 115536 microjoules; floating-point energy bookkeeping closure approximately -7.64e-14 J, not a bound on physical error.

Full gait: 209 samples, four steps, 0.836 s simulated, final JSON identity. Reference 12434.771 ms / CPU 13205.530 ms; scalar 7721.943 ms / CPU 7917.509 ms; WASM 7810.909 ms / CPU 7997.428 ms. Scalar speedup 1.6103x vs same-run EFFICIENTIA reference; still 9.24x slower than real time. Process RSS at final sample 187068416 / 187068416 / 184188928 bytes respectively; cumulative max RSS 193168 KiB. No isolated peak or physical mobile device measurements. Do not combine speedups from different hardware/runs.

## Scope and next work
CMP-01 compact scratch, not packed full state. CMP-02 fixed directional row compilation, not full block Jacobians. CMP-03 fixed normal and joint axis effective mass reuse. CMP-04 bounded within-step joint warm guesses, no durable inter-step cache. CMP-05 scalar arithmetic and scratch reuse, allocations remain. CMP-06 residual criteria tested on simple contact, no useful active-chain early exit in benchmark. CMP-07 WASM dot primitive, not complete native kernel. CMP-08 finite population single-sample and one complete four-step gait, not full population endurance. No new stable release; HYDROS 1.1.1 remains official. Next priority is full data-oriented kernel for coupled constraints with differential validation, not unconditional tolerance relaxation.

Reproduce: npm run benchmark:rigid-compiler. Historical npm run benchmark:compiler retained.
