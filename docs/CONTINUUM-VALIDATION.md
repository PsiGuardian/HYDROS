# CONTINUUM — qualification and residual gates

Source 7c7b22669bb39cc99cc7fb981037539a82461008. [Dedicated qualification](https://github.com/PsiGuardian/HYDROS/actions/runs/46864838585) succeeded: build, 8/8 WASM/SIMD/worker tests, population and gait benchmarks. Native suite [448/448 passed on preceding source](https://github.com/PsiGuardian/HYDROS/actions/runs/46864355757). [Final native run](https://github.com/PsiGuardian/HYDROS/actions/runs/46864838623).

## Same-run performance
Node 22.23.5, Linux x64, AMD EPYC 7763. Each population sample advances 4 ms with the same original native states and iteration settings. Ten calls per mode, interleaved after three warmups. Native state equality checked for every sample; constraint reports compared initially. Both sequential modes use SIMD and ACCELERATOR; CONTINUUM adds geometry kernels and persistent primitive cache.

| Chains | ACCELERATOR ms | CONTINUUM ms | CPU ms baseline / continuum | Speedup |
|---:|---:|---:|---:|---:|
| 1 | 10.441251 | 8.948348 | 21.3250 / 16.0391 | 1.167 |
| 2 | 15.556718 | 13.284560 | 30.6638 / 19.6369 | 1.171 |
| 4 | 25.320297 | 24.201044 | 42.4429 / 45.4474 | 1.046 |
| 8 | 44.315755 | 40.862140 | 59.3457 / 57.2956 | 1.085 |

Eight-chain diagnostic: 576 compiled SAT evaluations, 192 clipped faces, 192 projection calls; 356 persistent world-axis hits and 560 principal moment hits. Contacts 8.817 ms, iterations 7.700 ms, projection 5.748 ms, schedule 3.046 ms, warm start 3.970 ms, flight 2.613 ms, row prep 1.847 ms, telemetry 3.037 ms. Single diagnostic profile, not average. Final process RSS 169816064 bytes, cumulative maxRSS 165836 KiB.

## Shared WebAssembly
Four workers, eight chains; ten samples after three warmups. Both use SIMD with ACCELERATOR, compare to same sequential reference. Copied path 48.780588 ms wall / 83.1281 ms CPU, counted numerical copies 467456 bytes. Shared path 46.458611 ms wall / 57.8104 ms CPU, zero per-island copies and 230144 shared bytes accessed per sample (sum over native substeps). Shared reserved memory 67108864 bytes; final process RSS 231837696 / 234835968 bytes. Wall-time reduction 4.76%, CPU reduction 30.46%; modest gain, still slower than serial on this fixture. Metadata, row indices and barriers remain. Shared memory pool uses trusted local binary, disjoint worker stacks, fixed capacity and native transactional rollback on refusal; Node only, no browser or grip-containing compiled worker steps claimed.

## Four-step qualification
Both modes: 209 samples, four steps, 0.836 physical seconds, identical complete snapshots and debit 14155993 microjoules.
- ACCELERATOR: 2166.827976 ms wall, 2690.988 ms CPU.
- CONTINUUM: 1839.306869 ms wall, 2207.286 ms CPU.
- Same-run speedup 1.1781x; elapsed reduction 15.11%; real-time factor 0.454519, still 2.20x slower than real time. Hardware differs from the earlier ACCELERATOR benchmark; do not chain cross-run times.
- Maximum energy bookkeeping closure 1.059e-14 J, maximum momentum residual 8.331e-15 kg m/s on this fixture.

## Prolonged target (16 steps)
Both modes stop at 14 completed steps, 667 samples, 2.668 s of accepted physical time, debit 45636572 microjoules, identical last accepted state. Native refusal: RangeError: HYDROS RIGID: joint axis drift. The 16-step endurance objective failed; benchmark success means correct comparison and reporting, not endurance success. No guards relaxed.
- ACCELERATOR: 6501.451256 ms wall / 6906.721 ms CPU.
- CONTINUUM: 5859.913165 ms wall / 6132.732 ms CPU; 1.1095x faster, 0.455297 real-time factor.
- Same maxima for closure and momentum residual as four-step experiment. These diagnostics are not formal certificates or trajectory error bounds.

## Remaining scope
CON-01 cuboid SAT projections compiled, JS candidate normalization and general convex geometry retained. CON-02 face clipping compiled, reference face selection and edge contacts native. CON-03 sequential per-pair position correction compiled, native accounting and collision admission retained. CON-04/05 bounded private primitive-axis/principal moment cache and exact invalidation; no persistent convex mesh or complete compiled world state. CON-06 redundant observation construction removed, full native validation retained; repeated validation and JSON transactions remain. CON-07 Node shared SIMD memory validated on finite fixture; no browser asynchronous integration or shared compiled grip handling. CON-08 4-step and finite population benchmarks successful; 16-step objective refused after 14 steps, real-time not attained. No mobile measurements or increased capacity: 32 joints/contractions and 128 bodies retained. Stable HYDROS 1.1.1 unchanged.

Next priority: diagnose native joint axis drift at the fifteenth step; develop reciprocal axis-error stabilization with explicit bounded mechanical work/reactions, differential convergence and endurance tests before widening topology limits. Optimize batched geometry inputs and transaction validation without relaxing guards.

Reproduce: npm run build:nucleus; npm run test:nucleus-wasm; npm run benchmark:continuum.
