# ACCELERATOR — measured qualification and remaining gates

Source: 620f60ac4cf7d86bf2b10856f1e4791d4c0138a2. [Dedicated qualification](https://github.com/PsiGuardian/HYDROS/actions/runs/46862587384) passed build, 5/5 WASM/SIMD/worker tests and benchmark. Native regression after final benchmark publication: [run 46862587510](https://github.com/PsiGuardian/HYDROS/actions/runs/46862587510). Previous native source [447/447 tests passed](https://github.com/PsiGuardian/HYDROS/actions/runs/46862131447), including both new accelerator tests. Earlier physical/COMPILER/STABILITAS/EFFICIENTIA benchmarks passed.

## Same-run comparison
Linux x64, AMD EPYC 9V74, Node 22.23.5. Ten samples per mode after four warmups per mode, interleaved order. Each sample advances 4 ms with the same initial world, same 48-iteration budget, same solver subdivisions and native constraints. Both use NUCLEUS SIMD. State equality checked every measured call; constraint reports compared before measurement.

| Five-body chains | NUCLEUS ms | ACCELERATOR ms | CPU ms baseline / accelerated | Speedup |
|---:|---:|---:|---:|---:|
| 1 | 12.702387 | 7.481786 | 23.1585 / 15.8417 | 1.698 |
| 2 | 18.257134 | 9.075024 | 25.7584 / 9.8990 | 2.012 |
| 4 | 31.560942 | 17.718196 | 41.1881 / 23.2420 | 1.781 |
| 8 | 64.839973 | 36.677798 | 80.2788 / 45.1640 | 1.768 |

Eight-chain diagnostic profile: four native substeps, stage timers collected separately from benchmark. Single diagnostic sample, not average timings.

| Stage | Baseline ms | Accelerated ms |
|---|---:|---:|
| Schedule/swept geometry | 14.973363 | 2.563879 |
| Flight | 1.739591 | 1.464782 |
| Contacts | 18.205381 | 6.923389 |
| Warm start | 2.481136 | 2.211783 |
| Rows | 1.126368 | 1.025959 |
| Iterations | 6.226374 | 5.551289 |
| Telemetry | 1.362870 | 1.435119 |
| Projection | 16.586989 | 4.137493 |

Stage boundaries include their existing associated bookkeeping; timing overhead and runtime noise remain. 18452 orientation-axis cache hits, 8 compiled broad-phase scans, 4 batched flight calls, 230144 direct packed bytes over four substeps; two extra bulk transfers avoided for those bytes (460288 bytes of baseline round-trip copying). No reduction of native row iteration budget. Final process RSS in eight-chain benchmark 146575360 bytes, cumulative process max RSS 159172 KiB; not isolated per-mode peaks.

## Shared worker experiment
Four Node workers, JS packed solver in both modes, eight chains, five samples after three warmups. State equality checked. Copied path 48.636478 ms elapsed/sample, 94.0488 ms CPU, 467456 counted per-island copied/merged bytes; shared path 50.320911 ms elapsed, 104.727 ms CPU, zero counted per-island numeric copies, 230144 shared bytes. Worker message metadata and row indices still transferred. No speed benefit demonstrated: shared elapsed increases 3.46%. Final process-wide RSS 214052864 vs 220905472 bytes. Do not equate no-copy numeric buffers with zero allocation or zero IPC cost. Parallel WASM remains separate, copy-based, with native fallback for active grips.

## Complete gait and real-time gate
209 samples, four completed steps, 0.836 physical seconds. Both modes finish with identical complete snapshot, debit 14155993 microjoules.
- NUCLEUS SIMD: 2705.416415 ms elapsed / 3159.533 ms CPU.
- ACCELERATOR SIMD: 1537.002617 ms elapsed / 1899.430 ms CPU.
- Speedup 1.760x, elapsed reduction 43.19%; real-time factor 0.543916 (physical duration / wall duration), still 1.8385x slower than real time. At least that additional same-fixture speedup would be necessary to reach the wall-clock gate. No claim for mobile, general anatomy or civilisations.
- Final RSS 168218624 vs 169967616 bytes, process-wide not isolated peaks.

## Scope of the eight tasks
ACC-01 stage profiling measured; ACC-02 private scratch reuse and direct module memory, not authoritative persistent native state across transactions; ACC-03 compiled broad-phase scan, SAT/manifolds/CCD remain JS; ACC-04 compiled translation/quaternion multiplication, native trig/normalization and checks; ACC-05 extra numerical transfers removed, public JSON validation/serialization retained; ACC-06 point/hinge grip rows with native reactions/caps and kinetic delta, JS fallback for unsupported binaries and worker mode; ACC-07 shared-buffer Node JS workers verified, no demonstrated speedup, shared WASM/browser orchestration open; ACC-08 complete four-step gait and 1/2/4/8-chain single-sample qualification, real-time not reached, caps retained (32 joints/contractions, 128 bodies). No stable version promotion; HYDROS 1.1.1 remains official.

## Reproduction
```sh
npm run build:nucleus
npm run test:nucleus-wasm
npm run benchmark:accelerator
```

Next measured targets: native SAT and manifold construction, projection and repeated geometry preparation; persistent validated private frames with exact invalidation; independently timed outer validation/observations and transaction serialization; actual real-time gate before increasing topology caps. No arbitrary tolerance relaxation.
