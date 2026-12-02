# EFFICIENTIA — measured validation and residual gates

Native source: a2c2f9e3cf5b3abd2f3b193c053f1189e25d4401. The preceding compiled-topology/refinement commit passed [436 native tests, zero failures or skips](https://github.com/PsiGuardian/HYDROS/actions/runs/46854750599). Final execution integration native suite: [run 46855001149](https://github.com/PsiGuardian/HYDROS/actions/runs/46855001149). Final [full-gait benchmark passed](https://github.com/PsiGuardian/HYDROS/actions/runs/46855000992).

## Invariant frame cache and profile
[Benchmark 46854131166](https://github.com/PsiGuardian/HYDROS/actions/runs/46854131166), Linux x64, Node 22.23.5, AMD EPYC 9V45. Thirty calls from identical initial state after five warmups: 48.794851 ms reference / 25.845120 ms compiled (1.888x). CPU 64.12753 / 36.7384 ms; final process RSS 131399680 / 142716928 bytes. Identical work count 7816; 27338 primitive frame hits and 70 misses across two actuation slices. Timed stage profile identifies iterative constraints as dominant for this fixture. Timing metadata is not deterministic replay data.

## Exact fixed-point pass skipping
[Benchmark 46854406546](https://github.com/PsiGuardian/HYDROS/actions/runs/46854406546), Linux x64, Node 22.23.5, Intel Xeon Platinum 8370C. Five calls after two warmups, isolated loaded spheres on a common fixed floor, both modes use frame cache.

| Bodies | Cache-only mean ms | Islands + exact skip ms | Work units without/with skipping |
|---:|---:|---:|---:|
| 8 | 7.497993 | 1.974629 | 1730 / 1066 |
| 32 | 25.170903 | 7.530224 | 7070 / 4414 |
| 64 | 51.958128 | 15.689747 | 14638 / 9326 |

At 64 bodies, 5952 of 6144 scheduled island passes skipped (96.875%). This is exact intra-substep fixed-point detection, not persistent sleeping of bodies; no skipping when state changes, or for islands containing grips. Native graph is rebuilt and interactions remain global. Multi-organism differential fixture contains two independent five-body chains, sharing one floor. No population throughput claim.

## Whole gait
[Benchmark 46855000992](https://github.com/PsiGuardian/HYDROS/actions/runs/46855000992), Linux x64, Node 22.23.5, AMD EPYC 9V74. Both modes start from the same STABILITAS snapshot; 209 samples, four completed steps, physical duration 0.836 s. Final state JSON equality checked.

| Metric | Reference | Optimized |
|---|---:|---:|
| Elapsed ms | 14050.258259 | 7877.509411 |
| CPU ms | 15290.211 | 8437.664 |
| Final RSS bytes | 169902080 | 174505984 |
| Cumulative process max RSS KiB | 174964 | 175720 |
| Work units | 2650632 | 3871912 |
| Skipped passes | 0 | 0 |

Elapsed speedup 1.7836x; optimized runtime still 9.42x physical duration. Work units increase due to island construction and exact state comparisons; no fixed point occurred in this active gait. Optimization cannot be inferred from work counters alone. RSS is process-wide; maxRSS is cumulative within this benchmark process, not isolated per-mode peak. No cross-run hardware comparisons interpreted as speedup.

## EFF-01–08 scope
- Stage instrumentation and primitive invariant cache tested; general convex mesh/tensor persistent compilation still open.
- Process-local verified topology index plan reusable across snapshots with matching ordered identities; no persisted compiled state or bypass of admission.
- Native islands and exact iteration skipping; no persistent loaded-body sleep or parallel execution.
- Endpoint step-doubling estimates with explicit tolerances and atomic rejection; no rigorous global error certificate, convergence guarantee or demonstrated adaptive speedup.
- Two-organism differential experiment; no civilisation-scale or simultaneous full-gait performance measurement.
- Native CPU, elapsed, RSS and cumulative max RSS measurements. Browser/mobile harness supplied at examples/efficientia-mobile.html; no physical mobile device benchmark or browser execution claimed.

Run `npm run benchmark:efficientia` for native measurements. For the browser, serve repository root via `npm run serve` and open `/examples/efficientia-mobile.html`. The latter measures synchronous elapsed time, optional heap estimate and final-state equality for 20 samples. No data leaves the page. No version promotion: HYDROS 1.1.1 remains the official distribution.
