# NUCLEUS — measured validation and residual gates

Native source of first complete WASM benchmark: eeed61edc499f49dda9149f43e1050adc432f185. [445/445 native tests passed](https://github.com/PsiGuardian/HYDROS/actions/runs/46859907267), [WASM/SIMD build, differential test and benchmarks passed](https://github.com/PsiGuardian/HYDROS/actions/runs/46859907353). Baseline COMPILATOR with historical tests restored: [442/442](https://github.com/PsiGuardian/HYDROS/actions/runs/46858664725).

## Serial population experiment
Linux x64, AMD EPYC 9V74, Node 22.23.5. Ten samples from identical initial state after three warmups. Each sample advances 4 ms. All modes use the same native admission, same fixed iteration budget and no exactSleep, residual stopping or joint warm guesses.

| Five-body chains | COMPILATOR scalar ms | Packed JS ms | Packed block JS ms | WASM ms | SIMD ms | Max packed bytes |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 35.004165 | 37.265429 | 41.330138 | 11.268625 | 9.277784 | 7648 |
| 2 | 66.754987 | 69.565703 | 75.703189 | 17.581084 | 17.012430 | 15168 |
| 4 | 124.202877 | 143.021008 | 156.469609 | 35.017463 | 32.486475 | 30208 |
| 8 | 251.180736 | 265.471238 | 287.785950 | 65.771920 | 64.179053 | 60288 |

SIMD 3.91x faster than COMPILATOR scalar for eight chains in this run; actual runtime still 16.04x simulated duration. CPU/sample at eight chains 258.1331 / 282.0767 / 313.1552 / 77.5614 / 70.8992 ms respectively. Final process RSS 183009280 / 186712064 / 200695808 / 199643136 / 199737344 bytes. Packed bytes are private numeric arrays only, not process memory. Directional modes agree within 8.15e-20 m position and 5.57e-17 m/s velocity for these single samples; actuator debit identical. No global error bound.

## Full gait
Same source and hardware. Four steps, 209 samples and 0.836 s physical time for all directional modes. COMPILATOR scalar 8068.250981 ms wall / 8620.819 ms CPU; NUCLEUS WASM 2688.684885 ms / 2808.441 ms; SIMD 2676.751662 ms / 2832.605 ms. Speedup 3.014x, still 3.20x slower than real time. Final WASM/SIMD max difference vs COMPILATOR: position 4.592e-15 m, velocity 1.929e-14 m/s, orientation 8.084e-15 rad, angular momentum 1.885e-15 kg m2/s; 1 microjoule actuator debit difference. Same terminal gait phase, same step count, not bitwise reference equivalence. WASM and SIMD observations match one another on this run. Block JS mode completes four steps in 211 samples (0.844 s), 9524.907465 ms elapsed, final COM forward 0.0947372895 m vs reference 0.0959271677 m. The final poses differ by up to 0.003425 m at different physical times; this is not a same-time convergence comparison. Block mode is slower and remains optional.

## Parallel execution
Node worker pool uses actual current connected components. Initial [parallel test](https://github.com/PsiGuardian/HYDROS/actions/runs/46860197746) confirmed state equality and equal debit, but failed a telemetry assertion that incorrectly assumed two dispatches per actuation slice rather than per native substep. Corrected in de19ed08d99a66938f88435dac8bf766b0fff0d9. [Corrected native build, parallel test and benchmark](https://github.com/PsiGuardian/HYDROS/actions/runs/46860479823). Do not infer speedup merely from worker count.

## Usage
```sh
npm run build:nucleus
npm run test:nucleus-wasm
npm run benchmark:nucleus
```
Requires Node >=20, clang and wasm-ld only for optional build. Native default JS unchanged. Build outputs manifest with SHA-256. CI artifacts contain compiled kernels; use only trusted source/build. Example Node integration:
```js
import {readFileSync} from 'node:fs';
import {installNucleusWasm,cinematicaPort} from './index.js';
installNucleusWasm('nucleus-simd',readFileSync('.nucleus-build/simd.wasm'));
const result=cinematicaPort.step(state,{...options,kernel:'nucleus-simd',islands:false,exactSleep:false,jointWarm:false,residual:null});
```
For workers, import createNucleusWorkerPool from nucleus-node.js, create a pool with trusted scalar or SIMD bytes, use kernel:'nucleus-parallel' with same execution flags, close the pool. Browser support is serial only. No runtime network fetch.

## Residual gates
NUC-01/02 private SoA state for iteration only, not all geometry/flight/matter; NUC-03 compiled 3x3 response blocks, not all Jacobian blocks across bodies; NUC-04 separate projected linear/angular block correction, no globally coupled solve; NUC-05 complete admitted directional contact/joint iteration in WASM, native admission and telemetry unchanged, active grip rows refused; NUC-06 limited f64 SIMD vectorization, no cross-organism SIMD scheduling; NUC-07 Node synchronous worker experiment only; NUC-08 finite single-sample population through eight chains, one complete gait, not multi-organism gait endurance. Current CINEMATICA admission caps 32 joints/contractions and 128 bodies; do not silently raise. No mobile benchmark, no global convergence proof, no native material transaction binding for locomotion. No stable promotion: HYDROS 1.1.1 remains official.
