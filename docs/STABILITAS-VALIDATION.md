# STABILITAS — validation report and remaining gates

Source of flat/steering results: 3426f5c6caf6a1ce353cb262ba05d574ceb7d7e6. Native [427/427 tests, zero skips or failures](https://github.com/PsiGuardian/HYDROS/actions/runs/46852279206). Dedicated [benchmark](https://github.com/PsiGuardian/HYDROS/actions/runs/46852279191): Node 22.23.5, Linux x64, Intel Xeon 6975P-C. Earlier terrain-support/physical benchmark [passed](https://github.com/PsiGuardian/HYDROS/actions/runs/46851169567). Ramp source 6a07071f9c0172f74d1c1a7178987602a940e9cc; [native validation run](https://github.com/PsiGuardian/HYDROS/actions/runs/46852685213). Ramp values below from isolated source-module preflight, not a measured wall-clock benchmark.

| Experiment | Feedback ms / native actuation slices | Steps | Simulated s | Forward m | Final lateral m | Debit J |
|---|---|---:|---:|---:|---:|---:|
| Flat four-step | 4 / 2 | 4 | .836 | .09592717 | .05636964 | 14.155994 |
| Feedback refinement | 2 / 2 | 4 | .822 | .08503768 | .04702905 | 12.109072 |
| Mechanics-only refinement | 4 / 4 | 4 | .840 | .09379872 | .04110847 | 12.364243 |
| Flat eight-step | 4 / 2 | 8 | 1.532 | .19444559 | .07752783 | 26.507123 |
| Steering eight-step | 4 / 2 | 8 | 1.572 | .20783916 | .03464888 | 29.786315 |
| Uphill .04 rad | 4 / 2 | 4 | .852 | .09629642 | .03518942 | 13.997450 |

Four-step baseline and ramp numerical values from source preflight; flat eight-step, steering, and both refinements from dedicated native benchmark. Same nominal 8 ms consecutive witness duration and 480 ms phase timeout for refinement. Mechanics-only refinement preserves feedback period, doubles actuation slices. Forward endpoint difference relative to 4 ms baseline: 11.35% for feedback refinement, 2.22% for mechanics-only. Events and trajectories still differ. The successful cases are not a convergence proof.

Steering reduces max lateral offset from .0781208933 m to .0430858598 m and terminal offset from .0775278296 m to .0346488829 m; peak heading magnitude .1134406732 rad to .0847295809 rad. Work per forward metre rises from 136.32154 to 143.31426 J/m. Gains tuned to this mechanism; no out-of-sample validation. Recovery test deliberately interrupts the initial support stage by phase timeout, restores double support, and resumes unload without counting a step. Recovery after actual fall, mid-air collision or solver refusal remains open.

## Performance
Feedback only, four tracks on identical initial state, 200 calls after 20 warmups, exact JSON equivalence. Mean elapsed per four-track calculation: individual .62086653 ms, batch .185919935 ms (3.34x); CPU .869715 vs .35742 ms. This is not a full-solver speedup. Eight-step flat run elapsed 23225.676 ms / physical 1532 ms, about 15.16x slower than real time. Process RSS 156921856 bytes (not peak/incremental memory). Steering 24176.382 ms / 1572 ms. No mobile benchmark. Dense contact iterations, repeated admission/validation, state copies and general collision remain optimization targets; profiling is required before claiming their relative costs.

## Reproduction
`npm run benchmark:stabilitas` includes the flat/steering and independent refinements. For ramp:
```js
import {runStabilitasFixture} from './examples/stabilitas-fixture.js';
console.log(runStabilitasFixture({rampRad:.04},4).report);
```
All mechanical balances are floating-point diagnostics; not exact physical conservation certificates. No new stable release. No material transaction binding for locomotion controller. 
STA-01 hysteresis implemented; STA-02/03 bounded steering shown on a single fixture; STA-04 interrupted support recovery demonstrated; STA-05 convergence incomplete; STA-06 planar ramp and terrain observation only, no obstacle traversal or slope transitions; STA-07 finite eight-step energy accounting, no long-term endurance; STA-08 feedback batch speedup, whole world remains too expensive.
