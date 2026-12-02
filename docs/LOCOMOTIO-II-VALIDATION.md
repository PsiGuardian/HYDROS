# LOCOMOTIO II — measured validation and open convergence gate

Source: 1e4e961684e4323914577fd2851a07b0e9e2f739. Native Node suite: [418/418 passed, zero failures or skips](https://github.com/PsiGuardian/HYDROS/actions/runs/46847641482), total test duration 25000.583586 ms (not a locomotion benchmark). Numerical runs below were separately executed from the published source modules in an isolated JS runtime; no hardware latency or throughput claim.

| Experiment | Sample / witness samples | Completed steps | Simulated s | Longitudinal m | Lateral m | Debited J | Terminal state |
|---|---|---:|---:|---:|---:|---:|---|
| Baseline | 4 ms / 2 | 4 | 0.740 | 0.0923649889 | 0.0381225117 | 10.640453 | Running, unload |
| Frictionless control | 4 ms / 2 | 1 | 0.692 | -6.2161e-17 | -1.6191e-16 | 3.804185 | Stalled, lift |
| Longer baseline | 4 ms / 2 | 8 | 1.604 | 0.1669453792 | 0.0037321879 | 21.481787 | Running, unload |
| Temporal refinement | 2 ms / 4 | 3 | 1.214 | 0.0908869755 | 0.0425307206 | 9.615751 | Stalled, advance |

Reproduce with Node from repository root:

```js
import {runEventFixture} from './examples/locomotio-event-fixture.js';
for (const [options,goal,cap] of [
  [{},4,1000],
  [{floorFriction:0},4,185],
  [{},8,1000],
  [{sampleS:.002,holdSamples:4,maxPhaseSamples:240},4,1200]
]) console.log(JSON.stringify(runEventFixture(options,goal,cap).report));
```

All four runs had maximum per-sample linear momentum residual below 8e-15 kg m/s and absolute energy bookkeeping closure below 1.3e-14 J. These are floating-point ledger checks, not physical accuracy bounds. The refinement preserves 8 ms consecutive witness duration and 480 ms phase timeout; native actuationSteps=2 is retained, so both feedback and mechanics sampling change. It fails the four-step goal despite small ledger residuals. Convergence, sustained direction, exact periodic motion and general recovery are not established. The eight-step run is only a longer finite reference, not a proof of endurance. Differences in lateral endpoint displacement are not evidence of controlled steering. With zero friction the controller stalls; this is a negative control, not a successful second gait.

LOC-04 is demonstrated only in the bounded baseline configuration. LOC-08 remains open. Next scientific work: robust contact-event hysteresis and forward-progress feedback, phase failure recovery, independent refinements of feedback and solver steps, lateral/heading control, then non-flat terrain tests. No stable version promotion, no consumer migration, no new material or physiological authority.
