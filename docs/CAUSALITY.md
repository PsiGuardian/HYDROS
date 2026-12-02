# HYDROS 0.6.2 — CAUSALITY

## Scope

Exact incremental computation of the existing discrete STRUCTURE v1 laws. No changes to the constitutive laws, global Verlet time discretization, contact candidate set, fracture ordering, physical budgets or snapshot schema. Reference implementations 0.6.0 and 0.6.1 are preserved for differential tests only. No inventory or physical coupling to other engines.

## Dependency graph and invalidation

`structure-causality.js` compiles an ordered incidence graph once from immutable configuration. An interaction is one axial bar, hinge, explicit sphere pair or plane participant. A bar depends on its two position vectors and its fracture timestamp; a hinge on three vectors and two adjacent fracture flags; a contact on its participants' positions. Node external force depends on load, mass and gravity. Velocity does not enter these local potential forces. Global drift/stability restrictions still use the current velocities and forces.

A local record holds force contributions (null means no addition), stiffness contributions and the diagnostic potential/stress/contact fields. Inputs are compared componentwise with `Object.is`, including signed zero; the fracture dependency index catches fracture even with unchanged geometry. If `D` is the set of changed positions, `B` the changed fracture indices and `L` changed loads, dirty interactions are `I(D) ∪ J(B)`. Dirty nodes are `L ∪ participants(dirty interactions)`. The code recomputes these interactions, then reconstructs affected nodal sums **in the original global ordering**. It never uses `new_sum = old_sum - old_force + new_force`, which could accumulate different rounding errors. Inactive interactions do not contribute a spurious signed zero. Contact reports retain the exact reference order. For an unchanged broken bar its current reported length still depends on both positions.

The local records are not publicly mutable; speculative steps create fresh containers and new records for changed interactions only. Position/load vectors are replaced, not mutated. Fracture timestamps are copied. The committed cache and last-call metrics are only replaced after validation, including a complete valid clock, ledgers and state. No persistent cache in snapshot; restore rebuilds it. `assert()` computes a separate full force evaluation, compares all physical fields including signed zero, and runs invariants. Budget cost remains that of the original solver even when arithmetic is reused.

Dense fallback: if over half the node positions change or over 60% of the interactions are dirty, use the historical complete traversal; discard local records. When activity subsides, rebuild from the current state. These thresholds are engineering choices, not physical thresholds and do not affect the integration result. A zero-motion node may skip damping/drift/kick arithmetic only under exact +0 velocity and relevant zero-force conditions; drift also requires no -0 coordinate or -0 work ledger, and damping skips only if its ledger is not -0. The second kick independently tests the *new* force. No sleep tolerance. The whole-world fixed-point shortcut of 0.6.1 still applies first.

The local interaction calculations scale with dirty interactions plus the ordered incidence lists of dirty nodes. However, metadata scans, array copies, global timestep reductions, drift loops, fracture scans, validation and output are not eliminated. Total time is not proven to be O(active graph). The discrete dependency cone may eventually cover the whole graph. Contacts remain explicitly listed; no unlisted collision discovery or continuous collision detection is introduced. No local time stepping yet.

## API

```js
import {HydrosStructure} from './index.js';
import {causalChain} from './lab/causality-scenarios.js'; // fixture only
const world = new HydrosStructure(causalChain(512, 'local'));
world.advance(.1);
console.log(world.causalReport());
console.log(world.assert());
```

`causalReport()` is a detached, nonphysical diagnostic, also command `causalReport` on the existing STRUCTURE v1 protocol/Worker. `graph` reports nodes, interactions, bar/hinge/pair/plane participant counts and maximum incidence degree. `last` contains counts for the last successful `step`, `advance` or `setLoad`; zero immediately after construction/restore. `possibleInteractions = recomputedInteractions + reusedInteractions`, counting each force evaluation (including fracture reevaluation, excluding full stationary shortcut). `possibleNodes` counts nodal assembly slots across those evaluations. `rebuiltNodes` is the count actually assembled. `possibleDrifts` and `skippedDrifts` refer to free-node drift opportunities in nonstationary substeps, not the full-world stationary skip. `cached` indicates local records available. Reports are intentionally outside snapshots, so diagnostics can differ after restoration while physical trajectories remain identical. Failed calls leave metrics intact.

## Numerical validation

`npm test`: 116 tests (105 historical, 11 new). New tests cover connected propagation, independent islands, load-only invalidation, dense fallback and cache rebuilding, signed zeros and v1 restoration, failure atomicity, hinge invalidation at fracture, contact ordering, 90 intermediate comparisons against 0.6.0, whole-world stationarity and public command. Historical 400 intermediate comparisons against 0.6.0 remain. Full physical reports and snapshots use strict deep equality; independent cold audits are performed in the new tests. This is finite differential testing on Node 22.16.0, not a formal proof for all inputs/platforms.

`npm run benchmark:causality`: 3 regimes × 2 sizes × 2 report schedules, one warmup and three paired timed runs per case, alternating execution order. Setup measured separately; one final report after one .5 s advance, or 50 .01 s full-report steps plus final report. Every paired result is checked for exact equality. Work counters are measured in a separate identical run. Raw times and counts are in `results/causality/benchmark.json`. No speedup is assumed merely from operation counts.

| 512 nodes, final report only | 0.6.1 ms | 0.6.2 ms | Speedup | Reused interactions |
|---|---:|---:|---:|---:|
| Connected chain, tip displaced | 263.36 | 112.36 | 2.34 | 78.32% |
| 32 independent 16-node islands, one disturbed | 192.69 | 31.16 | 6.18 | 96.94% |
| Dense alternating displacements | 230.34 | 231.37 | 1.00 | 0% |

Same workload with 50 intermediate reports: 1.31x, 1.77x and approximately 1.00x respectively. Dense fallback may be slightly slower. These timings are host-specific (Intel Xeon Platinum 8573C, Node 22.16.0), not mobile measurements. The 512-node islands case skips 58,167 of 60,000 free-node drift opportunities; 3,547 of 116,000 possible interaction evaluations are actually performed. A 32.7x reduction of interaction evaluation count is not a 32.7x total runtime gain. No thousandfold general dynamic speedup.

Laboratory `lab/causality.html` uses the real STRUCTURE Worker, displays positions differing from initial reference and actual work counters, allows stepping and a cold audit. JS syntax and underlying fixtures/protocol tested; browser interaction not validated. No Lean certificate or smartphone benchmark. Other frameworks and physical modules remain unchanged.

## Next: ANALYTIC 0.6.3

Detect exact invariant low-dimensional regimes and derive direct propagators with event exclusion. Distinguish mathematical solutions from bitwise reproduction of discrete trajectories. Do not silently substitute an approximation for the reference. Require an admissibility certificate, checked event interval and fallback; preserve explicit energy accounting. MULTISCALE and COMPILER follow before TRANSFORMATION.
