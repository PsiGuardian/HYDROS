# HYDROS 0.6.1 — ACCELERATION

## Goal and scope

Research patch between STRUCTURE and TRANSFORMATION. Keep the 0.6.0 discrete mechanical model and v1 snapshot schema. A thousandfold acceleration of arbitrary moving, coupled and breaking structures has **not** been demonstrated. The reference implementation is preserved verbatim in `reference/structure-0.6.0.js` solely for differential testing, not as a second physical authority. No new physics laws, no artificial sleep tolerance and no change of resolution. MATTER, MECHANICS, FLUIDS, THERMOS and MATERIALS are unchanged.

## Exact optimizations in the current discrete model

1. Force evaluation q(x, loads, brokenAt) does not depend on velocities or time (other than the stored fracture timestamp). A Verlet step evaluates q at the new positions, which is exactly the q needed at the beginning of the next substep. Keep this evaluation privately, invalidate after a fracture or load change. Recompute on restoration. `assert()` still performs independent validation.
2. Replace generic per-vector array mapping and finite-value enumeration with direct arithmetic and checks. Keep arithmetic order, Math.hypot, damping, force summation order, event tests and all step/work budgets.
3. Exact stationary state: for every free node, velocity is +0, net force is exactly zero, and coordinates contain no negative zero. Relevant ledgers cannot be negative zero. Fixed nodes are already constrained; no pending external events are stored in the solver. At a previously validated state with constant loads and topology, the mechanical variables and energy ledgers are unchanged by every admissible substep. Only time and steps need updating. Preserve the original floating-point clock recurrence and the same logical budget; do not jump across scheduled external interventions. This is a fixed point of the discrete solver, not a physical approximation of near-equilibrium. A moving or unbalanced state uses the complete solver. Any call to `setLoad` recomputes q. The certificate is reevaluated on each call.
4. `advance(duration, options)` is a new v1 command and direct API. Same integration and atomic validation as `step`, but returns only `{schemaVersion,time,steps}`. The complete detached report is available on request. Output reduction is not the same as an equal-workload solver acceleration.
5. `StructureEnsemble` shares **identical independent local-frame histories** by explicit fork, not by comparing approximate geometries. Each named instance maps to a private representative. A per-instance load branches the state before mutation; batch advancement stages all representative states before committing. A unique state is evaluated once per batch. No automatic merging, no cross-instance interactions, no stock or material creation, no claim of general multi-body coupling. The host must allocate matter, map frames, resolve interactions and stop using independent sharing when the premise fails. The optional helper is local JS only; individual snapshots can be obtained, but a compact ensemble checkpoint/restore protocol is not implemented.

```js
import {HydrosStructure, StructureEnsemble} from './index.js';
const config = {
  nodes: [{position:[0,0,0],mass:1,fixed:true},
          {position:[1,0,0],mass:1,displacement:[0,.1,0]}],
  bars: [{a:0,b:1,young:100,area:1}]
};
const s = new HydrosStructure(config);
s.advance(.02); // no full diagnostic report
console.log(s.report());
const e = new StructureEnsemble();
e.create('object-a', config);
e.fork('object-b', 'object-a'); // distinct host-owned identity, same numerical history
e.advanceAll(.02);
e.setLoad('object-b', 1, [1,0,0]); // independent branch
e.advanceAll(.02);
console.log(e.summary(), e.report('object-b'));
```

## Results

`npm test` succeeded: 105 tests (99 existing plus 6 differential and sharing tests). The expected global version assertion is updated. The five historical lab scenarios were compared at each of 80 consecutive calls, with intervening load changes and restoration: 400 intermediate comparisons of full reports and snapshots, using strict deep equality. Other tests cover static reactions, signed zeros, contact, budgets, atomic failures and independent branching. These are finite checks on Node 22.16.0, not a proof of all inputs or all JS platforms.

Run `npm run benchmark:acceleration`. Raw results in `results/acceleration/benchmark.json`. Dynamic and stationary chain tests retain the previous 50 calls of .01 s and final full report. Medians of three timed runs after one warm-up per case. Full report comparisons retain the same output schedule; advance comparisons defer intermediate reports. The separate 4 s stationary chain test makes one identical API call per engine; timing is a single measurement. The ensemble test measures 1024 independent instances of a moving 16-node chain against the optimized implementation; setup and all detailed reports are timed separately. Every final report and snapshot is checked with `assert.deepEqual`. No extrapolation of one instance's measured time to all instances.

| Dynamic chain, 512 nodes | Time (ms) | Speedup |
|---|---:|---:|
| Reference, 50 calls + report | 1165.265 | 1 |
| Optimized, same outputs | 630.523 | 1.848 |
| Optimized, intermediate reports deferred | 419.081 | 2.781 |

Stationary 512-node chain, 4 s and 1000 logical substeps: 3187.538 ms vs 2.128 ms, 1497.670x with identical final report and snapshot. This is conditional on exact equilibrium, and the timing is not a robust percentile. At 50 observation calls on a stationary 512-node chain, full-report speedup is 7.688x and deferred speedup is 105.167x. Output materialization matters.

Independent moving copies (1024, each 16 nodes, .2 s): 2564.038 ms for independent optimized computations versus 5.287 ms for sharing (484.961x). With all reports materialized, 26.764x. All setup, snapshot comparisons, and report allocation costs are disclosed separately in JSON. No tests on Android or browser performed in this patch.

## Research direction: causal factorization (proposed, not implemented)

Represent a simulation as a dependency graph of local interactions (bars, hinges, explicit contact pairs, planes). Track exactly which input arguments of each interaction changed, cache its potential/force/stiffness contribution, and recompute only affected nodes by summing contributions in the original order. Exact equality, not tolerance, is the first acceptance condition. Preserve the global timestep reduction, event ordering, fracture effects and work/energy ledgers. A Verlet update has two force evaluations; its discrete dependency cone grows by the corresponding graph neighborhoods. Physical contact candidates must not be pruned without a conservative geometric certificate. Even for a local perturbation, its cone may eventually cover the whole structure. No promised speedup for chaotic, dense or fully active systems.

Further steps, separately labeled approximations if appropriate: exact analytical/affine propagators in proven invariant regimes, fast powers of discrete update operators (rounding differs), local time integration, hierarchical reduction with error estimators, contact broad-phase certificates, bounded adaptive refinement and GPU/compiled kernels. Each approximate method must specify a tolerance, an admissibility domain, an event-detection bound, rollback/refinement and comparison against reference; never call a tolerance-based reduced trajectory bitwise identical. HYDROS can share computational state, not mass. ZETA/MORPHOS/ARKHÉ remain unchanged. The physical resolution must not depend solely on visibility to the player.

The worst-case cost of materializing N distinct outputs is at least proportional to N; in densely coupled nonlinear dynamics no general 1000x guarantee follows. For an open world the scalable objective is to pay for distinct active transitions rather than entities × global ticks, while retaining full fidelity when the state warrants it.

**Update 0.6.2:** the local dependency-cache proposal above is now implemented and measured; see [CAUSALITY.md](CAUSALITY.md). Historical 0.6.1 results in this document remain historical.
