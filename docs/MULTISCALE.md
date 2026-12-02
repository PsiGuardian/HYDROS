# MULTISCALE 0.6.4 — Independent clocks and conservative event horizons

HYDROS remains a standalone physical authority. This is an opt-in STRUCTURE v1 extension, not a replacement for the historical solvers. No material inventory is changed. All times, forces, energies and positions retain SI units.

## Decomposition

Union-find constructs connected components over all bar endpoints (including broken bars), all explicit sphere-pair endpoints (including inactive contacts), and hinge participants. Shared fixed nodes conservatively join components. A static plane has no degrees of freedom or backreaction, so its independent participants can be distributed across components; original plane index is retained in the inspection report. External loads, gravity and damping are local. Unlisted pairs do not collide in STRUCTURE v1; the host must supply all relevant potential contacts. This is not a broad-phase contact detector.

For this declared graph the continuous equations factor into independent blocks, M_i x_i''=f_i(x_i,v_i). Each block can use its own solver, subject to synchronization at the requested final time. No asynchronous inter-island forces are permitted. Numerical trajectories may differ from global Verlet because the local step sequences differ. Continuous direct solutions also differ from discrete Verlet. No formal error bound for arbitrary contact or fracture trajectories is claimed.

## Public API

```js
import {HydrosStructure,inspectMultiscale,advanceMultiscale} from './index.js';
const snapshot=new HydrosStructure(config).snapshot();
const graph=inspectMultiscale(snapshot,0.5);
const r=advanceMultiscale(snapshot,0.5,{policy:'hybrid',window:0.25});
// Atomically commit r.snapshot after successful return.
console.log(r.work,r.groups,r.report.energy);
```

Policies: `global` uses the original solver for the entire snapshot (same call duration and optional maxStep), `numeric` uses independent local numerical windows, `hybrid` first tries ANALYTIC 0.6.3 and a guarded ballistic prefix where applicable. Independent contact/hinge-free components without existing fracture and global damping are compiled in a batch. If the batch is inadmissible, the components are retried individually. The batch is computational, not a merger of identities or masses. Remaining islands use STRUCTURE with its own local stability bound, clipped to the configured window. The default window is 0.25 s; it is an engineering choice, not a convergence guarantee. Global mode ignores the window setting.

Duration [1e-12,1e6] s subject to represented clock, window [1e-9,1e6] s, optional maxStep [1e-9, config.maxStep], maxWork default 8,000,000 bounded work units, maxWindows default 4096 (max 16384). Local windows retain the solver's 2048-substep maximum. Failure throws and does not commit any output or mutate input. Limits can require smaller windows or shorter requests. The work proxy charges one unit per node/bar/hinge/pair/plane incidence per numerical substep or direct attempt; it excludes allocation, restore, force-validation and output overhead. `windows` counts attempted direct batches/windows and numerical windows; the guarded attempt is included with its direct attempt. `analyticWindows` counts actual successful direct calls, `analyticGroups` counts components covered. Each group record preserves original indices, actual local numerical step count, fallback reason and optional guardedUntil. Group `safeHorizon` is a sufficient clearance horizon from the input time, null when the ballistic contract is unavailable, or 'unbounded' if no contact can arise from the bound; other state/phase limits still apply.

## Guarded event horizon

Only undamped islands with no bars/hinges use this new path. For a sphere pair, r=x_b-x_a, v=v_b-v_a, a=a_b-a_a. If clearance d=|r|-r_a-r_b is positive, the reverse triangle inequality gives |r(t)| >= |r(0)|-|v|t-|a|t²/2. For a static plane use signed normal distance and absolute normal velocity and acceleration. Solve |v|t+|a|t²/2<d with positive clearance margins. For a>0 use the stable root 2d/(v+sqrt(v²+2ad)); for a=0 use d/v or infinity. Take the minimum over potential contacts. This bound is sufficient, not the exact impact time, and uses conservative engineering floating margins rather than rigorous interval arithmetic. Whole-path position/velocity envelopes are checked as well. If the entire requested interval is inside the bound, the ballistic solution is used; otherwise at most one prefix of 80% of the bound is used when it is at least one nominal window long. Remaining time is numerical; no repeated approach to the event or skipping an unresolved collision. The historical penalty model and its safeguards are unchanged; these are not continuous collision detection after fallback.

## State and energy

Each local snapshot retains the original config and local initial energy and initial fracture baseline, with current positions, velocities, loads, brokenAt and time from the source snapshot. Local incremental external work, damping and new fracture losses are added to the original global ledgers in deterministic order (batch first, then components by smallest node ID). Prior global energy history is never repartitioned or erased; temporary local residuals need not represent historical energy balance. Full global report is independently recomputed at the barrier using legacy restore and assert. Initial energy and all original node/bar IDs remain unchanged. No matter transaction. Legacy state.steps counts global Verlet steps only: local and analytic calls leave it unchanged, and the separate work.localSubsteps records actual numerical substeps in this transaction. Global policy increments legacy steps as usual. Local sums are floating point, not bitwise historical replay. To persist local computation counters the host should record `work` with the transaction.

The port accepts JSON messages `{id,version:1,command:'capabilities'|'inspect'|'advance',args:{snapshot,duration,options}}` and returns `{id,version:1,ok,value}` or `{id,version:1,ok:false,error}`. Worker is `multiscale-worker.js`. Host must not change loads/topology or introduce intercomponent contact during an admitted interval without stopping/replanning at a synchronization barrier.

## Validation and measurements

Run `npm test` and `npm run benchmark:multiscale`. 17 new tests: partition safety, static-plane independence, legacy global equality, analytic agreement, mixed clocks, numerical local schedules, guarded no-contact intervals and impacts, rejection of damping/contact overlap, historic and new fracture ledgers, failure atomicity, determinism, versioned protocol and Worker, batch fallback and interleaved original indices. 152 total tests passed in the delivered run.

Mixed benchmark: one stiff sphere-pair contact island plus independent soft oscillators, 0.5 s, one warmup and three paired timed repeats, all policies restore/validate and return complete snapshot/report. At 512 nodes median global 206.92 ms, local numeric 120.43 ms, hybrid 60.62 ms; 339456 vs 25806 vs 2094 work-proxy units. 255 analytic components batched once; contact island 442 substeps. Maximum hybrid/global position difference 1.834e-8 m, velocity difference 4.976e-8 m/s; exact soft oscillator reference error zero at reported floating precision. Global and hybrid residuals about -0.006027 J; numerical local residual about -0.005904 J. No general 1000x guarantee; overhead and dense coupling limit gains.

Falling sphere from y=5 m, radius 0.1 m, gravity -9.81 m/s², penalty stiffness 1000 N/m, duration 1.05 s: guarded bound 0.999490186 s, prefix 0.799592149 s, 51 numerical steps vs global 208. Both final states are in contact; final position -0.220019457 vs -0.220026327 m. Negative centre height is a finite-penalty model artefact (penetration), not rigid impenetrability. Residuals global +0.000499927 J, numeric local +0.269736663 J, hybrid -0.001639098 J. The local numerical window schedule can worsen energy error; smaller steps may be needed. No claim of equal discrete trajectory or uniformly better accuracy. Raw JSON and logs in results/multiscale/.

## Limits and next research

No adaptive spatial coarsening, modal reduction, asynchronous coupling of connected components, automatic detection of new contact pairs, or dynamic splitting after fracture. The current algorithm conservatively groups shared fixed supports and all original bars even after rupture. No certified interval arithmetic, mobile benchmark, Lean proof, or interactive browser validation. The laboratory JS syntax and actual Node worker exchange are checked. COMPILER can select strategies and add stronger certificates and error-controlled reduced models; the 1000x general dynamic objective remains open.
