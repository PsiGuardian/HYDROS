# HYDROS 0.6.3 — ANALYTIC / port v1

## Scope and invariants

An explicit optional continuous-time backend for STRUCTURE v1. No modification of the historical integrator, its numeric step scheduler, the cache, physical equations, materials, stocks or other frameworks. Mathematical equality of an invariant ODE regime is not bitwise equivalence with a finite-step Verlet trajectory. No implicit switching; hosts opt in and choose whether rejected admission should fall back. The `certificate` field is an admission report, not a formal proof or a validated interval enclosure in floating arithmetic. No structural safety claim.

## Admitted regimes

- Fixed nodes (including fixed-to-fixed bars) stay fixed, with reactions calculated by STRUCTURE.
- Unconnected free nodes under constant gravity and load, zero damping: `x(t)=x0+v0*t+a*t²/2`, `v(t)=v0+a*t`, `a=(F_load+m*g)/m`.
- One axial bar per mobile node with fixed anchor (multiple independent mobile nodes may share a fixed anchor). Reference bar must be coordinate-axis aligned; current transverse coordinates equal those of the anchor and transverse velocity and external force exactly zero. Let L be reference length, s the sign of reference direction, q=s*(x-x_anchor)-L, p=s*v, k=EA/L, w=sqrt(k/m), q_eq=s*F_axis/k. Then q''+w²(q-q_eq)=0, q(t)=q_eq+(q0-q_eq)cos(wt)+(p0/w)sin(wt), p(t)=p0 cos(wt)-w(q0-q_eq)sin(wt). Implementation uses the equivalent half-angle expression for displacement to reduce cancellation. Current direction must not reverse. Zero damping only.

- Reject any configured hinge, sphere pair or plane (even if inactive), existing fracture, mobile-mobile bar, multiple bars incident on a mobile node, non-axis-aligned references, transverse dynamics, out-of-bounds horizon/state or possible fracture/collapse. All-or-nothing admission; no hidden pruning of contact candidates. Fixed-only parts have no dynamics. No general contact event location yet.

## Admission and event exclusion

For an oscillator, A=hypot(q0-q_eq,p0/w). For the entire mathematical orbit, length belongs to [L+q_eq-A, L+q_eq+A]. Stress follows E*(length/L-1). Require the padded lower length to be above STRUCTURE's collapse threshold, both padded stress bounds strictly inside configured fracture thresholds, and positions/velocities inside state bounds. This is intentionally conservative: it may reject even when the requested short interval contains no event. A small scale-sensitive floating margin (128*Number.EPSILON*max(1,abs(inputs))) and phase cap 1e6 radians are numerical safeguards, not directed-rounded interval proofs. Free-flight uses triangle-inequality bounds on all coordinates and velocities over the horizon. Duration [1e-12,1e6] seconds, represented clock difference used, STRUCTURE bounds enforced. No general global theorem for rounded or ill-conditioned inputs. A failed restore/audit throws without committing; fallback only handles explicit nonadmission, not arbitrary numerical faults.

## API

```js
import {HydrosStructure,inspectAnalytic,advanceAnalytic,compileAnalytic} from './index.js';
const w=new HydrosStructure({nodes:[{position:[0,0,0],fixed:true,mass:1},{position:[1,0,0],mass:1,displacement:[.1,0,0]}],bars:[{a:0,b:1,young:100,area:1}]});
const snapshot=w.snapshot();
const admission=inspectAnalytic(snapshot,100);
const r=advanceAnalytic(snapshot,100,{fallback:'reject'});
// r.mode: analytic | rejected | numeric. Rejected: null snapshot and report.
// Host commits r.snapshot only if accepted, then continues with STRUCTURE.restore or ANALYTIC.
const compiled=compileAnalytic(snapshot,100);
if(compiled.admissible)console.log(compiled.sample(1,42.5)); // position + velocity, elapsed seconds
```

`compileAnalytic` validates and copies input once. Returns an immutable handle with detached admission metadata, and a random-access `sample(node,t)` function for a single node; bounded horizon, no mutation or commit. Sample at t=0 returns the original state. Any host change of load, topology, or initial state requires recompilation; a previous handle represents only its original branch. The function handle is local JavaScript, not serializable. For committed states `advanceAnalytic` restores and independently validates input and output and returns full detached report/snapshot. `fallback:'numeric'` explicitly invokes original `advance(duration,numericOptions)` when admission rejects. Numeric fallback keeps historical substep/work limits; failure does not alter input. `steps` in STRUCTURE v1 counts actual numerical substeps only and is unchanged by analytic advancement; physical `time` advances, `mode` identifies backend. Host journals mode, duration, input state and load changes for replay. `compileAnalytic` samples do not produce energy reports or numerical checkpoints; request `advanceAnalytic` for those.

`createAnalyticProtocol()` and `analytic-worker.js` are stateless v1 ports: `{id,version:1,command:'inspect'|'advance'|'capabilities',args:{snapshot,duration,options}}`. Functions stay outside the legacy STRUCTURE protocol. `capabilities` declares continuous-not-verlet semantics. Worker roundtrip tested under Node. No external dependencies.

## Energy ledger

Constant external force work `W_i=F_i·(x_i(t)-x_i(0))` is computed and added to original ledger. Damping and fracture counters preserved, no credit to heat or stock. Energy evaluated by unmodified STRUCTURE at endpoint; residual remains visible, never forced to zero. Mass, topology, IDs preserved. In a regime with constant coefficients, time query complexity O(1) per node after O(N+E) admission (not counting bounded restore and report overhead); full-state generation O(N+E), independent of the number of skipped integration steps. No claim for general nonlinear coupled dynamics.

## Numerical validation

`npm test`: 135 tests, 19 new. Ballistics, forced/unforced axes, shared fixed anchor, negative direction, event refusal when endpoint alone is safe, collapse, contact, damping, exact numeric fallback, immutability, mixed continuation, clock, phase bound, convergence of Verlet, protocol and actual Worker roundtrip. Existing 116 tests preserved, release-number assertion updated only.

`npm run benchmark:analytic`: bank of independent fixed-mobile oscillators, distinct initial displacements/velocities, 100 Pa Young, 1 m² cross-section, 1 m length, 1 kg moving mass, no damping, thresholds 20 Pa, numeric maxStep=.004 s, actual 0.0032 s maximum. One warmup and three timed runs, median, alternating order for full-state comparison. Times include restoration, report and snapshot; direct additionally validates output. The analytic solution is compared with independently written cosine/sine expressions; numerical trajectory differences are reported, not suppressed.

| N | duration s | numeric ms | direct ms | speedup |
|---:|---:|---:|---:|---:|
| 16 | .5 | 7.31 | 1.73 | 4.23 |
| 16 | 4 | 47.43 | 1.39 | 34.07 |
| 64 | .5 | 14.26 | 3.72 | 3.84 |
| 64 | 4 | 68.27 | 4.79 | 14.26 |
| 512 | .5 | 92.05 | 23.28 | 3.95 |
| 512 | 4 | 529.87 | 22.72 | 23.32 |

512 nodes, 4 s: 1250 numerical substeps vs no integration substeps; analytic formula comparison max abs 1.11e-16 m, numerical-vs-analytic max displacement difference 1.35259e-4 m, direct energy residual 1.13687e-13 J. The analytic comparison is a consistency check with a closed-form expression, not a measured physical validation.

Random-access test: 100 equally spaced observations of position/velocity of the same selected moving node over 4 s. Full 512-node numerical world (advance + snapshot each observation) 1179.06 ms; direct compilation 8.386 ms + samples 0.104 ms, ratio 138.86 including setup, 11300.89 excluding setup. The benchmark includes savings from skipping unrequested world evolution and snapshot allocation. As a stronger comparator, the physically independent requested oscillator is isolated: numerical 7.265 ms, analytic compile .135 ms + samples .097 ms, ratios 31.29 including setup and 74.91 after setup. Max requested-node difference 8.086e-5 m. No claim of 1000x total for the same full-state dynamic workload. Host-specific medians; see raw JSON. No smartphone/browser graphical validation; JS syntax and underlying functions tested. No Lean certificate.

## Next

MULTISCALE: independent component scheduling, lazy read ports, local event horizons, coupled-mode decomposition when physically admissible, explicit local error bounds and fallback. Avoid false sleeping, hidden event removal and conflating numerical/reference error with continuous model accuracy. COMPILER can choose among exact discrete, continuous analytical, and bounded approximate strategies only with host-visible semantics.
