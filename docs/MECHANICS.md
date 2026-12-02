# HYDROS 0.2.0 — MECHANICS

## Scope and assumptions

The solver is a three-dimensional, pin-jointed, axial elastic truss with lumped point masses, fixed nodes, constant-per-step applied loads, prescribed uniform gravity, and mass-proportional damping. SI units: m, kg, s, N, Pa, m², J; damping in s⁻¹. Zero gravity by default. Each bar uses a **fixed reference axis**; this is small-displacement linear mechanics, not a geometrically nonlinear spring model. It does not model bending, torsion, buckling, contact, plasticity, fracture, collision, self-gravity, or continuum solids. Some networks have zero-energy mechanisms. An isolated node is permitted. No automatic structural safety verdict is supplied.

## Equations

For reference positions X_a, X_b, length L=||X_b-X_a||>0, unit axis n=(X_b-X_a)/L, cross-sectional area A>0 and Young modulus E>0, let u denote displacement.

- Axial elongation e = n·(u_b-u_a), strain ε=e/L, stress σ=Eε, axial force T=Aσ=(EA/L)e.
- Bar potential U=½(EA/L)e². The bar force on a is +Tn and on b is −Tn. Net internal force vanishes; a uniform translation contributes no elastic energy.
- M u'' = f_ext − K u − γ M u', with diagonal lumped mass matrix M, γ≥0. External force equals explicit nodal load plus mass times prescribed gravity. Fixed nodes have zero displacement and velocity; reaction equals negative net unconstrained force.
- Mechanical energy H=½∑m|v|²+∑U. Continuously, dH/dt=f_ext·v−γ∑m|v|². The discrete ledger reports H−H_initial−W_ext+D; it is a numerical residual, not an exactly conserved quantity.

## Integration

Velocity Verlet for conservative forces, Strang splitting with exact exponential velocity damping on both sides. Work is integrated as ∑ f_ext·Δu, exact for each constant prescribed external force over the displacement increment. Each damping substep records the kinetic loss analytically using expm1. Gravity potential is not counted separately (gravity work already appears in W_ext).

For free nodes the mass-normalized stiffness satisfies λ_max ≤ max_i 2∑_{bars incident to i} k_b/m_i. Proof: e² ≤ ||u_b−u_a||² ≤ 2(||u_b||²+||u_a||²); sum weighted by k, then use the Rayleigh quotient on free degrees of freedom. This remains a sufficient bound with fixed nodes. For the undamped linear system, Verlet requires hω<2 for nonzero modes. HYDROS chooses h≤0.5/√bound, a conservative numerical margin, not an accuracy guarantee. No elastic limit is reported for a zero bound. Damping and loads may require a smaller step for accuracy even without bars. Substepping is bounded at 10,000 per call; reject instead of silently exceeding the limit. Time is binary floating point; compare with tolerance.

## Public API

```js
import {HydrosMechanics, specimenBar, MECHANICS_PORT_VERSION} from './index.js';
const world = new HydrosMechanics({
  nodes: [
    {position:[0,0,0],mass:1,fixed:true},
    {position:[1,0,0],mass:2,displacement:[0.01,0,0]}
  ],
  bars:[{a:0,b:1,young:200,area:1}],
  gravity:[0,0,0], damping:0.1
});
world.setLoad(1,[2,0,0]);
const {report,substeps,dt} = world.step(0.01);
const restored = HydrosMechanics.restore(world.snapshot());
```

`report()` returns positions, displacements, velocities, loads, support reactions, signed bar force/stress/strain, energy ledger and momentum. `maxAbsStrain` is a diagnostic; small strain alone is not sufficient to guarantee small rotations. The host must verify the model's applicability. The code does not reject all geometrically invalid linearization regimes.

Snapshots preserve original configuration plus current state, detached from internals; schema v1. Validation checks finite values, topology, fixed constraints, clock and ledger signs. It does **not** authenticate past history or guarantee arbitrary externally supplied snapshot fields describe a reachable trajectory. Invalid calls leave committed state unchanged within the tested numeric domain. Caps: 4,096 nodes, 16,384 bars, 10,000 substeps per call. JSON protocol `createMechanicsProtocol()` accepts `{id,command,args}` and returns `{id,ok,value}` or `{id,ok:false,error}`. Commands `capabilities`, `init`, `step`, `setLoad`, `report`, `snapshot`, `restore`, `assert`. `mechanics-worker.js` supports a browser module Worker; host must serialize operations, deduplicate requests, authenticate externally if needed. No network service included.

## Verification

Analytical cases: free particle, constant acceleration, axial static equilibrium, harmonic oscillator, exponential damping, isolated-system linear momentum and translation invariance. Tests also cover transactional rejection, detached snapshots, deterministic replay, protocol, and historical MATTER. All floating point comparisons use tolerances. `npm run benchmark` produces convergence and chain measurements. No Lean certificate or continuum validation claimed. The material parameter table is unchanged, illustrative and not a design/safety reference for real buildings.
