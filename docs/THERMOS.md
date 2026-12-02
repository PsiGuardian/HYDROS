# HYDROS 0.4.0 — THERMOS / port v1

## Scope and physical assumptions

2D uniform rectangular finite-volume grid with thickness d, cell-centred absolute temperature T (K), stationary material coefficients density rho (kg/m³), specific heat c (J/kg/K), conductivity k (W/m/K). All coefficients constant in time; scalar or row-major arrays. Grid 2–128 cells per dimension. Sensible energy relative to the model's zero kelvin reference is E = sum C_i T_i, C_i = rho_i c_i dx dy d. Constant heat capacity extrapolation to zero is a model convention, not a thermodynamic equation of state. No phase transitions, radiation, compressive work, chemistry, latent heat or buoyancy feedback. Mass is constant by construction; thermal energy need not be constant under external fluxes.

## Discrete equations

For each east/north interior face (including wrap faces for periodic boundaries), area A and centre separation h, conductance G = A/h * 2 k_i k_j/(k_i+k_j); if either k is zero, G=0. Shared flux (W) from i to j is G(T_i-T_j). This harmonic average is the resistance-in-series interface model for equal half-cell widths. Flux is subtracted at i, added at j, so it cancels in the global energy sum even for unequal capacities. For advection, uniform volumetric heat capacity b = rho c is required; flux b A u_face T_upstream. The thermal module accepts the same east/north face indices as FLUIDS and checks discrete solenoidality with a scaled tolerance 1e-10. No advection at exterior boundaries or with varying volumetric heat capacity is supported. First-order upwind is intentionally diffusive.

C_i dT_i/dt = net incoming internal fluxes + P_i + B_i. P_i is signed W per cell (not W/m³). B_i comes from signed exterior flux density W/m² multiplied by face area. Order [west,east,south,north], positive INTO domain, corners receive both applicable fluxes. `boundary:'insulated'` means zero external flux by default, optionally prescribed flux (Neumann); `periodic` allows no exterior flux. No fixed-temperature (Dirichlet) BC yet.

Time integration SSPRK2: T1=T+hL(T), Tnew=(T+T1+hL(T1))/2. h <= 0.9/max_i[(sum G + outgoing advective heat-capacity flux)/C_i], and maxDt. With zero external source this is a convex update up to rounding and the checked divergence tolerance. Negative temperature or out-of-range result rejects the entire step, without clipping energy. Positive or negative sources are accepted but not unconditionally stable/positive. Maximum 4096 substeps and 4,194,304 cell-substeps per call. Floating point; no formal certificate or unconditional stability claim.

Energy residual R = E-E_initial-sourceHeat-boundaryHeat-recoveredHeat. Source and boundary ledgers are signed; recoveredHeat nonnegative. Residual is reported, not silently compensated. Absolute energy can be large relative to increments, causing cancellation. Restores validate shape, initial energy, clock, coefficient/state bounds and finite diagnostic values, not cryptographic authenticity or proof of historical provenance.

## API

```js
import {HydrosThermos} from './index.js';
const heat = new HydrosThermos({nx:32, lengthX:1, lengthY:1,
 density:1000, heatCapacity:4180, conductivity:0.6, temperature:293.15,
 boundary:'insulated', boundaryFlux:[100,0,0,0]});
heat.step(.1, {maxDt:.01});
console.log(heat.report(),heat.sample(0,0));
const restored = HydrosThermos.restore(JSON.parse(JSON.stringify(heat.snapshot())));
```

Defaults nx=ny=32, Lx=Ly=1m, depth=1m, density=1, c=1, k=.01, T=293.15, zero power/flux/velocity; illustrative numerical defaults, not water. `setPower` signed W per cell, scalar broadcast or complete array. `setBoundaryFlux` exactly four values. `setVelocity(u,v)` scalar broadcast or complete face arrays, fixed within step. `fields()` returns detached row-major temperature. `sample(x,y)` integer cell indices. `report()` includes heat-capacity-weighted mean temperature, min/max, physical mass, total heat capacity, ledger and suggested dt. `snapshot`/`restore` v1, `assert` checks state. `addRecoveredHeat` imports nonnegative joules per cell (scalar broadcast or full array), increases temperature by J_i/C_i and logs the increment. It is an explicit host-authorized import, not a source of free energy; the host must ensure it debits/allocates the corresponding donor ledger once. Not exposed as arbitrary Worker import. No global authentication, multi-writer protection or cross-world identity tracking.

## Coupling transactions

`advanceThermoFluid({fluid:flow.snapshot(),thermal:heat.snapshot()},duration,{physical:{...},thermal:{...}})` returns fresh `{fluid,thermal,report}`; input snapshots untouched. Clocks must match within scaled 1e-12 tolerance, same grid dimensions/lengths/thickness, periodic thermal boundary and density matching flow. Frozen velocity at start of interval, advance both solvers independently, distribute only new viscous dissipation uniformly in joules per thermal cell at end. Initial projection loss and numerical residual are not heat. This is first-order split coupling, not locally resolved viscous heating, and no thermal feedback. `advanceThermoMechanics` similarly returns `{mechanics,thermal,report}` with damping increment uniformly deposited into a host-designated separate heat reservoir; this assumes damping represents heat, not energy carried off by other processes. No spatial mapping of individual damping sources. Combined residual = changes in physical and thermal energies minus increments of external work/source/boundary heat. The host must commit the pair atomically and not branch or independently advance a donor ledger while claiming the same energy twice. Equal clocks alone do not authenticate that pair. The duplicated fluid/thermal mass is the same represented medium, not additive. Separate reservoirs in mechanics require explicit mass mapping to avoid double counting.

`flow.sampleMatter(x,y,heat.sample(x,y))` is one-way observation if grids are aligned and MATTER validation accepts the values. The legacy 60 J MATTER experiment budget is separate, not automatically connected to THERMOS.

## Reproduction

`npm test` (22 new THERMOS tests, 39 historical tests). One real worker-thread exchange via Node shim. `npm run benchmark:thermos` writes results/thermos/benchmark.json. Conduction: T=300+10 exp(-alpha (2pi)^2 t) cos(2pi x), alpha=.02; t=.1, grid 8..128, maxDt=.0005. Transport: alpha=0, U=1, shift x-Ut; same grids. Time convergence: exact semi-discrete eigenmode, nx=8, t=.5, dt=.1..00625. Observed finest orders respectively 1.99955, .98864, 2.00508; these are finite numerical tests. Coupled Taylor–Green at nx=16, nu=.05, 100 intervals of .05s, uniform temperature and heat capacity; dissipation 6.1920612087 J, combined global residual 6.80195e-8 J. Mechanical damping-only case 0.4323323584 J transferred, residual 4.61409e-13 J. Boundary/source test at 10s: +50 J boundary and +25.6 J cell sources, residual 5.54e-13 J. No interactive browser or mobile validation; laboratory JS syntax and actual worker transport checked.
