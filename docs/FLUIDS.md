# HYDROS 0.3.0 — FLUIDS / port v1

## Scope

Two-dimensional constant-density Newtonian incompressible flow on a uniform periodic rectangular grid, with an explicit positive out-of-plane thickness for mass and energy. SI units. No obstacles, free surfaces, thermal coupling, turbulence model, compressibility, variable density or fluid-solid feedback. This is a numerical method for a restricted problem, not a proof of the Navier–Stokes millennium problem. In particular 3D regularity is outside its scope.

## Equations and discrete operators

`∂t u + ∇·(u⊗u) = −∇p/ρ + ν Δu + a`, `∇·u=0`. Constant density ρ in kg/m³; kinematic viscosity ν in m²/s; imposed uniform acceleration a in m/s². Dynamic viscosity μ=ρν in Pa·s. The periodic box is [0,Lx)×[0,Ly), so no boundary flux through its identified faces.

On the MAC grid, array index k=j*nx+i denotes a pressure cell centered at ((i+1/2)dx,(j+1/2)dy). `u[k]` is the horizontal velocity on its east face, `v[k]` the vertical velocity on its north face. Indices wrap modulo each grid dimension. D is the backward face difference divergence, G the forward pressure gradient, and DG is the centered five-point Laplacian. Vorticity is sampled at ((i+1)dx,(j+1)dy) by `(v[e]-v[k])/dx-(u[n]-u[k])/dy`.

The convective fluxes are centered: at the NE corner use `(u[k]+u[n])*(v[k]+v[e])/4`; at the east/west boundaries of the u control volume use squared centered u. The v flux is analogous. Flux differences telescope on the periodic domain. Viscosity is the five-point Laplacian on each staggered component. Projection solves `DG φ = D r` for a velocity or acceleration field r, then replaces r by r−Gφ. Radix-2 FFT diagonalizes the discrete Laplacian, eigenvalues `−4(sin²(πi/nx)/dx²+sin²(πj/ny)/dy²)`. Zero mode is set to zero; roundoff prevents exact machine incompressibility. Initial data are projected and the energy removed by that operation is disclosed separately. Physical pressure is the zero-mean potential times density from projecting the unprojected momentum RHS at the current state (not the initial velocity potential, not absolute thermodynamic pressure).

Time integration is SSPRK(3,3) on the projected semi-discrete RHS. With A=F(q), B=F(q+hA), C=F(3q/4+(q+hA+hB)/4), the update is q+h(A+B+4C)/6. Final projection removes residual roundoff. Conservative practical rate limit `h*(max|u|/dx+max|v|/dy+2ν*(dx⁻²+dy⁻²)) ≤ 0.25` at step start, plus a bound for imposed acceleration, and rejection if any later stage exceeds 0.5. This is an accuracy/stability heuristic, not a theorem guaranteeing stability for all nonlinear flows. High Reynolds number under-resolved flows can yield nonphysical oscillations. There is no numerical viscosity added deliberately. Work and dissipation use the same RK weights.

## Diagnostics and identities

- M=ρ Lx Ly depth is constant by definition. Local incompressibility is separately measured by max/RMS Dq in s⁻¹. Constant total mass alone does not demonstrate local conservation.
- Momentum P=ρ dx dy depth sum(u,v); periodic pressure and transport fluxes telescope. Uniform acceleration changes it by M a dt.
- K=ρ dx dy depth sum(u²+v²)/2. Work W integrates ρ a·q over volume and time. Viscous dissipation Q integrates ρν times squared forward spatial gradients of both components. Residual K−K_initial−W+Q reports numerical energy imbalance, not a claim of exact energy conservation. Q is not credited to MATTER heat or to a temperature field.
- Enstrophy = integral ω²/2 over area (not volume). `maxVorticity` is absolute max. No absolute pressure datum.

## API

```js
import {HydrosFluids,taylorGreen} from './index.js';
const {u,v}=taylorGreen(32,{viscosity:0.01});
const flow=new HydrosFluids({nx:32,ny:32,lengthX:2*Math.PI,lengthY:2*Math.PI,depth:1,density:1,viscosity:0.01,u,v});
flow.step(0.1,{maxDt:0.01});
const report=flow.report(); // scalar diagnostics, no pressure FFT
const fields=flow.fields(); // detached JSON arrays, extra pressure solve
const restored=HydrosFluids.restore(JSON.parse(JSON.stringify(flow.snapshot())));
```

nx,ny independent powers of two 8..128. Defaults nx=32, ny=nx, lengthX=2π m, lengthY=lengthX, depth=1 m, density=1, viscosity=.01, acceleration=[0,0], velocities zero. Geometry lengths 10⁻⁶..10⁶ m; density 10⁻⁹..10⁹, viscosity 0..10⁶; imposed acceleration and velocity components bounded to ±10⁹ (numerical input guards, not calibration). Arrays must have nx*ny finite numbers. Unknown config fields rejected. `setAcceleration([ax,ay])` changes subsequent forcing. A step is in seconds, not game ticks; duration and maxDt positive ≤10⁶; maxSubsteps defaults to 2048 and work cap 2,097,152 cell-substeps per call. Split long requests into smaller calls. Failed advances are atomic; floating point clock resolution enforced. Snapshot version 1 includes initial config and current fields, clock, forcing and ledger. Restore checks shape, finite fields, divergence, initial energy and ledger signs; this is not authentication or proof of historical work. Reproduction tested on same runtime, not bit-identical across all JS engines.

`createFluidsProtocol()` accepts `{id,command,args}` and responds `{id,ok,value}` or `{id,ok:false,error}`. Commands `capabilities`, `init` (config), `step` (duration,options), `setAcceleration` (acceleration), `report`, `fields`, `sampleMatter` (x,y,temperature), `snapshot`, `restore` (snapshot), `assert`. `fluids-worker.js` supports a browser module Worker. Host serializes requests, authenticates any remote calls, persists snapshots and owns real-time scheduling. No network service or remote authentication.

`sampleMatter(x,y,temperature)` converts face velocities to cell-centered 3-vector (z=0), μ=ρν, density, and explicitly supplied temperature using MATTER's existing validation. Euler (ν=0) cannot be sampled into legacy MATTER, which requires positive dynamic viscosity. This is a one-way sample, not a coupled CFD force calculation. No ledger stock debit or implicit heat exchange.

## Verification

Taylor–Green on square L=2π, k=1/m, U=1 m/s, A=U exp(−2νk²t): u=A sin(kx)cos(ky), v=−A cos(kx)sin(ky), p=ρA²(cos(2kx)+cos(2ky))/4. Sample at actual staggered coordinates. For the translated vortex, add constant (U0,V0) and shift coordinates by (U0t,V0t); it exercises nonzero convection in the projected velocity dynamics. A shear Fourier mode has exact semi-discrete amplitude exp(νλt) and isolates the RK temporal error from spatial error. These are finite numerical tests. Source for canonical Taylor–Green benchmark: https://docs.tensor-mesh.com/example_gallery/fluid/taylor_green.html ; background on periodic staggered projection: https://www.sciencedirect.com/science/article/pii/S004579301500198X (not an implementation of that paper's fourth-order scheme).

Run `npm test` and `npm run benchmark:fluids`. Raw results in `results/fluids/benchmark.json`. Spatial error ratios approach four, temporal ratios approach eight for the tested cases. The large grid benchmark is divided into eight calls to respect the work cap; that may change time substep partitioning. No claim to universal convergence or stability. No Lean compilation, mobile performance qualification or general 3D solution. THERMOS will own thermal transport and heat boundary conditions; multi-physics will require a conservative transfer ledger and a separately validated fluid/solid interface.
