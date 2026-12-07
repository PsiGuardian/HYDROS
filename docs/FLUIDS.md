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

## Preview 3D (PROVISORIA, experimental, local candidate)

Explicit import `import {HydrosFluidsPreview3D} from './fluids-preview3d.js'`.
The constructor accepts a cubic periodic domain (`size` 4–32, `length` in m),
constant density, kinematic viscosity, optional constant eddy viscosity,
three staggered face arrays `u,v,w`, a binary cell array `solid`, a passive
volume marker (0–1) and uniform acceleration. Arrays use x-fastest indexing.
`step(seconds,{maxSubsteps})` is explicit, bounded and atomic on rejection.
`diagnostics()` gives divergence, kinetic energy, marker volume and capability
status; `snapshot()` gives independent arrays. Pressure is initialized to zero,
then estimated from the projection impulse (not a certified pressure field).

This is a low-resolution research prototype: first-order upwind advection,
approximate cross-face velocity interpolation, graph Poisson projection and
impermeable fixed voxel obstacles. Three-dimensional velocity can deform
vortices; quantitative vortex stretching has not been validated. The marker
is transported conservatively but has no effect on fluid properties; it is
not a free-surface solver. No moving-body reaction, compressible regime,
validated turbulence model, spatial refinement or certified energy ledger.
The constant eddy viscosity is only an optional diffusion approximation.
Global time substeps are adaptive and limited, not a local refinement method.
Not integrated in Origins, not an advertised qualified capability and not a
replacement for FLUIDS 2D. No claim of implementing the 2026 mathematical
singularity results. Keep FLD-04–18 open until their own acceptance tests pass.

### PARSIMONIA I — exact admission of spatially uniform flow and rest

The preview now admits a compact representation by default, with an explicit
`uniformReduction: false` reference path. This is a reduction of the existing
periodic discrete model, **not an adaptive mesh or production 3D solver**.
The velocity fields must be exactly constant at every supplied cell and the
solid mask must be empty; any heterogeneous velocity or obstacle is evaluated
by the dense solver. Input arrays are still validated, and absent fields are
implicit zero without grid allocation. There is no tolerance-based merging.

For uniform periodic velocity and uniform acceleration, the discrete transport,
diffusion and divergence vanish. The same CFL scheduling and substep budget
apply to three scalar velocity updates. A uniform passive marker remains
constant; a nonuniform passive marker uses the same conservative face transport
routine as the dense solver with periodic indices computed on demand. A dense
state with exactly zero velocity and no forcing has a cached rest certificate:
its marker is unchanged and no spatial calculation is required. Applying a
nonzero acceleration invalidates the ability to sleep, and the next step uses
the dense solver when obstacles or nonuniformity are present. No approximate
hydrostatic rest or local wake propagation is claimed.

`setAcceleration([ax,ay,az])` explicitly replaces the constant acceleration
for subsequent steps, after validation. `sampleCell(x,y,z)` returns detached
outgoing MAC face velocities, marker, pressure and binary solid flag at integer
cell indices without allocating a dense snapshot. `snapshot()` preserves the
previous dense observation format and is still O(N³). `workReport()` reports
representation, physical cell count, owned typed-array bytes (not heap/RSS),
and previous committed step's scalar updates, visited face slots and projection
calls. Slots are work counters, not FLOP or time estimates. A failed step
preserves the prior state and work report. Floating-point reduction of uniform
fields can change summation order; no general bitwise equality is promised.

Run `node --test tests/fluids-parsimonia.test.js tests/fluids-preview3d.test.js tests/fluids.test.js tests/vendor-plugin.test.js`.
Run `node examples/fluids-parsimonia-benchmark.js` for median step/setup/snapshot
costs at equal observation schedules. The benchmark excludes snapshot costs
from the timed steps and reports them separately. The preview still has a
4–32-cell limit per axis. The dense fallback is not the final AMR algorithm.

PARSIMONIA remains opt-in at the framework capability level; the preview is
not a qualified vendor capability and is not integrated into Origins. Its
PROVISORIA notice must remain visible when eventually used in-game.

### PARSIMONIA II — DIFFERENTIA (exact local stencil reduction)

In the existing dense 3D preview, `blockReduction` defaults to the value of
`uniformReduction`. Set `blockReduction: false` to isolate the reference
PARSIMONIA I dense path. For grids of at least 8 cells per axis, the constructor
builds a fixed tiling (4 cells per edge, smaller partial tiles at the edge).
No new physical mesh or second authority is introduced. At each dense substep,
a tile is admitted only if its three face velocity fields and the corresponding
fields of all six face-neighbour tiles are exactly constant and equal. Periodic
adjacency is preserved, including partial tiles. Negative zero is conservatively
excluded from admission. The transport and diffusion stencil differences are
then zero: open faces receive the same constant forcing as in the dense path;
closed faces remain unchanged. Other faces use the existing full stencil.

The full divergence check still runs at every dense substep. In an unobstructed
periodic box only, exact zero divergence admits zero pressure without the
iterative solve or gradient correction. Any nonzero divergence takes the
existing projection and residual check. An initially identically positive-zero
passive marker has zero flux and needs no transport or working copy; a marker
with any nonzero value still follows the original conservative transport.

`workReport().lastStep` now includes `blockScans`, `homogeneousBlockVisits`,
`locallyReducedCellVisits`, `velocityStencilSlots`, and `pressureZeroRhs`.
Counts aggregate over committed substeps. `velocityStencilSlots` counts the
potential face slots outside admitted tiles (including any closed faces), not
actual FLOPs. `pressureProjections` counts global divergence/projection calls,
including exact zero-RHS shortcuts. `markerFaceSlots` excludes zero-marker
skips. State remains atomic on rejection. `ownedTypedArrayBytes` still counts
persistent typed arrays only, not the JavaScript tile descriptors or temporary
masks; heterogeneous states still allocate dense fields. Tile scans, CFL and
diagnostics remain global. Pressure can spread a local perturbation across the
box, making all tiles ineligible; no approximation threshold erases it.

Run `node --test tests/fluids-differentia.test.js tests/fluids-parsimonia.test.js tests/fluids-preview3d.test.js tests/fluids.test.js tests/vendor-plugin.test.js`.
Run `node examples/fluids-differentia-benchmark.js` for five paired repetitions
against `blockReduction:false`. This measures local reductions and zero-work
shortcuts together, not a fully adaptive CFD solver. Fixed-grid size, boundary
conditions, physical model, explicit clock and convergence criteria are unchanged.
No claim of local mesh compression, AMR, local clocks or multilevel pressure.

### PARSIMONIA III — PRESSURA (CODEX GEOMETRIA)

Mathematical reference: [Le-Cartel, Livre III](https://github.com/PsiGuardian/Le-Cartel/blob/b288c389bd927fb71e5a3d2a111a3909df02c8df/theoremes/LIVRE-III-CLOTURE.md), specifically XXXIII ORTHOGONALITAS, XXXV SPECTRUM, XXXVI SEPARATIO, XXXVIII CERTIFICATIO, XLIV ECONOMIA. These are mathematical contracts under stated assumptions, not a proof of implementation correctness or new physical laws.

The preview accepts `pressureSolver: 'auto'` (default), `'spectral'` or `'iterative'`. `auto` selects the shared radix-2 FFT for obstacle-free periodic cubic MAC grids of size 4, 8, 16 or 32, otherwise the existing conjugate-gradient path. Explicit `spectral` rejects unsupported geometry/sizes. An exactly zero divergence skips pressure correction without allocating spectral arrays. `iterative` retains the previous method; set `blockReduction:false` as well to disable the local stencil reductions. The production 2D solver uses the same extracted `fftLine` kernel, with unchanged arithmetic and contract. No automatic change to 2D integration.

For the 3D periodic stencil, D is the backward face difference, and the gradient is the forward difference. The positive operator -Δ_h has eigenvalues `4/h² * sum(sin²(pi*k_d/size))`. The preview solves Δ_h p = Dv and subtracts grad p; the reported pressure is density*p/dt. Exactly invariant axes of the RHS are omitted: restriction to a coordinate plane/line and reconstruction by repetition solve the same discrete periodic problem in exact arithmetic. Any representable nonzero difference disallows that axis reduction; this is not approximate mode truncation. Fourier zero mode fixes the gauge; the RHS mean is exposed and the actual post-correction divergence is checked by the previous admissibility criterion, including any incompatible constant component. The internal plan is not a general API for arbitrary incompatible RHS. No sparse approximation of pressure and no independent local pressure domains.

Plans and inverse eigenvalue tables are allocated on first use, by dimension count. They persist only on the owning instance, are included in `ownedTypedArrayBytes`, and new workspace allocations are reverted when a step fails. A 32³ case with only two active pressure axes uses 24,832 additional persistent typed-array bytes. Dense 3D FFT uses 786,688 additional bytes (if only 3D workspace allocated). No added typed arrays on the exact-zero-RHS path. JS objects, temporary fields, peak RSS and allocator retention are not counted. Plans are fixed to the immutable grid; no global cache or loop.

`workReport().lastStep` adds `pressureSpectral`, `pressureIterative`, `pressureReducedAxes`, `pressureTransformedCells` (sum of compact RHS sizes, not arithmetic count), `pressureMaxResidual` (actual max absolute divergence after correction), `pressureMeanRhsMax` (max absolute spectral RHS mean), `pressureVelocityMassNormBound` (estimate of sqrt(rho*h³*sum(div²)/lambda_+) over spectral substeps; null if none). The latter follows the real-arithmetic spectral bound for a compatible periodic projection; floating residual and eigenvalue evaluations are not directed-rounded certificates and do not bound accumulated trajectory error or discretization error. No new energy ledger or claim that projection loss is physical heating. Existing acceptance thresholds preserved. Numerical equivalence with CG is tolerance-based, not bitwise.

Tests: `node --test tests/fluids-pressura.test.js tests/fluids-differentia.test.js tests/fluids-parsimonia.test.js tests/fluids-preview3d.test.js tests/fluids.test.js tests/vendor-plugin.test.js`.
Benchmark: `node examples/fluids-pressura-benchmark.js` compares equal horizons and observation schedules, includes setup and final restitution, reports CPU and wall time, tests field differences and actual divergence. Do not extrapolate results to obstacles, mobile hardware or the complete game. The control case without pressure can show timing noise or a small overhead; do not claim a speedup there. Memory and cost trade-offs remain explicit.

The preview remains PROVISORIA, no published vendor or game integration. CG with obstacles remains unchanged; multilevel pressure, residual warm starts (CORRECTIO), adaptive meshes, free-surface physics and dynamic fluid-solid coupling remain open.

### IV — MEMORIA SPECTRALIS (exact butterfly coefficient reuse)

The shared FFT traverses independent butterflies by position within each stage,
then by group. The same twiddle recurrence is evaluated once per position, not
once per group. No additional persistent coefficient table or second solver is
introduced. The existing recurrence and each butterfly's arithmetic remain
unchanged. Thirty-six strided forward/inverse cases (lengths 4–128) are compared
bitwise against the historical kernel in `tests/fluids-fft.test.js`.
The 2D periodic projection now also bypasses the FFT and gradient correction
when its discrete divergence is exactly zero. Nonzero divergence is never
suppressed by a tolerance. This is separate from the 3D experimental contract.

### V — CORRECTIO (iterative voxel pressure)

The preview's unchanged positive graph Laplacian is now evaluated by the
shared internal `solveGraphPressure` kernel (`fluids-pressure-iterative.js`),
with the six face contributions unrolled and the residual update and squared
norm accumulated in one traversal. The discrete operator, initial tolerance,
600-iteration ceiling and final divergence admission criterion are unchanged.
The true residual is recomputed before accepting recursive CG convergence;
if it disagrees, CG restarts within the existing budget. The existing final
velocity-divergence check still applies even when the budget is exhausted.

`pressureReuse: true` (default) tests the previous physical pressure as a
candidate for the new pressure impulse, scaled by the new dt/density. It is
admitted only if its actual squared residual is smaller than the zero guess.
Set `pressureReuse: false` to isolate the optimized cold-start kernel. A
smaller initial residual is not a guarantee of fewer iterations; this is a
heuristic warm start, not a local pressure approximation. The operator is fixed
for each preview instance, including obstacles; guesses preserve the previous
committed state on rejection. No added persistent pressure arrays. The pressure
itself has component-wise gauge freedom on disconnected domains; compare
corrected face gradients, not arbitrary additive constants.

`workReport().lastStep` adds `pressureIterations`, `pressureMatvecs`,
`pressureWarmAccepted`, and `pressureRestarts` (committed substeps only).
Matvecs include guess validation and the true residual recomputation.
The exact spectral path is unchanged. The internal kernel assumes validated
MAC graph arrays supplied by the preview; it is not an independent public
solver API. A Jacobi experiment was rejected for negative net CPU benefit.
The preview remains experimental, not in the qualified vendor capability list.

### VI — ORBITA (exact translation quotient for graph pressure)

The experimental 3D preview accepts `pressureOrbitReduction` (boolean, default true).
On the iterative pressure path, every axis is tested for exact invariance of
both the divergence RHS and all three oriented open-face masks under a unit
periodic translation. If admissible, that axis has one representative. The
quotient preserves the original face weights, including zero-contribution self
loops; it is not a coarser physical mesh. The same graph CG solves the quotient,
with the absolute squared residual floor divided by the orbit multiplicity and
unchanged relative tolerance and original iteration cap. The pressure guess is
restricted to representative cells and checked against the new residual, as in
CORRECTIO. Pressure is reconstructed on the full grid; the existing full-grid
post-projection divergence admission remains mandatory. Exact equality refers
to the input arrays, not bitwise equivalence of floating-point CG reductions.
A changed RHS can invalidate a symmetry at any substep; the dense path is then
used for the affected axes. The spectral path is unchanged. No pressure plan
or permanent quotient arrays are allocated. `pressureOrbitCells` and
`pressureOrbitAxes` in the last-step report sum the number of representative
cells and collapsed axes over iterative projections, excluding construction.
The velocity, marker and obstacle fields remain dense, and no rotational,
reflection, partial periodic or approximate symmetry reduction is implemented.
The passive marker need not share the pressure symmetry because it is not a
source of forces in this experimental model. No extension to general graphs
or moving obstacles is implied. See CODEX XV, XVI, XXII and XLIV at the pinned
Le-Cartel revision. Use `node examples/fluids-orbita-benchmark.js` and
`node --test tests/fluids-orbita.test.js` to reproduce the targeted checks.

### VII — VECTORIALIS, first increment: periodic motifs and MEMORIA

The iterative pressure quotient now accepts any exact axis period dividing the
cubic side length, not only unit translations. Each repeated slab is compared
with its representative; the three oriented face masks and current divergence
must agree exactly. The least geometric period divides every valid period.
Geometry eligibility is computed lazily once per preview instance, because its
face masks are immutable and private. Every current RHS is checked against the
eligible periods, so broken symmetries restore the necessary degrees of freedom.
The standalone solveOrbitPressure recomputes eligibility for mutable callers.
The internal createOrbitPressureSolver requires immutable topology for its
lifetime; recreate it on any topology change. No global cache is introduced.

The existing graph CG, multiplicity scaling, full pressure reconstruction and
full-grid divergence admission remain unchanged. The cache holds small JS
period lists, not additional permanent typed arrays. Quotient scratch remains
transient. pressureOrbitAxes counts only axes reduced to length one;
pressureOrbitCells includes all exact period reductions. No rotation/reflection
quotient, vector field compression, conservative aggregation or adaptive mesh
is implemented in this increment. CODEX XV, XVI, XXIX, XLIV apply under these
restricted hypotheses. See QUALIFICATION-PARSIMONIA-VII.md.

### VIII — AGGREGATIO / RECONSTRUCTIO, compact pressure kernel

Experimental opt-in `pressureCompact: true` retains the iterative ORBITA
quotient pressure internally between substeps, including the previous physical
pressure used for the next warm start. The default remains false: the net CPU
benefit is not consistent across all tested runs. No change to 2D or spectral
pressure, physical grid, dense velocities, marker or obstacles. The standalone
solver still returns dense Float64Array pressure unless `compactOutput` is
explicitly requested. A changed RHS is always checked by the existing ORBITA
admission. A loss of symmetry expands the prior guess as needed; a new quotient
reads representative values from the old pressure even when periods differ.

Each periodic gradient is computed once per representative and applied to all
corresponding open faces, with unchanged subtraction and division arithmetic.
Closed faces remain zero. Full-grid divergence admission is unchanged. The
private committed pressure is scaled in the same arithmetic order as before.
`sampleCell` reads the representative directly; `snapshot` reconstructs an
independent dense field by block copies. Rejected steps do not commit pressure
or work reports. `workReport().pressureStorageCells` reports stored pressure
values, not physical cell count; ownedTypedArrayBytes includes only persistent
typed arrays, not peak memory or objects. This is exact periodic representation,
not physical volume merging, AMR or statistical turbulence. See the VIII
qualification report and CODEX XX, XXIX, XLIV. No runtime Le-Cartel dependency.
