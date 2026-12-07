# Fluidic AEQUILIBRIUM — experimental resistive pressure relaxation

PARSIMONIA XIII. Distinct from the existing mechanical AEQUILIBRIUM controller and SPATIAL-MATTER head relaxation. Reuses FLUXUS and DISPERSIO. No dependency on the game or on Le-Cartel at runtime. Reference: CODEX XXI, XXII, XXVI, XXVII, XLIII, XLIV, Le-Cartel b288c389bd927fb71e5a3d2a111a3909df02c8df.

Explicit import `HydrosPressureRelaxation` from `fluids-aequilibrium.js`. Construct with `{volumesM3,states,interfaces,pressureSlopePaM3PerKg,localReduction=true}`. One authoritative array of immutable velocity-moment summaries (null means empty); fixed positive control volumes, positive pressure slope kappa, up to 1e6 cells. Interface descriptors: zero-based distinct indices a,b, positive areaM2, distanceM, mobilityKgPerMPaS, optional positive integer multiplicity (default one). Caller supplies valid disjoint interface geometry and calibrated parameters. Parallel interfaces between the same unordered pair are summed as conductances, including multiplicity. No spatial geometry inference, topology updates or automatic refinement.

Reduced law: density rho=m/V; pressure p=kappa*rho; conductance g=mobility*area/distance; directed mass rate from higher to lower pressure is g*abs(p_a-p_b). This is an overdamped phenomenological transport law, not incompressible MAC pressure, a pressure-force integrator or an equation of state for arbitrary matter. In particular equal computed pressure only implies zero flux in THIS law, even if velocities differ. Velocity moments do not drive advection here. Pressure work, thermal/elastic energy and physical pressure potential are not accounted for; preservation of transported kinetic moments is not a full energy balance.

`step(dt)` is explicit synchronous transport. A sufficient real-arithmetic monotonicity bound is dt <= min_i V_i/(kappa*sum_j g_ij) over non-isolated cells; no interfaces gives Infinity. This follows by rewriting the density update as a convex combination of neighboring densities. The finite floating-point implementation is not interval-certified and also applies FLUXUS overdraw/nonrepresentable-transfer checks. Every transfer samples the initial donor distribution. New pressure estimates and all moment updates are validated before commit. No automatic substepping or time loop.

Local reduction indexes incident interfaces and caches those whose computed pressure difference is nonzero. Only active interfaces are examined, in stable original index order; only incident interfaces of changed volumes are rechecked after commit. No tolerance-based physical cutoff. Equal computed floating pressures need not imply exactly equal real pressures. `localReduction:false` scans all interfaces and uses the same sparse transfer algebra. `inspect()` returns counts and maxStepS. `sampleCell(i)` returns immutable moments, pressure, volume. `snapshot()` explicitly copies the state array. `setCell(i,m)` is an externally authorized replacement (not a closed-system transfer); it invalidates incident interface status. Caller controls time and external transactions. `step` returns examinedInterfaces, recheckedInterfaces, groupedTransfers and affectedCells. Setup and storage remain O(cells+interfaces), and an observation of all cells remains O(cells). Dense activity can make local indexing unprofitable.

FLUXUS now exposes `plan.stepSparse(read,dt)` returning `{updates:Map,work}`; reads only incident states, at most once per index. The read callback must provide one stable initial snapshot; the caller owns untouched domain validation. The existing dense step validates all cells and delegates to the same sparse algebra, retaining a detached array return and compatibility with destructured step calls.

Known limitation: at a very small nonzero flux the donor debit or receiver credit can be unrepresentable in Float64. The transaction refuses atomically, rather than silently erasing mass. Reproduced at step 18 with a 128-cell chain, unit volumes/slope/conductance, all masses 1 kg except cell 64 set to 2 kg, dt=.125 s. No long-horizon guarantee; next milestone is a conservative residual/precision contract, not arbitrary zeroing. No pressure forces, angular momentum, dynamic mesh, flux reconstruction or Origins integration. Experimental native source only.

Run `node --test tests/fluids-aequilibrium.test.js tests/fluids-fluxus.test.js` and `node examples/fluids-aequilibrium-benchmark.js`.

## XIV — opt-in reference residual transport

`residualTransport:true` uses RESIDUUM's exact dyadic population-weight ledger
through the existing FLUXUS compiler and local scheduler. The standard path
and its precision refusal remain unchanged. The reference passes the
256-step reproduction with exact closed basis balances but costs more and
does not remove rounded-pressure limitations. See [RESIDUUM](RESIDUUM.md).
