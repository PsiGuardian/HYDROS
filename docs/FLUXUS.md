# FLUXUS — experimental conservative moment transport

Native opt-in module `fluids-fluxus.js`, explicit import `createMomentFluxPlan`. Reuses DISPERSIO rather than implementing a second moment algebra. CODEX XXI AGGREGATIO, XXII MULTIPLICATIO, XXVI REDISTRIBUTIO, XLIII DISPERSIO, XLIV ECONOMIA, Le-Cartel revision b288c389bd927fb71e5a3d2a111a3909df02c8df.

`createMomentFluxPlan(cellCount, faces)` compiles prescribed directed mass rates. Each face descriptor has integer `from`, `to` (distinct zero-based control-volume indices), finite positive `rateKgPerS` and optional positive integer `multiplicity` (default 1). Same ordered pair rates are summed. Rates and geometry remain fixed for the plan lifetime; caller must recompile when they change. Caller certifies that multiplicities describe disjoint physical subfaces and that all rates between the same pair sample the same donor velocity distribution. No duplicate geometry detection, area or volume reconstruction. `inspect()` exposes descriptor count, represented face count and grouped interfaces.

`plan.step(states, dt)` takes an array of immutable HydrosVelocityMoments or null (zero mass) and returns detached `states` array plus grouped-transfer and affected-cell counts. dt is a finite positive interval in seconds; no hidden clock. All outgoing transfers sample the initial donor, not material received in the same step. Total outgoing mass may not exceed initial donor mass. Invalid input, nonrepresentable debit/credit or overflowing moments reject the whole transaction; source objects and array are unchanged. Untouched moment objects are shared because their observable state is immutable. No material inventory ownership, external sources or boundary sinks. Array validation and copying remain O(cellCount); grouping does not remove this cost.

The new DISPERSIO `massKg` getter and `massPortion(massKg)` implement proportional statistical transfer: mean unchanged, extensive tensor scaled by mass ratio. A portion or mixed result has count=1, representing one continuum summary, not the original particle count. Do not use this metadata to infer a pointwise dispersion bound. Retain the original detailed populations separately only if a distinct caller contract requires them. The original population is not mutated. In exact arithmetic, synchronous proportional donor mixing conserves total mass, vector momentum and all six extensive raw quadratic velocity moments, including total kinetic observable. Mixing changes the partition of resolved/unresolved kinetic energy, not heat. Floating arithmetic entails rounding, underflow and order sensitivity; no directed-rounded certificate.

This is a first-order statistical transport contract with externally supplied mass rates, not a velocity-dependent numerical flux, incompressible flow solver, equation of state, free surface or pressure closure. It does not preserve spatial detail, angular momentum or arbitrary higher moments; it does not evolve positions, resolve shear, or enforce density/volume compatibility. Coarse-to-fine fan-out is an abstract connectivity test, not a qualified geometrical AMR interface. Pressure work, staggered MAC restriction/prolongation, conservation at moving/refined boundaries, flux reconstruction and physical stability conditions remain open. No Origins vendor integration or advertised qualified capability.

Run `node --test tests/fluids-fluxus.test.js` and `node examples/fluids-fluxus-benchmark.js` locally. Benchmark compares against an explicit ungrouped raw-moment loop, not an already optimized fine-grid solver. Wall time includes plan construction, evolution and final moment observation.

## XIII — sparse transfer transaction

The existing dense step now delegates to `stepSparse(read,dt)`, which returns a Map of changed cell moments and work counts without scanning or copying the domain. The read callback must represent a stable initial snapshot; untouched state is the caller's responsibility. The dense entry point retains full input validation and detached output. See docs/FLUIDS-AEQUILIBRIUM.md.

## XIV — reference residual transport

`stepResidualSparse(read,dt)` is an opt-in alternative algebra for compiled
interfaces, operating on immutable HydrosResidualPopulation states. Exact
paired debits and credits of dyadic population weights, with quantized
proportional splitting. Original moment transport remains unchanged. See
[RESIDUUM](RESIDUUM.md) for the ownership, observation and precision contract.
