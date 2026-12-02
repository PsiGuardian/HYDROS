# VALIDATION 0.9.0 — scientific and software audit

## Scope

This release audits selected observables and invariants of the existing numerical models. It is not validation against physical laboratory measurements, certification for real engineering, a general PDE proof, or a full security audit. All historical tests remain in the suite (217, plus 21 new tests). The original 0.8.0 archive is unchanged. No external framework is modified.

## Independent audits (port v1)

- `auditMatter(terrain,snapshot)`: historical MATTER restore, then BigInt totals for each of the four legacy stock slots and heat; 120 g and 60 J per completed experiment. This is separate from TRANSFORMATION.
- `auditInventory(snapshot)`: replay via TRANSFORMATION and independent BigInt accumulation from initial and current items keyed by pinned revision; sum of remaining and spent work budgets, not a thermodynamic energy balance.
- `auditMechanics(snapshot,{energyTolerance=1e-4})`: restore, recompute kinetic and linear reference-direction elastic energy (EA/(2L) times squared projected displacement), compare to solver report and explicit energy-residual budget.
- `auditMultiphysics(state,{energyTolerance=1e-4,divergenceTolerance=1e-10})`: restore/validate legacy joint state; compute fluid kinetic energy and momentum directly from MAC face velocities and cell mass, thermal energy from rho cp V T, solid kinetic, axial, angular and contact potential energies from geometry/active bars, solid reservoir energy, masses and discrete backward divergence. Compare reported observables with independent formulas (scaled disagreement <=1e-10, unit floor). Report absolute joint residual and scaled divergence. Do not repair state, heat or mass.
- `auditClosedInterval(before,after,{energyTolerance=1e-4,momentumTolerance=1e-9})`: same declared epoch and config (except viscosity), endpoint audits, no fixed supports/planes, endpoint forces, gravity, acceleration, power or boundary flux; external ledger increments near zero. Compare mass totals, momentum and energy across interval, explicitly including fracture loss. Endpoints and ledgers are not an authenticated history; an intermediate change may not be detectable. Explicit closure and known host history are required for an actual conservation experiment.

Malformed snapshots throw via existing restore. A valid-shaped snapshot with an excessive residual can yield `pass:false`. Diagnostics are not mandatory on every step and never change the simulated state. Absolute tolerances are chosen for the synthetic benchmarks; scale and units must be selected by the host for other problems. No broad guarantee for large dynamic ranges. Exact integer totals have no floating tolerance. Floating discrepancies can reflect rounding, not necessarily incorrect physics. The audit shares underlying declared constitutive assumptions and does not independently reconstruct event history or prove individual numerical forces are correct.

## Two clock fixes and generic performance change

THERMOS pair coupling previously used 1e-12 relative clock tolerance, MULTIPHYSICS 1e-10. At large clocks this accepted substantial mismatches. Both now use 64*Number.EPSILON*max(1,abs(t1),abs(t2)), including end-clock checks. This is a conservative floating-resolution heuristic, not exact synchronization or arbitrary-precision time. A legacy mismatch formerly accepted can now be rejected. No time rescaling or silent alignment. Regression tests construct large-clock states with artificial mismatch to test this contract, not to claim billion-second simulations. MULTIPHYSICS reuses the reports returned by FLUIDS and THERMOS step and the already available starting velocity arrays. No change in numerical schedule or equations. Three measured general-case medians include a slowdown and a near tie; no general speedup claim.

## Continuous uniform drag trajectory

`compileUniformDrag(state,horizon=100)` returns an immutable plan with `sample(elapsed)` and `checkpoint()`; `restoreUniformDrag(checkpoint)` revalidates and recompiles. One mobile linked node, no other nodes, bars, hinges, contacts, planes, damping, gravity, loads or fluid acceleration. Fluid face velocities and temperature exactly uniform, thermal power and boundary flux zero, no solid-fluid heat conductance, no viscosity feedback. Constant properties and fixed links throughout horizon. A fluid with zero gradients has no viscous dissipation or pressure gradient in the declared periodic model. Uniform dissipation deposition preserves uniform temperature in the continuum model. z motion is free. Envelopes bound positions, velocities and temperatures; these checks are floating-point heuristics rather than rigorous interval enclosures. Invalid regime throws; host may explicitly use `advanceMultiphysics` instead.

Let m, M be solid and fluid mass, r0 = vs0 - vf0 (planar), U = (m vs0 + M vf0)/(m+M), mu = mM/(m+M), lambda=d/mu. Then

- r(t) = r0 exp(-lambda t)
- vs(t)=U+M/(m+M) r(t), vf(t)=U-m/(m+M) r(t)
- xs(t)=xs0+Ut+M/(m+M) r0 (1-exp(-lambda t))/lambda (planar); z=xz0+vz0 t.
- Qd(t)=mu |r0|² (1-exp(-2 lambda t))/2; Tf(t)=Tf0+Qd/Cf.

At lambda=0 the integral is t. Implementation uses expm1 and the zero-product limit to reduce cancellation. In exact arithmetic total planar momentum is (m+M)U, and kinetic energy equals (m+M)|U|²/2 + mu|r|²/2 + unchanged z kinetic energy. Expanding these expressions cancels cross terms, proving the isolated energy identity Qd = K(0)-K(t); adding Qd to thermal energy gives conservation. These algebraic derivations are mathematical identities under the stated model, not machine-checked Lean proofs or rigorous rounding-error certificates. The continuous solution includes drift exactly in real arithmetic, unlike split numerical drift. The plan returns observations and interval energy, not a legacy numerical snapshot; no fabricated substep counts. No integration with general COMPILER or auto fallback in this port.

## Reproduction

```
npm test
npm run benchmark:validation
npm run benchmark:compatibility -- ../HYDROS-Physics-Framework-0.8.0
```

The compatibility script requires the separately extracted original release. It compares 36 initial joint results, 36 JSON continuations and 36 legacy thermal pair results with deep equality. It also compares three complete mixed-vortex cases and records five alternating timing pairs per resolution. Benchmark: 36 preselected factorial cases (3 grids × 3 drag coefficients × 2 conductances × vortex on/off), 0.5 seconds and 25 ms windows; 100 endurance checkpoints over 10 seconds, with 10 JSON roundtrips; independent inventory replay after 200 transfers; five drift refinement cases. All individual cases including any failures are recorded in benchmark.json. The performance experiment uses 40 equally spaced observations over 2 seconds, a 10 ms maximum numerical window, five repetitions after warmup, same requested targeted fields (numeric internally constructs complete reports). Analytic compiler setup and sample time separated; no final full-grid restitution or conversion to legacy snapshots; no direct comparison to an optimized pair-only exact reference, which is already equivalent to the new formula. Timings are local Node.js wall time and not smartphone measurements. The speedup is workload-specific.

## Remaining integration gates

General persistent multiphysics solver storage, resolved fluid-solid surfaces, bidirectional dynamic thermoelasticity, phase changes, model calibration, event certificates, authentication/durable transactions and cross-framework orchestration are not implemented. Lean/lake not installed in the validation environment; no formal machine check. Browser interactivity and mobile performance not validated. New lab is a small local demonstrator; syntax checked and physical paths covered in Node tests. 1.0.0 should stabilize supported contracts and identify missing capabilities, not declare all physics solved.
