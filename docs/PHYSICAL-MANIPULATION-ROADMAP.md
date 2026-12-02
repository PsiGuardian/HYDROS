# HYDROS — Autonomous physical manipulation and material transformation programme

Status: audited planning baseline; no new solver claimed. Baseline 1.0.14, commit 1ff19a2b3e53a83858fb7659a4b1204d8a54131a. Native tests on that commit succeeded: https://github.com/PsiGuardian/HYDROS/actions/runs/46806906257. Static review of contracts, relevant source interfaces and selected test declarations; not a new numerical validation.

## Existing foundations and gaps

| Capability | Reuse | Gap |
|---|---|---|
| Local access | kinematics.js, kinesis.js, natura.js, natura-reserves.js; docs/KINEMATICS.md, KINESIS.md, NATURA-v2.md | Static admission and food-specific portable stock are not general dynamic grasping; world-geometry.js is a historical scenario fixture, not a generic mutable terrain |
| Inventory | ledger.js, transformation.js, tests/transformation.test.js | MATTER legacy stock and closed TRANSFORMATION domains are separate; transfer is bookkeeping, cut is ideal zero-kerf, assemble is unbonded grouping |
| Materials | materials.js, docs/MATERIALS.md | Revisioned open descriptors and ideal composite estimates; no transactional evolving mixture, moisture, plasticity or calibrated bond law |
| Mechanics | mechanics.js, structure.js, tests/structure.test.js | 3D nodal elasticity and declared frictionless penalty contacts; no general rigid-body rotation, friction, automatic contact discovery or dynamic topology |
| Fluids | fluids.js, docs/FLUIDS.md | Periodic 2D incompressible MAC; no free surface, vessel geometry, infiltration or terrain boundary |
| Thermal | thermos.js, multiphysics.js, docs/THERMOS.md, MULTIPHYSICS.md | Sensible heat and reduced reciprocal coupling; no latent heat, phase change or resolved moving interfaces |
| Performance | structure-causality.js, structure-analytic.js, structure-multiscale.js, structure-compiler.js | Exact admitted stationary states and declared independent islands; no approximate sleep or dynamic topology invalidation |
| Public integration | integration.js, docs/INTEGRATION.md | Atomic in-memory transactions, replay; no automatic binding of stock to mechanics or durable cross-process commit |

## Autonomous candidate release order

Versions below are proposed targets, not published releases; independent of any game milestone. Preserve physiological modules, snapshots, prior contracts and research trajectory. New ports opt-in and separately versioned; do not hand-edit generated release.js.

| Target | Scientific milestone | Acceptance gate |
|---|---|---|
| 1.1.0 CONTACT | Generic 3D rigid-body contact primitives, gravity, impulses, friction, bounded broadphase, rotation | Analytic collision, sliding and static balance references; angular momentum and energy residual; no hidden penetration correction energy |
| 1.2.0 MANIPULATION | Force/torque-limited grasp, push, pull, carry, release; attachment constraints; reachable swept volume | Overload, blocked path, slip, failed grip and release under gravity; actual work and reaction ledger |
| 1.3.0 TERRAIN | Local conservative mutable granular stock/volume, excavation and deposition | Exact constituent mass, finite source, occupied-volume update, refusal beyond access or budget; initially explicitly reduced terrain columns |
| 1.4.0 CONSTITUTIVE | Transactional solid/liquid mixing, moisture, porosity, compaction, adhesion and separation; open property laws | Same inputs and state imply same properties independent of names; uncertainty and missing coefficients explicit; material/energy balance |
| 1.5.0 HYDRAULICS | Gravity-driven free-surface reduced flow, storage, pouring, channels, infiltration | Hydrostatic equilibrium, tank filling/draining, conservative wet/dry fronts, no negative volumes; refinement/error study |
| 1.6.0 THERMOPHASE | Sensible/latent heat, evaporation/condensation, drying and resulting constitutive changes | Closed mass incl. vapour and energy balance, reference phase equilibrium, rate sensitivity; no arbitrary drying timer |
| 1.7.0 TOPOLOGY | Dynamic contact/constraint graph, bonding, joints, fracture, fragmentation, cutting, drilling, abrasion, repair | No duplicate mass, work and waste accounted, local invalidation; supported stack and load/failure tests |
| 1.8.0 MECHANISMS | Composition of generic mechanical constraints, rotational transmission and load paths | Lever, axle, pulley and gear fixtures as verification only, never automatic artefact creation; force/torque and work ratios |
| 1.9.0 ADAPTIVE | Spatial activation, conservative coarsening, certified or explicitly bounded sleep, incremental compilation | Differential reference tests, wake on contact/load/topology/thermal change, CPU/RSS and error vs same observation schedule |
| 2.0.0 PHYSICAL WORLD | Unified transaction/identity contracts and end-to-end verification | Full native regression, persistent replay, independent audits, standalone excavation-to-assembly scenario; no implied universal physics |

Benchmarks and conservation tests start at CONTACT, not at ADAPTIVE. Mechanical connection may be introduced incrementally earlier as needed; TOPOLOGY is the generalization gate. A small end-to-end fixture starts early and grows with releases. Timing is dependency-based, not a calendar promise.

## Model rules

One authoritative material identity, one mass ledger, geometry is not additional mass. Use existing registry references, exact integer constituent accounts where supported, explicit SI conversion and floating numerical error budgets. Every new operator specifies admission, preconditions, finite work, atomic refusal, deterministic ordering, revision checks, output observations, and energy terms. Separate actual mechanical work, declared work budget, heat, stored energy, dissipation and residual. No converting residual into heat. No universal constitutive law from composition alone: explicit model and calibration domain required; unknowns remain unknown.

For closed material domain sum constituent masses is invariant; open boundaries require signed receipts. Energy residual = change in stored energy minus external work and heat plus explicitly exported energy (with consistent signs); report tolerances and convergence separately. Grasp force and torque, contact normal/tangential impulses, friction bounds and attachment strength are physical constraints, not gameplay decisions. Stability must be tested against perturbation and load, not inferred from grouping or zero speed.

## Public contract design (not yet implemented)

Generic operation envelope: contract version, stable transaction ID, expected state revision, physical actor/tool/object IDs, proposed geometric path or operation parameters, declared limits, physical duration. Preview is non-consuming/non-reserving; commit revalidates current state. Result: accepted/refused, reason code, committed revision, actual motion, affected geometry/contacts, constituent transfers, work and heat ledger deltas, numerical residual, changed region IDs, observation uncertainty. Idempotent retries and atomic failure; host owns authentication and durable orchestration. HYDROS imports no game, MORPHOS, ZETA or COUPLING code. External clients propose operations and observe results, never edit authoritative balances.

## Priority acceptance experiment

A standalone scenario provides finite soil, individual stone bodies, water, a generic manipulator and work supply. Excavate a measured soil mass, move stones, collect water into a physically admitted container, mix measured constituents, deposit mixture, place stones sequentially, release supports, observe stability under gravity/load, then reinforce or dismantle. Track every constituent through source, carried, deposited, waste, liquid/vapour as appropriate; measure external work, stored energy, dissipation and residual. Include refusal for insufficient reach, force, water, stock, invalid pose, overload and a deliberately unstable stack. No wall identifier or recipe triggers creation. Fixture runs headless without other frameworks. Report which steps remain unsupported at each increment.

## Governance

Direct main, incremental commits, no force push, no branches. Preserve historic physiology (RESILIENTIA and subsequent research) and existing roadmap; this is a parallel autonomous physical research axis. Full native and consumer validation before stable release. No claim of calibrated engineering safety, formal proof or completed functionality without evidence.

## Implemented candidate ports (current research branch: main)
CONTACT: contactPort, contactWorldPort, rigidContactPort, orientedWorldPort. MANIPULATION: manipulationPort. TERRAIN/CONSTITUTIVE/HYDRAULICS: spatialMatterPort and evaluateMixtureBond. THERMOPHASE: thermophasePort and spatial latent-budget transfer. TOPOLOGY: axialLinkPort and reserved mixture bonds. MECHANISMS: transmissionPort (ideal scalar virtual work only). ADAPTIVE/PHYSICAL WORLD: physicalWorldPort with exact zero-gravity rest gate, material identity binding, revisioned transactions and replay. See module documents. All target versions remain proposed; no stable release or full acceptance claimed. Benchmark scripts record CPU, elapsed time, RSS, candidate/work counts and equal observations; exact rest case is not general population performance.

See [candidate validation record](PHYSICAL-CANDIDATE-VALIDATION.md) for measured benchmark results and remaining acceptance gates.

## Stable distribution 1.1.0
See [release scope](RELEASE-1.1.0.md). CONTACT primitives are released within their bounded contract; advanced physical-world ports remain experimental. This does not close the general CONTACT research gates or subsequent 1.2–2.0 milestone gates.

## Backlog après 1.1.0
Voir [PHYSICAL-BACKLOG.md](PHYSICAL-BACKLOG.md) pour les tâches restantes, priorités et critères d’acceptation.
