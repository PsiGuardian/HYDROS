# HYDROS — Roadmap

- 0.1.0 MATTER — four reference materials, idealized specimens, stock and heat ledger.
- 0.2.0 MECHANICS — linear axial networks, nodal masses, loads, damping and energy diagnostics (delivered).
- 0.3.0 FLUIDS — 2D periodic MAC solver, FFT projection, RK3, convergence and conservation diagnostics (delivered). No claim to resolve the mathematical Navier–Stokes millennium problem.
- 0.4.0 THERMOS — thermal transport, boundary fluxes and one-way energy transfers (delivered).
- 0.5.0 MATERIALS — extensible revisioned material registry, idealized composites, exact mass planning (delivered).
- 0.6.0 STRUCTURE — geometric nonlinear axial networks, discrete bending, explicit penalty contacts and brittle rupture (delivered).
- 0.6.1 ACCELERATION — exact stationary compression, force reuse, deferred diagnostics and independent-state sharing (research patch, delivered). Future causal factorization and bounded reduction remain research.
- 0.6.2 CAUSALITY — exact local dependency graph, force memoization, ordered nodal assembly and dense fallback (delivered).
- 0.6.3 ANALYTIC — admissible continuous direct propagators, conservative event exclusion, random-access trajectories and explicit fallback (delivered).
- 0.6.4 MULTISCALE — independent mechanical clocks, batched analytic islands, guarded ballistic horizons and atomic synchronization (delivered; coupled spatial refinement remains research).
- 0.6.5 COMPILER — persistent strategy selection, lazy analytical states, exact sharing, local invalidation and journal replay (delivered; dynamic topology and coupled reduction remain research).
- 0.7.0 TRANSFORMATION — closed revisioned inventory, atomic ideal cut/split/group/transfer, work budgets and idempotent replay (delivered; physical bonding and general transformations remain research).
- 0.8.0 MULTIPHYSICS — reciprocal mean-mode drag, local thermal exchange, temperature-dependent viscosity and reversible thermoelastic material cell (delivered; resolved fluid-solid surfaces remain research).
- 0.9.0 VALIDATION — independent snapshot/interval audits, stricter coupled clocks, continuous uniform drag trajectory, differential compatibility and benchmark (delivered; general persistent coupling and formal certification remain research).
- 1.0.0 INTEGRATION — versioned universal session API, atomic local batches, replay checkpoints, SDK and Worker (delivered; actual game integration and broader physical models remain future work).

MORPHOS remains a separate future framework, following its own R1 roadmap. HYDROS may validate the physical feasibility of proposed geometric transformations; MORPHOS owns shape representations, anatomy, procedural sprites and caches. See docs/COUPLING.md. ZETA and ARKHÉ are not changed by this release.

## After 1.0.0
MORPHOS R1: GENESIS → CORPUS → IMAGO → FORM → FABRICA → EMERGENCE → INTEGRATION. Adopt the versioned physical contracts while preserving independent repositories. Subsequent HYDROS work may include resolved fluid-solid surfaces, buoyancy, phase transitions, calibrated constitutive laws, general geometry, durable host coordination, interval/event certificates, spatial refinement and a truly coupled compiler. Version 1.0.0 stabilizes the interface for the supported models, not the laws of all physics.

## KINESIS — 1.0.6
Port kinesisPort v1 : admission statique du volume des gestes et trajet à reculons limité. À poursuivre : contacts dynamiques, imitation apprise et animation de corps entier selon les responsabilités du moteur.

## Autonomous physical manipulation and material transformation
See [audited programme and proposed release gates](docs/PHYSICAL-MANIPULATION-ROADMAP.md). This axis extends general physics independently of game milestones and preserves existing physiological work.

- 1.1.0 CONTACT — bounded standalone distribution; isolated contact primitives stable, advanced world ports experimental. See docs/RELEASE-1.1.0.md. General contact and subsequent roadmap acceptance remain open.


### GENERALIZATIO I — état candidat

TER-11/H01 : support multifacettes en lecture seule testé ; collision continue, réactions, portance et intégration dynamique ouverts ; RSL-04/05 non corrigés.

### THERMOMECHANICA · 1.5.19 candidat

THM-01–16 : see [contract, status and gates](docs/THERMOMECHANICA-v1.md). Native thermal-cohesive energy coupling, multi-DOF joints, fatigue, crack propagation and RSL-04/05 remain open.
