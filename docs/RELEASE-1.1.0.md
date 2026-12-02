# HYDROS 1.1.0 — CONTACT (bounded standalone distribution)

This stable distribution preserves the historical APIs and adds tested isolated sphere-impact and rigid-geometry primitives. It ships the reduced physical-world research ports as **experimental opt-in APIs**, not as completed 1.2–2.0 milestones. Stable packaging does not mean engineering-certified physics or validated consumer integration. No existing game snapshot migration is asserted.

## Scope
- Stable added primitives: contactPort v1 (isolated sphere impact) and rigidContactPort v1 geometry/inertia and isolated impact/free step within documented bounds. Numeric approximations and refusal conditions remain part of the contract.
- Experimental: contactWorldPort, orientedWorldPort, spatialMatterPort, manipulationPort, axialLinkPort, transmissionPort, thermophasePort, physicalWorldPort; see their specific documents. No compatibility guarantee for experimental state schemas across later releases.
- No changes to historical physiological ports. No external framework dependency.

## Release gates
Source hardening commit 7e17eec664560d75045160b7edc7bacbc9aba1e3: 340 native tests passed, zero failed/skipped. https://github.com/PsiGuardian/HYDROS/actions/runs/46834300088
Benchmarks succeeded: https://github.com/PsiGuardian/HYDROS/actions/runs/46834300234
The release workflow verifies version consistency, reruns the native suite and both physical benchmarks before publishing a tag and GitHub release. Tests do not certify all model properties.

## Versioning and host compatibility
The standalone repository now generates release.js from package.json with npm run version:sync, checked with npm run version:check. The external assembled workspace manifest and any consumer version pin must be synchronized by the owning integration maintainer before adoption; neither COUPLING nor ARKHE is changed here. Legacy HydrosSession engineVersion 1.0.0 describes its preserved checkpoint contract, not the package release version.

## Remaining research
The original 2.0.0 acceptance gates remain in PHYSICAL-MANIPULATION-ROADMAP.md and PHYSICAL-CANDIDATE-VALIDATION.md. No claim of robust CCD, persistent manifold, arbitrary stack safety, volumetric excavation, calibrated binder dynamics, resolved thermal-hydraulic coupling, general mechanisms or validated durable cross-framework integration. Do not deploy experimental ports as safety-critical simulation.

Initial release verification at 576dab6 failed two historical tests that pinned the package version to 1.0.14. Correct the assertions to compare with the authoritative package manifest, retaining HYDROS_PORT_VERSION=1 and every physical assertion. The release workflow must pass again before publication.
