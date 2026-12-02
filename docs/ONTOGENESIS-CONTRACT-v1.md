# ONTOGENESIS — mechanical lifecycle contract candidate, revision 1

Status: experimental C01 and C02 implementation; C03/C04 reduced resting transfer implemented experimentally; remaining lifecycle contracts proposed, not released runtime APIs. Based on HYDROS 501b704870bca0b0f5fbac1bf0ac368bd76b4edf and MORPHOS feedback. CONFLUENTIA/HC qualification is queued at the time of writing. Keep the stable version and existing PHYSICAL WORLD v5 limits. Do not start a parallel material or locomotion world.

## Authority and boundary

HYDROS owns material stocks, physical bodies, geometry admission, mass/inertia, constraints, contacts, motor budgets, time, receipts and native replay. MORPHOS proposes topology/shape/region associations and projects admitted observations; a proposal is not permission to mutate a body. ZETA owns biological and cognitive decisions; a biological event alone cannot mint mechanical mass or energy. COUPLING submits native transactions against a known revision and projects only committed results. ARKHE consumes committed observations.

Each lifecycle command is a single PHYSICAL WORLD transaction with id and expectedRevision, executed on a private candidate snapshot. A retry of the identical serialized command returns the original receipt and no new mutation; reuse of an id with different content or a stale revision is rejected. All material, mechanical, owner, controller and observation invariants must pass before publishing. Failed operations must leave state, journal, time and budgets unchanged. No hidden time advance during a topology transaction. Actual movement/transport must use the native advance and material handling operations; no teleportation. Cross-provider atomicity is not implied by the native transaction.

## Contract registry

| ID | Operation / semantics | Status |
| --- | --- | --- |
| ONT-C01 | admit-anatomy: map existing stationary nonporous solid stocks to bodies, attach native joints and optionally bind a supported controller | Implemented experimentally; tests queued |
| ONT-C02 | create-actor: create identity and backed reserve within the same transaction, optionally admit anatomy | Implemented experimentally; native and pinned cross-provider tests pending |
| ONT-C03 | assimilate-material: local transfer from an eligible source stock into a mapped anatomical stock | Reduced implementation combined with C04 in grow-anatomy |
| ONT-C04 | grow-anatomy: atomic material transfer + geometry + inertia + joint remap | Reduced resting primitive body implementation; joint migration pending |
| ONT-C05 | reconfigure-anatomy: conservative changes of graph, controllers and attachment associations | Reserved proposal |
| ONT-C06 | retire-anatomy: stop active control, settle/explicitly release grips, retire motor authority, preserve physical matter and bodies | Reserved proposal; current release-anatomy is only unbinding after explicit detach and absence of grip references |
| ONT-C07 | restitute-material: explicit conservative body-to-stock conversion, with physical momentum/energy destinations and reference cleanup | Reserved proposal |

Names assimilate-material and C05–C07 are design identifiers, not runnable commands. C03 uses the combined grow-anatomy transaction. No new unsupported commands are exported. Current remesh-resting-body is only a same-volume geometry operation on separated unowned resting primitive bodies.

## Required proposal data (not an accepted DTO yet)

All future mutations identify exact actor/body/slot/joint IDs, source and destination material references (id + revision), integer grams by constituent and phase, explicit authority for the debit, proposed shape/pose constraints, endpoint/attachment mapping, expected pre-state revision and controller handling. New IDs must be unique; a retired identity must not silently refer to a different organism. Tombstone policy and ID migration must be implemented before identity reuse. The transaction receipt must expose actual additions/changes/removals, stock deltas, momentum and energy exchange terms, motor debit, controller transition, native rejection or success, and committed revision. Observations must use the same revision; no fabricated delta on retry.

## Conservation obligations

For a closed material world and every constituent k, sum over all stocks M_k(after) - M_k(before) = 0 in exact integer grams. Chemical transformation/phase change requires its own admitted law and ledger; the initial simple assimilation is solid-to-solid transfer only. Each mapped body's mass is its stock total / 1000 kg. Geometry volume must match admitted solid volume. No double counting donor stock, body or actor. Capacity, reach, physical contact/transport witness, material ownership and native overlap checks apply.

New actor reserve must be backed by an explicit funded transfer (or zero reserve), not a new independent initialWorkUJ supplied by the caller. C02 preserves the aggregate remaining + spent work against genesis and synchronizes primary actuator ledgers. Every v5 audit now checks this aggregate against genesis. No imports or account deletion are supported. Individual initialWorkUJ is the current allocated lifetime budget (spent + remaining), not immutable issuance history; immutable genesis and journaled transfers retain the original issuance evidence. Keep reserve transfer separate from mechanical work debit and heat; no assumed conversion of biological micro-reserve points into joules.

For a mass transfer between two represented moving bodies, define P=sum m*v and L_O=sum (r_cm cross m*v + L_cm) about the same inertial origin O. Account for donor and receiver linear/angular momentum, any transfer carrier, and explicit boundary impulse/torque. Do not preserve velocity blindly while adding mass or overwrite angular momentum. Unmapped stocks do not currently have complete mechanical momentum: a first growth experiment must use a supported, quiescent, locally contacted stock with an explicit admission/exchange model; otherwise reject. Existing admission reports introduced potential energy, not a unified material/mechanical energy certificate.

Recompute inertia from native geometry and mass distribution; do not infer homogeneous density where the registered model is insufficient. Report changes of kinetic, gravitational, elastic and constitutive energy where modeled, plus external work, dissipation/export and residual. No increase in mechanical energy without an accounted source; no energy claim for unmodeled chemistry or deformation. Joint anchors and limits must be validated against the new geometry, constraint impulses must remain bounded. Topology changes invalidate native caches/handles and affected controller memories; rebuild explicitly rather than silently resetting poses or issuing extra energy. Moving remesh, live-tissue mass transfer and nonrigid deformation remain unsupported until these obligations have implementations.

## Retirement semantics

Stopping a controller is not deleting matter and is not biological death. Preserve bodies, mass, inertia, gravity, contact geometry and the applicable passive constraints. Release or transform active grips and ownership only through native transactions, preserving the ledger and accounting for stored constraint energy. Retained historical grip references currently block release-anatomy. Do not delete mapped material or discard residual momentum; restitution is separate and requires a physical destination. A native refusal remains a refusal of the entire transaction until fault isolation is qualified.

## Morphology and controllers

Admission is species-neutral but not a locomotion certificate. A connected graph with four branches does not demonstrate quadrupedal gait. Bilateral STABILITAS/HOMOEOSTASIS is the first reduced test controller. Other topologies may be admitted without a locomotion controller. A future quadruped contract must specify supported limbs and support geometry, phase/contact witnesses, actuation mapping, force/torque budgets, balance and recovery, and independent qualification. No substitution of visual poses or scripted translation for native motion.

## Qualification order and exit gates

1. Execute existing HC and CONFLUENTIA native recipes: admission, one-sample and four-sample locomotion/grasp, shared object and construction links, replay, packed/reference comparison and pinned MORPHOS/COUPLING projection. Record exact commits and test results, including refusals. Do not call four samples a gait cycle.
2. Current admission contract: verify constituent/work/heat/latent ledgers and physical clock unchanged; retry and conflict; failure after attempted native joint admission leaves no partial state; generic four-branch graph admitted without a controller. New tests are in tests/confluentia.test.js, executed by existing qualification.
3. Before enabling create-actor, prove funded reserve transfer, actor/actuator coverage, identity uniqueness, rollback/replay and observation deltas in native and cross-provider tests.
4. Before enabling growth, qualify isolated resting material transfer, recomputed inertia, zero-motion conservation, collision and capacity refusal; then constrained topology changes and moving transfer with full momentum/energy witnesses. Repeated growth and replay must preserve totals.
5. Before enabling retirement/restitution, demonstrate continued passive physics, cleanup of all live and historical references, conservative destination transfer and repeated checkpoint recovery.
6. Only after these gates: bilateral carrying gait over complete cycles, multi-actor construction with motion, quadruped controller, long lifecycle and checkpoint campaigns. No claim of general animal movement or real-time populations.

Existing native limits (128 bodies, 32 joints/contractions, 1024 world transactions, 8192 serialized command characters) remain; scalable journal compaction and population limits are separate qualification work. No stable version promotion until test evidence exists.

## ONT-C02 experimental runtime contract (version 1)

PHYSICAL WORLD v5 accepts:
```js
{
  id: "create-child-001", kind: "create-actor", expectedRevision: world.revision,
  newActor: {id:"child", positionSlotId:"existing-solid-stock", reachM:2,
    forceN:100, gripN:100, gripFriction:0.5, torqueNm:10},
  funding: {fromActorId:"parent", workUJ:20000000},
  // optional: anatomy:{primaryBodyId, segments, joints, controller}
}
```
An existing donor is mandatory even for zero funding. Anchor is an existing positive unmapped, unreserved, nonporous solid bulk stock within donor reach. The recipient position derives from it, not from caller coordinates. Optional anatomy primary equals anchor and every segment is within donor reach; admission reuses C01. No material transfer, new slot, or biological synthesis. Unbound registration creates only an actor account and location, not a rigid body; only the optional admission creates mechanical representation from existing stocks. An unbound actor can use existing spatial matter operations under their existing access guards. No identity deletion/reuse. Future physiological authorization belongs to a separate contract.

For transfer T: donor remaining and allocated initial decrease by T; recipient initial and remaining equal T; spent amounts unchanged. This is a reserve reallocation, not work consumption, heat transfer, or modeled physical energy transport. Source reserve is the only funding source; no new workUJ field in newActor. Ledger totals, constituent masses, heat/latent energy and physical clock are unchanged. Mechanical potential introduced on optional admission is reported by the existing C01 receipt and is not certified as a closed material/mechanical energy transfer. Donor actuator is synchronized before native admission; all owner ledgers synchronized and audited before commit. No increase in cardinality limits. Command replay and idempotence use the existing journal. Five tests added for prior spent work, bound donor, zero reserve, chained transfers, tampered aggregate, refusal atomicity, observation and pinned integration. Tests pending. No stable version promotion.

## ONT-C03/C04 — reduced native resting growth, version 1

One transaction `grow-anatomy`: actor, from (mapped unowned solid source body), to (owned anatomical target body), constituent index, positive integer grams, sourceShape and targetShape. Both bodies must exist in the same world, touch by native manifold, be at exact translational and angular rest, and occupy the same gravitational potential per kg. Both must be nonporous homogeneous solid stocks of the same constituent, and both must remain positive mass. Only centered homogeneous box or sphere geometry. No active links, joint or grip references on either body, no locomotor binding on recipient. No coordinates supplied. Native material transfer debits existing handling work and respects access, stock and capacity. The kernel reconstructs each body from new exact stock mass and proposed volume-compatible shape, computes native inertia, and rejects new penetration (existing penetration not increased, cap .0001 m). World cache is invalidated via normal transaction commit. Actual mass/volume/inertia before/after, exact constituent balance, zero momentum and angular momentum change at rest, work debit, zero mechanical energy residual within 1e-8 J, same clock, same heat/latent budgets. This is a reduced transfer at a contact boundary, not a physical transport trajectory or synthesis of tissue; handling work is an existing ledger charge, not a constitutive dissipation model. No live anatomy migration, moving transfer, new slots, zero-mass source removal, phase/chemical changes, or multi-segment growth. Three new qualification tests (including repeated transfer, replay, observation, inertia analytic comparison and atomic refusals); pending CI. No stable version promotion.
