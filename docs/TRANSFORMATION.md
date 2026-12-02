# TRANSFORMATION 0.7.0 — closed inventory and ideal fabrication primitives

## Scope and authority

An independent opt-in ES module. `HydrosTransformation` owns an inventory and a work-budget ledger, initially seeded by a trusted host. It does not import MORPHOS, ZETA, ARKHÉ, or alter the legacy MATTER inventory. Registry descriptors are pinned by a private copy of a MATERIALS v1 snapshot. No new material ID is manufactured by a transaction. No fixed catalog of recipes or artefacts. A substance or a pre-existing composite may be held in inventory; no chemistry, composite bonding or constitutive law is inferred by regrouping. New material revisions require a new domain/migration contract (not implemented). There is no implicit external flow, replenishment, thermal credit, or inventory-to-solver conversion.

## Data and units

Config `{materials,owners,items,policy}`. Owners `{id,energyUJ,capabilities}` with nonnegative safe-integer microjoules and an explicit allowlist of primitive operation names. The host authenticates the actor; this module checks ownership and declared capability, not identity or real tool availability. Initial items are trusted inputs, not evidence that a material was already fabricated. An item `{id,owner,kind,parts}` holds one `piece` or a flat `assembly` of at least two parts. A part `{ref,massG,shape,waste}` has a MATERIALS `{id,revision}` reference, strictly positive integer grams, a boolean waste flag and either `shape:null` (bulk) or `{kind:'cuboid',sizeMm:[x,y,z]}` (positive integer mm). A shaped item requires known declared density and a mass/volume ratio inside its declared interval: rho = 10^6 m_g / V_mm3 in kg/m³. This is a floating point consistency check, not a density measurement or formal interval certificate. Exact whole-gram constituent plans must be available even for bulk composite lots. Unknown bulk may be held and split; unknown density prevents cuboid validation. No geometry transform, pose, visual material, joint or socket is inferred.

Policy `{splitUJ,assembleUJ,disassembleUJ,cutUJPerMm2,source}`: strictly positive safe-integer costs, declared by host, not automatically supplied by material density or rupture strength. Units of cut coefficient: µJ/mm² (= J/m²). Costs are deliberately simple illustrative engineering policy; no calibrated fracture physics. Transfer is bookkeeping and consumes no simulated energy. Spent work budget is a separate account, not heat or real total thermodynamic energy. No claims of physical feasibility beyond the supported ideal model.

## Operations

All commands contain `operationId`, `actor`, `kind`, `inputIds`; additional fields below. All input lots must be currently owned by actor. Non-transfer operations consume entire input lots and produce new never-before-used IDs; transfer keeps the same ID. Operation IDs are never re-used with a different normalized command. Output order matters. `preview` validates but does not reserve anything; `commit` revalidates current state.

| Kind | Additional fields | Effect |
|---|---|---|
| transfer | `recipient` | move one item to existing owner; preserve ID and constituents |
| split | `outputIds`, `portions:[{massG,waste},...]` | partition one bulk piece exactly; same ref; output masses sum to input; waste cannot become non-waste |
| cut | `outputIds` (2), `axis` (0..2), `atMm` | ideal planar cut of a cuboid, homogeneous density, zero kerf, no material loss; integer mass proportional to length |
| assemble | `outputIds` (1) | group 2..64 pieces without creating bonding, pose or mechanical topology; preserve all part descriptors |
| disassemble | `outputIds` (one per part) | separate a flat group in recorded order; preserve all part descriptors |

For a cut of a length L at l: m1=m*l/L, m2=m-m1. Exact divisibility is tested with BigInt. Volume is conserved exactly in integer mm³ by construction. Cut work = transverse area * configured rate; all costs computed before commit. No cutting dust, kerf, tool wear, actual fracture or heat model. The same ref and pinned revision survive operations; thus exact conservation by reference also implies conservation of its immutable constituent fractions. Grouping does not turn a bundle into a laminate or rigid object. Waste remains a counted material, not a sink. Explicit recovery, welding, bending, chemical reactions and true material processing are future extensions.

## Ledger invariants

For each pinned material r, sum of all live parts with ref r, including waste, equals initial sum (integer BigInt aggregate). Per owner remaining and spent work budgets are exact nonnegative safe integers; global aggregate uses BigInt. Initial work budget = remaining + spent. Report encodes aggregate integers as decimal strings for JSON. This is a budget balance, not a full energy conservation law. `assert()` independently scans live inventory and compares to initial totals; transaction staging checks per-ref balance for affected inputs/outputs before committing. No full-inventory scan in the commit path. All state and receipt responses detached. Mass and cost checks are independent of any graphic result.

## API, protocol and persistence

`new HydrosTransformation(config)`; `preview(command)`, `commit(command)`, `receipt(operationId)`, `get(itemId)`, `list(owner?)`, `report()`, `assert()`, `snapshot()` and `HydrosTransformation.restore(snapshot)`. Failed operations throw and leave state unchanged (normal JS execution, excluding process failure/out-of-memory). Successful retries return the original detached receipt even after later operations consume its outputs; this is not a current possession certificate. Conflict if same ID with different normalized content. Receipts include complete before/after items and the exact cost. `snapshot` contains initial config, journal and redundant current state. Restore replays and compares the state; rejects duplicate journal entries and inconsistencies; not cryptographic authenticity. JSON serialization follows the emitted canonical object order; external arbitrary property reordering of redundant state is not supported. No durability or concurrency guarantee across processes, trusted-host credentials, database transaction, or network authentication. Use a single authoritative instance and atomically persist its snapshot with associated geometry and physical checkpoints at the host. A preview is not a lock. Protocol v1 `{id,version:1,command,args}` responds `{id,version:1,ok,value}` or `error`; command list in `capabilities`. Worker supports browser and Node worker_threads; single synchronous request handler. The browser lab is a local synthetic fixture, not a live civilization.

Limits: 20,000 lifetime item IDs, 10,000 committed operations, 1,024 owners, 64 parts/command, 10^12 g per item, 100,000 mm per dimension, per-owner energy <= MAX_SAFE_INTEGER µJ. Restore cost grows with journal; no automatic compaction. Large external payloads must be bounded by host before parsing. No new dependencies.

## MORPHOS / COMPILER

R1 contracts (02, 04, 07, 08) were inspected. The host translates proposals into supported primitive commands, independently validates topology, geometry and material/tool conditions not covered by this model. Do not equate preview or grouping with physical certification. Committed output IDs can be mapped to MORPHOS instance/design references; consumed input IDs invalidate their corresponding physical/visual representations. Transfer keeps ID; assembly creates a new group ID. Geometry mapping, binding of design revisions, actual recompile and global cross-engine atomic commit remain host responsibilities and are not implemented here. A cut outputs explicit dimensions and pinned references, but no automatic node mass mapping to STRUCTURE. COMPILER remains immutable in topology; host must reinstantiate affected physical worlds after real topology changes. Do not add a new MATTER debit for already inventoried mass. No other framework is changed.

## Reproduction

`npm test`, `npm run benchmark:transformation`, `npm run serve`, then `lab/transformation.html`. Tests cover 99 exact cube cuts, rollback, idempotency, ownership, capability, revisions, unknown properties, waste, JSON restore, large global totals, and real Node worker communication. Benchmark: 1,000 group/separate cycles after one cut and split, 2,002 successful transactions and 1,000 duplicate retries; compare full replay and conservation, not a real fabrication throughput benchmark. Results in `results/transformation/`. Browser interactive validation not performed. No Lean certificate.
