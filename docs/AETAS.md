# AETAS v1 — candidate, first increment

Independent, opt-in regional functional-damage model. No medical fidelity, lifespan clock, automatic death, proof of whole-organism survival, or conversion of normalized reserve points to SI joules.

## State and transaction

The state stores only ordered region IDs and damage in integer parts per million (0–1,000,000). Region identity must match the input order. The caller supplies authoritative local reserve micro-points, repair reagent grams, deficits and desynchronization in ppm, and an explicit local repair limit. No second stock is persisted. Rules are explicit nonnegative integers; the reserve and material unit costs are strictly positive. Inputs are bounded to 32 regions, 100 million reserve micro-points and 1 billion reagent grams per region. No implicit default rates.

For each region, with S=1,000,000:
- requested damage = baseline + floor(deficit * deficitGain / S) + floor(desync * desyncGain / S).
- actual damage = min(S - D, requested damage).
- repair = min(D + actual damage, repairLimit, floor(reserve / reservePerUnit), floor(material / gramsPerUnit)).
- D' = D + actual damage - repair.
- reserve' = reserve - repair * reservePerUnit; material' = material - repair * gramsPerUnit.

All arithmetic uses bounded safe integers (products <= 10^12); no rounding of inputs. Degradation saturates explicitly. Repair is after degradation, not simultaneous. The step is pure and returns detached state, residual stocks, and regional receipts. It neither mutates nor commits the host's inventories. The host must atomically debit the authoritative stocks and allocate reagent spent to an explicit repair-products material ledger. Reagent is not modeled as new tissue mass. Reserve expenditure is not SI heat. A receipt is not authenticated history; the host must prevent replay of a committed withdrawal. No transport solver or Ψ mapping is duplicated.

The local invariants follow from the min bounds: 0 <= D' <= S, nonnegative residual stocks, exact per-region damage and resource balances. If sufficient externally supplied resources and repair capacity remain available to compensate all new damage at each step, zero damage is invariant by induction. This is conditional on the supplied budgets, not a closed-system perpetual motion or immortality proof.

## Integration still required

Bind anatomical IDs from MORPHOS, derive local deficit/phase signals from RHYTHMOS, define physically funded reagent stock and time scaling, and commit all receipts atomically with VITALIS/COUPLING. Publish resulting integrity as read-only observation. No existing save or port is changed by this increment. Full native and cross-framework suites remain mandatory before a stable release.
