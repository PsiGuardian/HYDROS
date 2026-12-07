# COMPENSATIO — exact statistical basis compaction

RESIDUUM II, PARSIMONIA XIV continuation. Experimental, opt-in. The existing
RESIDUUM mass ledger remains authoritative. No new physical law or pressure
solver. No CHAOS runtime dependency.

## Contract

`new HydrosPressureRelaxation({...configuration,residualTransport:true,compactResidualBases:true})`
enables a scoped pool of represented statistical shapes. Default is false;
compaction requires residual transport. `inspect()` exposes
compactResidualBases and internedBases. The pool retains at most 4096
interned entries, including previously used entries; once full, a new shape
uses an independent basis. This bounds the pool, not the population support.
No eviction or adaptive precision policy. The low-level
`createResidualBasisPool(limit=4096)` can be passed explicitly to
`HydrosResidualPopulation.fromMoments(m,pool)`; only genuine pools are admitted.

`residualShapeKey(m)` identifies equal represented means (canonical
round-trip decimal encoding, distinguishing signed zero) and equal specific
central dispersion tensors. Each component of the extensive tensor divided
by mass is compared as a reduced rational of exact binary64 ticks, not as a
rounded covariance or a tolerance-based match. This preserves first and
second moment coefficients in the represented model. It does NOT identify
microscopic velocity distributions, sample counts, source identity, or
higher moments. Those are outside the contract; do not activate compaction
when provenance must remain distinguishable. Values lost in the original
construction of DISPERSIO moments cannot be recovered.

Transfers preserve exact weights of the interned bases, and therefore
mass, momentum and second-moment observables globally in real arithmetic.
The same initial mass and pressure law yield the same mass ledger in the
tested cases. Cumulative-floor tick apportionment of different bases can
differ locally after grouping (not a general equality of every trajectory
or local moment). The pool is only a dictionary, not another physical state.
A failed externally authorized replacement can populate the cache without
changing the authoritative cells.

All residual modes now cache the already-validated binary64 mass projection
and bypass proportional BigInt division for single-basis splits. These are
exact implementation reductions. Existing multi-basis transfer algorithm
and exact accumulator are reused. `HydrosVelocityMoments.rescaleMass(massKg)`
allows statistical observation of a grouped weight larger than its original
basis mass; this is not physical mass creation. It reuses the scaling
algorithm, with a zero-tensor uniform shortcut. Reports are rounded
observations, not ledgers; extreme mass ratios can still fail in the
existing portion/scaling observation path, including an observed
unrepresentable mass portion in the original XIV benchmark. Use exact
weights for conservation audits. This work does not fix that entire path.

## Limits

No compact integer encoding, double-double promotion/demotion, exact
pressure gradients, multiplication-error recovery, runtime error-budget
controller or full trajectory certificate yet. No loss of ledger mass
through compaction, but no universal physical fidelity claim. The active
interface scheduler still depends on projected Float64 pressures.
No qualified vendor capability, Android measurement or Origins integration.
See QUALIFICATION-RESIDUUM-II.md.

## III — compact singleton storage and exact projection

The residual population stores one basis reference and its total ticks
directly when it contains a single distribution. Multiple bases retain
the same ordered Map and split algebra. This is an internal representation
choice, not a new physical state or an approximate merge. Audit access
still returns a detached Map; overflow is checked before returning any
candidate population. The exact integer-to-binary64 projection uses
hexadecimal rather than binary digit count to find bit length, preserving
nearest-even rounding. No compact BigInt encoding or adaptive precision
policy. See QUALIFICATION-RESIDUUM-III.md.
