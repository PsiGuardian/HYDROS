# ONTOGENESIS L — DIFFERENTIATIO A (candidate)
DIF-06 implements optional `partitionRatio: {numerator, denominator}` for native homogeneous, nonrotating, co-translating secondary boxes without vascular reservations or active locomotion. No floating-point mass rounding is permitted: every constituent/phase stock must be exactly divisible in integer grams. The legacy equal split remains unchanged when no ratio is supplied. Fusion uses the recorded ratio, validates adjoining geometry and homogeneous stocks, and preserves the material ledger. No fracture/fusion work is modeled.
 
The new native tests exercise 2/5 subdivision, inverse fusion, invalid ratios, rollback and 32 repeated cycles with replay. The arithmetic kernel was additionally exercised in V8 on 4950 rational pairs. Native Node integration tests are pending GitHub Actions; this is not a release qualification.

DIF-01–05 and DIF-07–09 remain open; DIF-10 has a bounded candidate test, not long-term organism qualification. Rational active vascular splits, rotations and active controllers are explicitly rejected rather than simulated by fictitious stock or state.
