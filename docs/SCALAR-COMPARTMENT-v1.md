# SCALAR COMPARTMENT v1 — exact balance for a prescribed well-mixed volume

Independent HYDROS query, no persistent state or game dependency. In a volume V (m³), scalar mass M (kg), constant emission E (kg/s), balanced exchange Q (m³/s), exterior concentration Cext (kg/m³), first-order decay d (1/s), the model is dM/dt = E + Q Cext - (Q/V + d) M.

Let k = Q/V + d. The exact solution for constant inputs is M(t) = M(0) exp(-kt) + (E+Q Cext) phi(t), with phi(t) = (1-exp(-kt))/k, or t at k=0. Integrate M exactly via phi and psi = (t-phi)/k (t²/2 at k=0); exhaustion = (Q/V) integral M, decay = d integral M. Return incoming, emitted, exhausted, decayed and signed numeric residual separately, never transfer residual into another quantity. The numeric evaluation uses expm1 and a near-zero polynomial for psi (truncation error O(x⁴), x=k t); no floating-point formal certification.

**FUNDAMENTA**: TEMPS — continuous interval with prescribed constant parameters; PERTE — exhausted versus decayed mass; SYMÉTRIE — equal interior/exterior concentration at equilibrium; ANGLE — neither wall geometry nor flow direction inferred; ÉNERGIE — no energy or pressure balance claimed.

Six reproducible tests (node --test tests/scalar-compartment.test.js): closed mass/source; analytic clean ventilation; source + incoming + decay and split interval; equilibrium; small rates and zero duration; invalid input/overflow. They verify mathematical identities to numerical tolerance, not Navier–Stokes, turbulent mixing, air-change rates, sensor thresholds or actual construction airtightness. Host supplies geometry, aperture coefficients and persistent state, decides how to transport exhaust and account for external reservoir. No change to prior ports.
