# HYDROS 1.5.24 · textile v1

The host calls `relaxTextile(input)` directly from `textile.js` or obtains it from
`await loadCapability('textile.relaxTextile')`. A call returns a detached
quasistatic proposal. The caller owns scheduling, acceptance, mesh topology,
layer order, rest lengths and contact sampling. No runtime dependencies.

## Input and observation

Use flat numeric arrays or typed arrays in one right-handed local frame.
Coordinates and distances are metres, times seconds, acceleration m/s².

- `positions` contains XYZ per vertex, 1–65,536 vertices. `rest` has the
  same shape and defaults to positions. Retain the original rest data across
  calls. Planar patterns can use rest Z = 0.
- `triangles` contains up to 131,072 zero-based triples. Undirected edges
  are unique and must have rest length greater than 1e-10 m.
- Optional arrays default to empty. `pins` fixes listed vertices at their
  input positions. `seams` contains up to 65,536 pairs to join in order.
  `planes` contains up to 131,072 rows [i,nx,ny,nz,d]. Supply unit normals
  within 1e-5 and choose d including any clearance. Allowed side is n·xᵢ ≥ d.
- `gravity` defaults to [0,-9.81,0]. Components, coordinates and offsets have
  magnitude at most 1e6. `dt` defaults to 1/30 and ranges from 0 to 0.1.
  `iterations` is an integer from 1 to 64, default 10. `stiffness` and
  `seamStiffness` are per-sweep correction fractions in [0,1], default .85 and 1.
- The result has fresh Float64Array `positions`, maximum absolute relative
  edge strain `maxStrain`, maximum seam distance `maxGap` and maximum
  remaining normal violation `maxPenetration`. Gaps and violations are in m.
  Invalid input throws. No input arrays are mutated.

Each free node starts at rest for the predictor x + g dt²/2. Every sweep
projects edge lengths, seam pairs, then one-sided planes. Equal free weights
split each distance correction. A collapsed edge uses its rest direction.
Residuals are recomputed from final positions, including blocked constraints.
Order matters and no feasibility or convergence certificate is implied.

This approximation has no transported velocity, calibrated elasticity,
angular bending, friction, energy balance, automatic surface self-contact
or swept collision detection. Distortion depends on resolution and sweep
count. Sampling discrete tangent planes does not guarantee whole-face
clearance. The operation has no authority over material or energy ledgers.

## FUNDAMENTA · qualification register

Run `node --test tests/textile.test.js tests/vendor-plugin.test.js tests/porous-relief.test.js`
and `npm run version:check`. The selective suite passed 17 tests. The base
plugin isolation test initially failed because the two existing sphere and
puff modules were absent from vendorFiles. Adding the missing entries
restored isolated loading without changing either model.

| Experiment | Initial condition, prediction and observation | Interpretation and decision |
|---|---|---|
| TXT-01/02 · TEMPS, SYMÉTRIE | Translate a free triangle under gravity once, then compare a rigid reorientation without gravity. The predicted vertical displacement and zero strain matched to 1e-10. | Keep an explicit host step and detached output. |
| TXT-03/04 · ANGLE, SYMÉTRIE | Restore a pinned triangle with a collapsed or stretched link, then join free and pinned pairs. Unit gain recovers the tested links. Two incompatible anchors leave 2 m gap. | Keep anchors and report conflicts. |
| TXT-05/06 · ANGLE, PERTE | Drop against a 3 mm plane. An isolated node stops on it. The linked patch reached 3.0003564 mm, contradicting the original equality assertion. Opposing planes leave the predicted 20 mm seam gap. | Later length projections can lift a point. Require the unilateral inequality on the linked patch and exact contact in the isolated control. |
| TXT-07/08 · SYMÉTRIE, TEMPS | A duplicate reversed face gave identical output. Invalid and excessive inputs threw without mutations as predicted. | Use one projection per distinct link and enforce work bounds. |
| TXT-09 · TEMPS, PERTE, ÉNERGIE | Time two pinned sheets with 10 mm initial seam gap and 5 mm floor clearance. A closed seam was expected and observed. No energy measurement. | Preserve explicit strain diagnostics even with zero seam and plane residuals. |

Reproduce TXT-09 with `npm run benchmark:textile`. Node 24.24.0 sample,
10 warmups then 100 complete calls per case, including topology and
diagnostics, excluding input generation. Two 0.3 m panels, ten sweeps.

| Vertices | Triangles | Median ms | P95 ms | Peak absolute strain |
|---|---|---|---|---|
| 288 | 484 | 0.853 | 2.373 | 0.0695 |
| 1152 | 2116 | 2.721 | 11.128 | 0.1409 |

Both cases closed the seam with no sampled plane residual. Higher resolution
increased measured strain for this fixed iteration budget. Recheck residuals
for each mesh. These CPU costs are local measurements only.
