# HYDROS 1.5.26 · textile dynamics v1

Call `createTextileDynamics(options)` from `textile-dynamics.js` or load
`textile.createTextileDynamics` through the plugin. This prepared solver
has persistent positions and velocities. Use the independent stateless
`textile.relaxTextile` for one-shot fitting. No scheduler or renderer is
started. The host chooses topology, units, sampling frequency and contact
supports and explicitly schedules every step.

## Prepared data

Provide flat numeric arrays or typed arrays. Distances are in metres,
accelerations in m/s², velocities in m/s. All coordinates use one frame.

- Required XYZ `positions` for 1–65,536 points and `triangles` for up to
  131,072 zero-based triples. Each edge has rest length above 1e-10 m.
- Optional XYZ `rest` defaults to positions. UV pairs per vertex in `uv`
  specify material directions. U is weft and V warp, both at the same
  scale. Omit UV to use the rest XY plane. The solver measures rest
  lengths in 3D even when UV is supplied.
- `seams` connects up to 65,536 index pairs with zero target distance.
  `pins` supplies indices following the moving target exactly.
  `layers` assigns a uint16 group to each point, default all zero.
- Defaults are warp .85, weft .65, shear .45, bend .15, damping .08,
  friction .35 and follow .08. These are unitless gains in [0,1].
  Gravity defaults to [0,-9.81,0]. Coordinates are bounded to ±1e6.
- `iterations` defaults to 3 in [1,16]. Positive `maxOffset` (.12 m)
  and `maxSpeed` (5 m/s) limit deviation and relative velocity.
  Contact projection after the envelope can override the offset.
- `thickness` sets point separation (.004 m, zero disables pair checks).
  `selfCollision` defaults to true. False still allows distinct layers.
  `maxPairs` defaults to 32,768 and accepts 1–262,144.

The returned handle exposes `positions`, `velocities`, `step` and `reset`.
Read arrays as borrowed views. Copy observations before another call.
Create a new handle after edits to topology, rest data or coefficients.

## Externally scheduled transition

Call `step({targets,planes,capsules,dt})` with XYZ targets in the original
vertex order. Omission retains the last targets, initially positions.
`dt` defaults to 1/60 s and must be in [1e-6,.05]. Use a fixed rate.
Call `reset(targets)` on seeks or teleports to clear velocity.

Each support is optional and supplied anew per step. Up to 2N rows of
`planes` give [index,nx,ny,nz,d] with n·x ≥ d and squared normal length
within 2.1e-5 of unity. Up to 32 `capsules` give [ax,ay,az,bx,by,bz,r],
including positive clearance in the radius. Coincident ends are spheres.
Planes use Coulomb-limited tangential position corrections relative to
the moving targets. Capsules apply normal corrections only.

The reused report includes positions, velocities, maximum absolute relative
edge extension `maxStrain`, maximum seam distance `maxGap`, sampled contact
violation `maxPenetration` in m, `pairs` and `truncated`. Truncation signals
a pair, local density (32 prior contacts per point) or hash work budget.
When raised, reduce resolution or improve contact sampling and inspect the
result before acceptance. Infeasible pins can leave nonzero violations.

## Soft capsule correction (1.5.26)

At construction, omit `maxCapsulePush` for full normal projection or set a
nonnegative finite distance in metres (up to 1e6). The cap limits the sum
of capsule displacements per vertex in each sweep. Earlier capsules consume
the budget first. Zero preserves full observation while disabling physical
capsule correction. Pins, other contacts and the target envelope are
unchanged. This option bounds capsule corrections only, not total motion.
`maxPenetration` still measures the entire remaining depth.

## Model limits

A semi-implicit predictor blends target motion and gravity with damped
inertia. Per-sweep positional corrections use equal free weights. For
squared normalized material edge components a and b, gain is
weft·a² + warp·b² + 2·shear·a·b. Bias links approximate shear, and
opposite vertices across interior edges approximate bending. Both depend
on mesh layout. There is no calibrated modulus, exact angular hinge,
energy conservation claim or stress failure model.

A spatial hash queries the nearest eight cells once per step after the
first structural sweep. Adjacent and sewn pairs are excluded, as are
same-layer pairs closer than 1.5 times thickness at rest. Layer labels
distinguish groups and break coincidence ties. They do not enforce a
global layer order. No whole-face or swept collision guarantee. Later
projections can create unobserved pairs. Reported residuals apply to
the admitted samples only.

## FUNDAMENTA · qualification register

Run `node --test tests/{textile,textile-dynamics,porous-relief,vendor-plugin}.test.js`
in Bash and `npm run version:check`. The selective suite passed 28 tests.

| Experiment | Hypothesis, observation and decision |
|---|---|
| TD-01/02 · TEMPS | A free point under −10 m/s² at 10 ms reached −1 then −3 mm as predicted for semi-implicit integration. Moving anchors followed exactly. Keep fixed scheduling and reset on seeks. |
| TD-03/04 · ANGLE, SYMÉTRIE | Axis exchange changed response on a stretched patch with unchanged 3D rest lengths. Bias links and bending changed measured corrections in the predicted direction. Retain the directional approximation. |
| TD-05/06 · PERTE | Friction removed the tested lateral drift on a supporting plane. Moving capsules and a coincident sphere restored sampled clearance. A pin inside a plane retained the expected 30 mm residual. Keep diagnostics. |
| TD-07/08 · ANGLE, TEMPS | Near-rest neighbours stayed excluded while separate layers repelled. Two allowed pairs in a crowded pinned case raised truncation and a 4 mm residual. Preserve the refusal signal. |
| TD-09 · TEMPS | Invalid data and time steps were refused without changing positions. |
| TD-11 · ANGLE, PERTE | Three coincident vertical supports initially overlap an axial node by 100 mm. The first test incorrectly expected positive X. The fallback perpendicular points along negative X. Full correction moved 100 mm. A 2 mm per-sweep budget moved 6 mm over three sweeps with 94 mm remaining. Zero moved none. Retain the full residual. |
| TD-12 · SYMÉTRIE, TEMPS | Two free points each moved the prescribed 1 mm in one sweep. A third, pinned point stayed fixed and retained the 99 mm worst residual. Use independent budgets. |
| TD-10 · TEMPS, PERTE, ÉNERGIE | Measure computation separately from physical energy. No energy balance evaluated. The initial benchmark stalled because a distance helper received a target array as index. Direct per-component differences restored linear projection work. |

Reproduce TD-10 with `npm run benchmark:textile-dynamics`. Node 24.24.0,
two moving square meshes, one plane per point, two capsules, three sweeps,
60 warmups then 120 timed steps. Timings include validation, hash and
diagnostics and exclude target generation and rendering.

| Points | Setup ms | Median ms | P95 ms | Final peak absolute strain |
|---|---|---|---|---|
| 1024 | 12.95 | .638 | 1.659 | .635 |
| 4096 | 26.77 | 3.336 | 7.294 | .632 |

Final support residuals were below 1e-15 m with no admitted point pairs
in the last frame. Large local strain persisted under the imposed
constraints. This benchmark does not qualify dense folds or establish
physical fidelity. Inspect strain and contact budgets for each mesh.
