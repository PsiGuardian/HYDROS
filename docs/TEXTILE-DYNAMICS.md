# HYDROS 1.5.27 · textile dynamics v1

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

## Extension limits, folds and surface adapters (1.5.27)

The following options are independent. Omit them to retain the previous
motion model. Diagnostic arrays are available in either mode.

- Set `maxStretch` to a nonnegative extension fraction such as .25. After
  target and contact constraints, each sweep projects only edges longer
  than (1 + maxStretch) times their original length. Set `stretchIterations`
  from 1 to 16, default 3. Subsequent edges, pins and incompatible ties
  can leave violations. Inspect the returned `maxStretch` measurement.
- When limits, folding or a surface adapter are in use, the final stage
  treats each connected seam group as one point, weighted by vertex count.
  A pin takes precedence. Conflicting pins stay fixed and the gap remains
  measurable. The target envelope can be exceeded to preserve length.
- Optional nonnegative `correctionRadius` in metres applies a final target
  envelope before and after each extension sweep, including after surface
  correction. It also enables alternating forward and reverse edge sweeps.
  A point pushed outward by a support keeps 60% of its free weight during
  an opposing edge correction so adjacent points can share the movement.
  Welded groups use the mean target as centre. Reduce the available radius
  by the largest target-to-centre distance to conservatively contain all
  copies. When targets are too far apart, the common radius reaches zero.
  Shared positioning at the group centre or a required pin takes priority
  over incompatible individual envelopes. A radius can leave larger length
  or contact violations. Inspect both fields. Omit the option for the
  previous support preference and projection order.
- Set `folds` between 0 (default) and 1 and `maxFold` in metres (default
  .004). Each compressed target chord of length c with original length L
  provides up to sqrt(L² − c²)/2 of ridge height. The excess over the
  one-ring mean lifts the mesh along area-weighted target normals. Existing
  normal displacement reduces the lift. Winding must be consistent. A flat
  patch under spatially uniform compression may lack a ridge seed.
  No oscillator or phase variable is used. This is a geometric buckling
  approximation with no calibrated stress law.

Optional `step({surface})` invokes a trusted synchronous adapter once,
after the final ordinary contact sweep, before seam and extension repair.
Load `textile.createTriangleContacts` separately through the plugin and
pass its `surface` function, or provide a compatible adapter. The dynamic
solver has no dependency on that module. The adapter receives borrowed
`{positions, previous, targets, previousTargets, mass, dt}`. Modify only
positions for which the corresponding inverse weight mass[i] is positive.
Avoid retaining the buffers. The adapter can return an observation object,
exposed as `report.surface`. Repair preferentially moves the other endpoint
when one correction would oppose the adapter's contact push.

Four borrowed Float32 arrays contain one value per point. `strain` and
`compression` are maximum positive extension and shortening fractions over
incident edges after all projections. `fold` is the proposed lift in metres
before contact, and `penetration` is the maximum sampled depth in metres.
The latter combines plane, capsule and admitted point-pair residuals after
repair with the adapter's own `penetration` samples at its observation
time. The global maximum also includes the adapter's `maxResidual`, falling
back to `maxPenetration` if absent. The adapter is not invoked again to
remeasure after repair. Check `surface.truncated` separately from the point
grid budget. `reset` clears the four arrays and the surface observation.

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
in Bash and `npm run version:check`. The selective suite passed 37 tests.

| Experiment | Hypothesis, observation and decision |
|---|---|
| TD-01/02 · TEMPS | A free point under −10 m/s² at 10 ms reached −1 then −3 mm as predicted for semi-implicit integration. Moving anchors followed exactly. Keep fixed scheduling and reset on seeks. |
| TD-03/04 · ANGLE, SYMÉTRIE | Axis exchange changed response on a stretched patch with unchanged 3D rest lengths. Bias links and bending changed measured corrections in the predicted direction. Retain the directional approximation. |
| TD-05/06 · PERTE | Friction removed the tested lateral drift on a supporting plane. Moving capsules and a coincident sphere restored sampled clearance. A pin inside a plane retained the expected 30 mm residual. Keep diagnostics. |
| TD-07/08 · ANGLE, TEMPS | Near-rest neighbours stayed excluded while separate layers repelled. Two allowed pairs in a crowded pinned case raised truncation and a 4 mm residual. Preserve the refusal signal. |
| TD-09 · TEMPS | Invalid data and time steps were refused without changing positions. |
| TD-11 · ANGLE, PERTE | Three coincident vertical supports initially overlap an axial node by 100 mm. The first test incorrectly expected positive X. The fallback perpendicular points along negative X. Full correction moved 100 mm. A 2 mm per-sweep budget moved 6 mm over three sweeps with 94 mm remaining. Zero moved none. Retain the full residual. |
| TD-12 · SYMÉTRIE, TEMPS | Two free points each moved the prescribed 1 mm in one sweep. A third, pinned point stayed fixed and retained the 99 mm worst residual. Use independent budgets. |
| TD-13/14 · SYMÉTRIE | An animated edge with twice its rest length settled at 25% extension with one free endpoint. Two fixed endpoints retained 100% extension. A chain of three sewn vertices had zero final gap. Keep explicit residuals. |
| TD-15 · ANGLE | Shorten one chord by 20%. The free point lifted 4 mm along the rotated normal. Rigid translation produced no lift. Retain the geometric cap. |
| TD-16/17 · PERTE | One surface invocation displaced a point by 300 mm. Its free neighbour absorbed the 50 mm length correction. Distinct plane, capsule and pair violations were reported at the affected vertices. |
| TD-18/19 · TEMPS | Invalid callbacks and numeric proposals were rejected. A single limited triangle projection moved a point by 1 mm and left a measured 2 mm residual before repair. |
| TD-21/22 · ANGLE, PERTE | Incompatible pinned lengths initially invalidated a one-axis displacement prediction. The measured 3D correction had the expected 26 mm norm. A 10 mm envelope against a 100 mm plane requirement left 90 mm residual. A three-point welded group preserved zero seam gap and stayed inside each compatible sphere. |
| TD-10 · TEMPS, PERTE, ÉNERGIE | Measure computation separately from physical energy. No energy balance evaluated. The initial benchmark stalled because a distance helper received a target array as index. Direct per-component differences restored linear projection work. |

Original 1.5.25 TD-10 results follow. Reproduce the baseline and the new comparison with `npm run benchmark:textile-dynamics`. Node 24.24.0,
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

### TD-20 · TEMPS and PERTE

The benchmark now runs the same animated targets with and without a
25% extension target, three repair sweeps and folding gain .6. These
translation-only targets exercise fold detection without driving ridges.
Both cases include diagnostics and exclude external triangle processing.
A shared host produced timing variation. The two measured runs below are
in execution order. No timings are guarantees.

| Points | Repair | Median ms | P95 ms | Peak final extension | Final penetration mm |
|---|---|---|---|---|---|
| 1024 | Off | .74 / .78 | 1.30 / 5.59 | 63.53% | < 1e-9 |
| 1024 | On | 1.17 / 1.07 | 3.58 / 4.62 | 37.97% | .326 |
| 4096 | Off | 3.22 / 3.38 | 4.02 / 4.84 | 63.15% | < 1e-9 |
| 4096 | On | 8.92 / 4.26 | 21.41 / 5.78 | 37.79% | < 1e-9 |

Projection reduced peak extension without reaching the requested bound.
The smaller mesh regained .326 mm of capsule penetration during repair.
An experimental 1.5× correction in the first sweep worsened the larger
mesh's peak extension to 38.71%. Keep unit corrections and expose both
residuals. A host should evaluate projection count and support priorities
on its actual geometry.
