# HYDROS · triangle contacts v1

The host calls `createTriangleContacts` from `triangle-contacts.js` or
`textile.createTriangleContacts` through the plugin. This prepares a
vertex-to-facet position projection over deforming surfaces. HYDROS owns
the physical response. The host supplies topology, animated supports,
timing and motion history in a single Cartesian frame, in metres.

```js
const contacts = createTriangleContacts({
  rest, triangles, layers, seams,
  bodyRest, bodyTriangles, bodyPairs, bodySide: 1
})
const dynamics = createTextileDynamics({
  positions: rest, triangles, layers, seams, selfCollision: false
})
// Each host step, with two distinct, aligned body poses
contacts.updateBody(bodyNow, bodyBefore)
const observation = dynamics.step({ targets, dt, surface: contacts.surface })
const residual = observation.surface.maxResidual
```

The example disables the independent point-pair response for the same
cloth. The host may combine other constraints if they cover distinct
supports. The contact callback runs once after structural projection.
It accepts `{positions, previous = positions, mass}` directly. Positions
are mutable flat XYZ arrays, Float32Array or Float64Array. The quantity
called `mass` follows the textile callback convention of nonnegative
**inverse** mass per point. Zero pins a point. Use nonoverlapping arrays.
The callback reads motion over the supplied interval and only modifies
positions. It does not integrate a velocity or schedule another step.

## Prepared data and bounds

- Required flat XYZ `rest` for 1–65,536 vertices. Optional `bodyRest`
  for up to 65,536 kinematic vertices. Components and inverse masses
  must be finite with magnitude at most 10⁶. Work in a local frame with
  headroom for the clearance and movements.
- `triangles` and `bodyTriangles` are zero-based index triples into their
  respective vertex arrays, up to 131,072 faces each. Unspecified lists
  are empty. `layers` assigns a uint16 group to each point, zero by default.
  Supply one layer per facet since classification uses its first vertex.
  `seams` lists up to 65,536 pairs of textile point indices.
- Optional `bodyPairs` contains up to 1,048,576 flat pairs of textile
  vertex index and body **triangle number**. It restricts tests to this
  ordered stencil. Empty disables body candidates. Omission enables the
  full swept hierarchy. A stencil can miss a newly approached limb.
  Rebuild it on a change of binding.
- `bodySide` defaults to 0, keeping the previous side, breaking ties by
  rest orientation. Use 1 for consistently outward-wound supports and
  -1 for reversed winding. Clothing contacts stay two-sided.
- Defaults are `thickness = .004` m (positive clearance),
  `maxCorrection = .012` m per point per call (nonnegative),
  `friction = .25` in [0,1], `self = true`, `interLayer = true`,
  `maxCandidates = 24` in [1,256] and `stride = 1` in [1,64].
  Both budgets are integers. Distances are bounded by 10⁶ m.
- Static arrays are copied. `updateBody(current, previous = current)`
  borrows XYZ buffers until replaced. Keep them stable through projection.
  `reset()` clears retained sides, selected faces, reports and stride phase.
  After teleportation reset both solvers and provide synchronized poses.
  Create a new instance for a topology change.

## Projection and observations

**ANGLE · TEMPS**. A hierarchy of rest centroids is refitted with swept
bounds of current and previous triangles. Cloth queries reject incident
faces, adjacent vertices, direct seam pairs and same-layer rest separations
under 1.5 clearances. Body queries run every step. A rotating subset of
cloth vertices runs each step when stride exceeds one. A point admits
up to the candidate budget per domain with at most
`128 + 16 * maxCandidates` hierarchy nodes visited per query.

A change of side brackets a zero of signed tetrahedral volume under
linear motion. A secant estimates the crossing and at most 12 bisections
refine it. Barycentric containment is required at crossing, or at the
endpoint for a persisting contact. An actual swept crossing can have an
endpoint outside the face. The correction uses the current normal.
Untracked deep static violations above max(0.06 m, clearance plus
correction cap) are rejected. A retained face allows gradual recovery
after an observed crossing even outside the next query slab.

**SYMÉTRIE · ÉNERGIE**. The deepest admitted violation in each domain
contributes a Jacobi correction. Inverse masses and barycentric weights
share the response between point and textile triangle. The body is
kinematic. Relative sliding is reduced by at most friction times depth.
The vector sum is capped per vertex. Unequal clipping, pins and moving
supports can change momentum. This position projection supplies no
physical energy or heat ledger.

**PERTE**. `surface` returns the reused `report` object. Copy fields for
history. `body`, `self`, `interLayer` count selected contacts and
`crossings` counts those with a confirmed change of side. `tested`,
`ignored`, `degenerate`, `outOfBounds` count tests, exclusions,
degenerate endpoints and discarded out-of-domain corrections.
`truncated` indicates budget exhaustion. Scheduled stride omissions
are separate from truncation. `maxPenetration` is the maximum selected
violation before projection. `report.penetration` aliases
`contacts.penetration`, a Float32Array of residuals in metres
remeasured on selected facets per tested source vertex, including pins.
`maxResidual` is their maximum before float rounding. This observation
precedes any later host stretch limiter. Unqueried facets and departures
beyond a facet edge do not contribute. A zero sample cannot certify global
separation. Edge-edge cases, grazing, multiple roots, skipped intervals,
folded or degenerate supports may still tunnel. Use smaller host steps,
complete associations and stride one for close inspection.

## Qualification register

**ADH-02/03/04 · ANGLE, SYMÉTRIE, TEMPS**. Run
`node --test tests/triangle-contacts.test.js`. Twelve tests pass.
A 50 mm overshoot with 12 mm cap leaves 42 mm after the first pass
and reaches 4 mm clearance after five. The pinned control retains its
3 mm residual. Tests include moving and tilting supports, a nearly
two-million-metre oblique sweep, exclusion filters, limited sliding,
malformed data, budget signaling and the textile callback.

**ADH-10/11 · PERTE, TEMPS**. Run
`node examples/triangle-contacts-benchmark.js`. Two corrugated sheets
above an oscillating support exercise two fixed body candidates per point.
Timings include pose submission, projection and diagnostics. Construction
is separate. The host's pose generation and structural solver are excluded.
Node 24.24.0 on a shared AMD EPYC runner, 50 warmup steps then 100 samples.

| Points | Stride | Setup ms | Wall p50 ms | Wall p95 ms | CPU p50 ms | Peak sampled residual mm |
|---:|---:|---:|---:|---:|---:|---:|
| 1,058 | 1 | 85.30 | 4.09 | 32.97 | 4.10 | 3.52 |
| 1,058 | 2 | 65.42 | 2.58 | 15.81 | 2.60 | 1.04 |
| 3,698 | 1 | 65.25 | 15.55 | 76.08 | 14.94 | 3.52 |
| 3,698 | 3 | 16.69 | 6.70 | 22.89 | 6.51 | 1.05 |

No budget truncation was observed in this run. Increasing stride reduced
median work as predicted, with different sampled contacts. Lower sampled
residuals do not imply better separation. Tail latency exceeded a 16.7 ms
frame in three configurations. An earlier loaded run took 63.47 ms median
at 3,698 points and stride one. Recheck on the target device before
choosing a cadence. No general real-time or continuous-detection guarantee.
