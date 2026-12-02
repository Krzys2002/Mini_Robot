# Clearance and collision queries

Source: [ClearanceField.hpp](../../src/planning/ClearanceField.hpp),
[CollisionChecker.hpp](../../src/planning/CollisionChecker.hpp) and
[PlanningMap.hpp](../../src/planning/PlanningMap.hpp) (Qt-free, in
`micro_robot_planning`), plus
[PlanningMapController.hpp](../../src/app/PlanningMapController.hpp) (Qt Core,
in `micro_robot_desktop_controller`).

#91 task 91a turns a blocked-cell layer on an
[occupancy-grid layout](world-model.md#occupancy-grid) into a conservative
clearance field and one shared collision rule for robot-centre geometry. Task
91b composes immutable [planning maps](#planning-map-publication) from the world
model on a map-build worker. A\* (#92) and post-processing (#93) are separate
issues. Nothing here plans a path or drives a robot.

## Footprint

`RobotFootprint{radius, safetyMargin}` approximates the robot by a disc of
`radius` metres around its centre, plus `safetyMargin` metres of extra clearance.
A robot centre is admissible when its clearance is at least
`required() = radius + safetyMargin`.

`validateRobotFootprint` returns the first rule that fails:

| Rule | Error |
| --- | --- |
| Radius finite, positive and at most `kMaxRobotRadiusMeters` (0.5 m) | `InvalidRadius` |
| Margin finite, non-negative and at most `kMaxSafetyMarginMeters` (0.5 m) | `InvalidSafetyMargin` |

The desktop reads the footprint from `[robot_footprint]` `radius_m` and
`safety_margin_m` ([configuration](configuration.md)). The provisional
defaults, 36 mm and 10 mm, come from the case bounding box (about 50 × 51 mm),
not from a measured robot. The footprint values themselves are not measured yet
(#238). The disc must
contain the whole chassis, so a measured footprint must also account for the
rotation centre.

## Clearance field

`ClearanceField::build(layout, blocked)` takes a `CellLayer<std::uint8_t>` where a
non-zero value marks a blocking cell. A layer from another layout returns
`nullopt`. With `R` the cell circumradius (`cellSize * sqrt(2) / 2`), the field
stores per cell:

```text
field(c) = min( D(c), max(0, b(c)) + R )      metres, rounded down to float
g(c)     = field(c) - 2R                      cellClearance(c), clearanceAt(p)
```

- `D(c)` is the exact Euclidean distance from `centre(c)` to the nearest blocking
  cell centre. `squaredCellDistances` computes the squared column/row offsets
  with the separable Felzenszwalb–Huttenlocher lower envelope in exact integer
  arithmetic (rational breakpoints, no floating-point ties), in O(cells).
- `b(c)` is the signed distance from `centre(c)` to the nearest of the **four**
  workspace edges. It applies on every side and every table, including tables
  that are a whole number of cells and so have no boundary cells.
- Values are computed in double, lowered by `kClearanceGuardMeters` (1 pm) and
  `kClearanceGuardRelative` (4 ulp), then rounded down to float by
  `floatAtMost`. A stored value is never above the exact one. Blocking cells
  store 0.
- `quantisationMargin()` is `2R` plus `2e`, rounded up. `e` is the sub-tolerance
  remainder a last column or row may absorb: `kGridToleranceCells` times the
  larger extent, about 1 nm on a 1 m table. It keeps the bound literal even for
  points in that remainder. The formulas below write the margin as `2R` for
  brevity.

**Why `g` is safe.** Polygon cover occupies every cell whose closed box overlaps
an obstacle, so every obstacle point `q` lies in some blocking cell `c_q`. For any
point `p` in cell `c`:

```text
D(c) <= |centre(c) - centre(c_q)| <= |centre(c) - p| + |p - q| + |q - centre(c_q)| <= |p - q| + 2R
edge distance of p >= b(c) - R = (b(c) + R) - 2R
==>  g(c) <= true clearance of p   (to every obstacle and every table edge)
```

Every safety comparison uses `g`, never `D`. `clearanceAt(point)` returns
`nullopt` outside the closed bounds or for a non-finite coordinate. It never
clamps.

## Inflated grid

`inflate(footprint)` returns the binary configuration-space grid for one
footprint: 1 where `g(c) < required()`, 0 elsewhere. Only `required()` matters,
so radius and margin can trade off exactly. The grid is monotonic in
`required()`.

How far inflation reaches, measured from cell centres to the nearest obstacle
point or table edge:

- **Never under-inflated.** Every cell whose centre is closer than `required()`
  is inflated.
- **Bounded over-inflation.** No cell whose centre is farther than
  `required() + inflationOverreach()` is inflated. The overreach is `3R` (plus `3e`):
  2.1 mm at 1 mm cells, 10.6 mm at 5 mm and 21.2 mm at 10 mm. This holds when
  every blocking cell touches an obstacle or extends past an edge, as the
  manual raster guarantees.

A narrow passage of width `w` is therefore closed whenever `w < 2 * required()`.
A grid-aligned passage is guaranteed open once
`w >= 2 * required() + 2 * inflationOverreach() + cellSize`. Between the two, the
outcome depends on where the passage sits on the grid. Smaller cells shrink
that band.

## Collision checker

`CollisionChecker::create(field, footprint, discs)` shares one immutable field
(`shared_ptr<const ClearanceField>`) and returns a checker or the first error:
`MissingField`, `InvalidFootprint`, `InvalidKeepOutDisc` (non-finite, or a
negative radius) or `TooManyKeepOutDiscs` (more than `kMaxKeepOutDiscs`, 64).

A robot centre `p` is admissible when both hold:

```text
g(p) >= r + m
|p - c_j| >= r + R_j + m      for every KeepOutDisc j
```

`KeepOutDisc{centre, radius}` describes another robot or round keep-out. Its
radius covers only that object (its footprint and uncertainty). The checker adds
the ego radius and margin itself, so the margin is counted once.
[Robot keep-outs](obstacle-detection.md#keep-out-discs) (#320) produce these
discs for other robots; they stay outside the planning map and its key.

Each query returns a `CollisionCheck`. Its `status` is one of `Clear`,
`Blocked`, `OutOfBounds`, `InvalidInput` (non-finite input) or
`SampleLimitExceeded`. For `Clear` and `Blocked`, `minExcess` also gives the
smallest clearance beyond `required()` (negative when blocked). A failed query
is never reported as clear.

- **`point(p)`** uses the cell containing `p`.
- **`segment(a, b)`** checks every cell of `coverSegment(a, b)` and the exact
  point-to-segment distance to each disc. The supercover touches every point of
  the segment, so there is no sampling gap. A segment is clear exactly when all
  its covered cells are admissible in the inflated grid. Diagonal steps include
  both flank cells, so corner cutting is refused.
- **`arc(start, curvature, length)`** checks a constant-curvature unicycle arc
  over signed path length (negative reverses). It samples at spacing
  `delta <= kArcSampleSpacingCells` (half a cell), both endpoints included, and
  requires `r + m + delta / 2` at every sample against both the field and the
  discs. True clearance is 1-Lipschitz, so the whole arc keeps `r + m`.
  - A zero-length arc is a single point check.
  - More than `kMaxArcSamples` (10 000) samples returns `SampleLimitExceeded`,
    never a partial check.
  - `arcPoint` uses the chord form, which stays exact as curvature tends to zero.

Any robot-centre polyline whose segments `segment` accepts keeps the configured
clearance at every point. That is how a #92 path will be validated.

## Planning map publication

`PlanningMap::build(obstacles, spec)` composes one frame's raster views into an
immutable map, published as `shared_ptr<const PlanningMap>`:

- `occupancy()` is the original grid: the 90b `OccupancyMap` with manual and
  boundary provenance. Detected obstacles (#94/#95) will add their own
  provenance and Unknown cells to this raster.
- `blocked()` marks every non-Free cell, so Unknown cells will block too.
- `clearance()` is the one `ClearanceField` built from `blocked()`.
- `inflated(footprint)` is the configuration-space grid for any footprint, and
  `checker(footprint, discs)` returns the shared collision rule, which keeps the
  field alive.

Build errors are `OccupancyMap`'s (`NoObstacleFrame`, `InvalidLayout`,
`ObstacleOutsideBounds`).

`PlanningMapKey` (frame ID, bounds, obstacle revision, grid spec) is everything
the cells depend on. Robot poses, tracking and an identical obstacle change
(which `WorldModel` applies without advancing the revision) leave the key alone.
Footprints are not in the key, because the field serves every footprint.

**Map-build worker.** `PlanningMapController` runs on the owner thread and builds
on its own `QThread`, independent of any planner. It holds the grid spec
(`kDefaultGridCellSizeMeters`) and the configured footprint.

- `update(obstacleSet)` takes a value copy of `WorldModel::obstacles()` and never
  touches the model. The desktop calls it whenever the obstacle editor reports a
  frame sync or an applied edit.
- **Same key:** metadata only. The current map stays published and nothing is
  rebuilt.
- **New key:** `current()` becomes null at once, so nothing keeps using geometry
  that no longer matches the world, until the new map arrives.
- **No frame:** the map is dropped.
- **Coalescing:** one build runs and at most one pending build waits; a newer key
  replaces the pending one. A result whose key was superseded while it ran is
  discarded (`discardedBuilds()`), never published.
- The worker also derives the inflated grid for the configured footprint
  (`currentInflated()`) and counts blocked and inflated cells. `status()` reports
  dimensions, cell size, those counts, the footprint and the obstacle revision,
  or why the map is unavailable. A failed key is not retried until the key
  changes.
- `shutdown()` drops the queued build and any in-flight result. The worker
  finishes the running build and then stops (`stopped()`, `isStopped()`). The
  desktop includes it in the shutdown sequence.

Nothing consumes the published map yet; A\* (#92) will. The desktop does not
draw the inflated grid. The obstacle editor's debug layer still shows the raw
draft raster.

## Tests

[Clearance field tests](../../tests/planning/ClearanceFieldTest.cpp) cover:

- squared distances equal to a brute-force reference, exactly, on random layers
  (empty to fully blocked, 1×N, N×1 and 1×1 grids);
- the stored field never above, and within float precision of, the exact
  definition; float storage never rounding up;
- analytic edges on all four sides of a whole-multiple table with no boundary
  cells;
- `g(p)` never above the true distance to random star polygons and table edges,
  on uneven and whole-multiple signed tables;
- out-of-bounds and non-finite queries, and foreign layers;
- two-sided inflation against true centre distances (never under, at most `3R`
  over);
- Euclidean rather than chessboard distance at a rectangle corner;
- a 60 mm passage that closes and opens predictably and monotonically as the
  radius grows, at 5 mm and 10 mm cells;
- radius and margin inflating identically.

[Collision checker tests](../../tests/planning/CollisionCheckerTest.cpp) cover:

- creation errors in order;
- segments agreeing exactly with the inflated grid, including zero-length ones;
- accepted segments and arcs keeping `r + m` against true obstacle, edge and
  disc distance at dense samples;
- bounds, input and sample-limit failures;
- the margin counted once for discs;
- exact arc points for straight, circular and reversing motion;
- both arc endpoints and the half-spacing bound.

[Planning map tests](../../tests/planning/PlanningMapTest.cpp) cover:

- the original grid equal to the 90b raster;
- blocked cells, field and inflated grid derived exactly from it;
- the checker sharing and keeping the field alive;
- every build error;
- keys ignoring robot state and identical edits but following geometry, frame
  and spec.

[Map-build worker tests](../../tests/ui/PlanningMapControllerTest.cpp) use a gated
builder, so builds are held and released deterministically, without sleeps.
They cover:

- publication matching a direct build;
- metadata-only updates without rebuilds or signals;
- immediate invalidation on new geometry;
- a burst coalescing to the newest revision with the superseded build discarded;
- frame loss with a build in flight;
- shutdown with a running and a queued build, publishing nothing;
- explicit, non-retried failures;
- invalid footprints.

Deliberate mutations caught by these tests:

| Mutation | Failing tests |
| --- | --- |
| Dropping the edge term | 7 |
| Using `R` instead of `2R` | 4 |
| Dropping the half-spacing bound | 1 |
| Counting the margin twice | 2 |
| Skipping the last arc sample | 2 |
