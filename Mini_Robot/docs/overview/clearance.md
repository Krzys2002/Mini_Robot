# Clearance and collision queries

Source: [ClearanceField.hpp](../../src/planning/ClearanceField.hpp),
[CollisionChecker.hpp](../../src/planning/CollisionChecker.hpp) and
[PlanningMap.hpp](../../src/planning/PlanningMap.hpp) (Qt-free, in
`micro_robot_planning`), plus
[PlanningMapController.hpp](../../src/app/PlanningMapController.hpp) (Qt Core,
in `micro_robot_desktop_controller`).

#91 task 91a turns obstacle polygons and a blocked-cell layer on an
[occupancy-grid layout](world-model.md#occupancy-grid) into a conservative
clearance field, whose inflation stays within one cell of the configured
clearance, and one shared collision rule for robot-centre geometry. Task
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

`ClearanceField::build(layout, blocked, polygons)` takes a
`CellLayer<std::uint8_t>`, where a non-zero value marks a blocking cell, and the
obstacle polygons. It returns `nullopt` for a layer from another layout or a
polygon vertex outside the bounds. The obstacles are:

- the polygons, taken **exactly** (the manual obstacles of #89);
- each blocking cell, taken as its whole closed box. These are cells with no
  finer geometry, such as future detector evidence (#94/#95).

The partial boundary cells past the maximum edges need not be blocked. The edge
term below already gives them 0. Without polygons, the call is
`build(layout, blocked)`. A raster cover passed that way stays conservative, but
it is then tight only to the raster, not to the polygons it came from. Pass the
polygons whenever their geometry is known.

The field stores per cell:

```text
field(c) = min( dist(box(c), obstacles), e(box(c)) )      metres, rounded down to float
g(c)     = field(c) - quantisationMargin()                cellClearance(c), clearanceAt(p)
```

- `box(c)` is the closed cell square. `dist` is the exact Euclidean distance
  from the box to the nearest obstacle point. `e` is the distance from the box to
  the nearest of the **four** workspace edges: `max(0, min(x0, W - x1, y0, H - y1))`
  in coordinates from the minimum corner. It applies on every side and every
  table, including tables that are a whole number of cells and so have no
  boundary cells.
- **Blocking boxes.** The gap between two cell boxes is
  `cellSize * sqrt(max(0, |dc| - 1)^2 + max(0, |dr| - 1)^2)`. That is the
  distance from `c` to the nearest cell of the blocking set dilated by its 8
  neighbours. `squaredCellDistances` computes it on the dilated set with the
  separable Felzenszwalb–Huttenlocher lower envelope, in exact integer
  arithmetic (rational breakpoints, no floating-point ties) and O(cells).
- **Polygons.** Cells a polygon overlaps (`coverPolygon`) store 0. For any other
  cell, the nearest polygon point lies on an edge, in a cell that edge's
  supercover touches.
  - The same transform, run on those edge cells (dilated), gives a lower bound:
    the box gap to the nearest one.
  - When that bound is already at least the blocking or edge distance, the
    polygons cannot be closer and nothing more is done.
  - Otherwise the edge cells are visited in ascending box gap from that bound,
    and the exact box-to-segment distance is taken for each new edge. The visit
    stops once the gap alone reaches the best distance found. For a disjoint box
    and segment that distance is the smallest endpoint-to-box or
    corner-to-segment distance.
  - A **crowded** cell, touched by more than `kMaxExactEdgesPerCell` (16) edges,
    is measured through a `kCrowdedSubCells` × `kCrowdedSubCells` (6 × 6) grid
    of sub-boxes instead: those its edges touch, enlarged by a negligible pad so
    rounding never misses one. Each marked sub-box holds every edge point it
    covers, so its distance stays a lower bound, at most one sub-box diagonal
    (`cellSize * sqrt(2) / 6`, 0.24 cellSize) below the exact one.
    `crowdedSlack()` reports that diagonal when any cell was crowded and 0
    otherwise. This bounds the work per cell when many polygons share
    boundaries. Ordinary maps never reach 16 edges in one cell and are measured
    exactly.
- Values are computed in double, lowered by `kClearanceGuardMeters` (1 pm) and
  `kClearanceGuardRelative` (4 ulp), then rounded down to float by
  `floatAtMost`. A stored value is never above the exact one. Blocking and
  overlapped cells store 0.
- `quantisationMargin()` is `2e`, rounded up. `e` is the sub-tolerance
  remainder a last column or row may absorb: `kGridToleranceCells` times the
  larger extent, about 1 nm on a 1 m table. A point in that remainder lies just
  past its cell box, and so may an obstacle point of a blocking cell there. The
  cell itself needs no margin, because `field(c)` is already the minimum over its
  box.

**Why `g` is safe.** `cellAt` maps every point `p` to a cell `c` whose box
contains `p`, up to the remainder `e`. For every obstacle point `q`:

```text
|p - q| >= dist(box(c), q) - e >= field(c) - 2e = g(c)
edge distance of p >= e(box(c)) - e >= g(c)
==>  g(c) <= true clearance of p   (to every obstacle and every table edge)
```

Every safety comparison uses `g`. `clearanceAt(point)` returns `nullopt`
outside the closed bounds or for a non-finite coordinate. It never clamps.

**Cost.** On a 250 000-cell grid (the `kMaxGridCells` limit), an `-O2` build on
the development machine took:

| Obstacles | Build time |
| --- | --- |
| None | 7 ms |
| Small square at the centre | 250 ms |
| 256 polygons × 256 vertices, scattered | 250 ms |
| 256 polygons × 256 vertices, stacked on one spot | 360 ms |
| 256 near-identical 256-vertex polygons | 280 ms |
| 64 polygons × 64 vertices on a ring around the table | 440 ms |
| 256 jagged polygons × 256 vertices on a ring around the table | 1.9 s |

The last row is the slowest arrangement found. Without crowded cells, the stacked
and near-identical cases took 8 s and 41 s. A 1 m × 0.6 m table at 5 mm cells
with four rectangles takes 10 ms. The map-build worker (91b) runs this off the
planner thread.

## Inflated grid

`inflate(footprint)` returns the binary configuration-space grid for one
footprint: 1 where `g(c) < required()`, 0 elsewhere. A cell is inflated exactly
when some point of it may be closer than `required()` to an obstacle or edge.
Only `required()` matters, so radius and margin can trade off exactly. The grid
is monotonic in `required()`.

How far inflation reaches, measured from cell centres to the obstacle geometry
the field was built from:

- **Never under-inflated.** Every cell whose centre is closer than `required()`
  is inflated, since its box is at least as close.
- **Within one cell.** No cell whose centre is farther than
  `required() + inflationOverreach()` is inflated. The overreach is `R` (plus
  `2e`), because an inflated box has a point within `required()` of an obstacle
  and the centre lies within `R` of that point. That is 0.71 cellSize: 3.5 mm at
  5 mm cells and 7.1 mm at 10 mm cells. Against an axis-aligned wall it is at
  most half a cell. With crowded cells it grows by `crowdedSlack()` to at most
  0.95 cellSize, still under one cell.

The #331 review fixture is a wall whose face sits 1 mm into a cell, with a 15 mm
requirement:

| Cells | Farthest inflated centre | Previous rule |
| --- | --- | --- |
| 5 mm | 16.5 mm | 21.5 mm |
| 10 mm | 14.0 mm | 24.0 mm |

The previous rule measured from cell centres to blocking-cell centres and
allowed `3R`.

A narrow passage of width `w` is therefore closed whenever `w < 2 * required()`.
A passage between parallel axis-aligned walls is guaranteed open once
`w > 2 * required() + 2 * cellSize`: then some row of whole cells fits between
the walls with `required()` to spare, wherever the passage sits on the grid.
Between the two, the outcome depends on that position. The 60 mm passage in the
tests is open for `required()` below 25 mm at 5 mm cells and below 20 mm at
10 mm cells (previously 17.9 mm and 5.8 mm). Geometry alone allows 30 mm.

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
- `clearance()` is the one `ClearanceField`. It takes the manual obstacles from
  their **polygons**, so published inflation stays within one cell of the
  configured clearance. The table edges come from the edge term, so Boundary
  cells need no blocking.
- `solid()` holds the blocking cells the field takes as whole boxes: those
  whose provenance is not only Manual and/or Boundary, such as future detector
  cells. It is empty for a manual-only map. Passing the raster itself as solid
  cells would stay conservative but inflate the review wall fixture's 21.5 mm
  cell, so the map never does.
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

Nothing plans from the published map yet; A\* (#92) will.

**Desktop diagnostics.** The obstacle editor panel's **Planning map** check box
draws the published map in the top-down view in place of the draft raster:
`blocked()` cells in red and the cells `currentInflated()` adds for the
configured footprint in blue, with a legend. A status line under the panel
shows `status()`. The layer follows `changed()`, so it is empty while a new key
is building and after the frame is lost. It is drawn only over a draft of the
published map's frame and bounds, never over a draft kept for another frame.
It is presentation only. Native X11 and Wayland checks of the layer are
pending.

## Tests

[Clearance field tests](../../tests/planning/ClearanceFieldTest.cpp) cover:

- squared distances equal to a brute-force reference, exactly, on random layers
  (empty to fully blocked, 1×N, N×1 and 1×1 grids);
- the stored field never above, and within float precision of, the exact
  definition, by brute force over every blocking box and over every polygon
  vertex and edge, at 5 mm and 2.1 mm cells; float storage never rounding up;
- crowded cells (40 jittered copies of two shapes): never above the exact
  distance, at most `crowdedSlack()` below it, and inflation within the
  reported overreach, under one cell;
- analytic edges on all four sides of a whole-multiple table with no boundary
  cells;
- `g(p)` never above the true distance to random star polygons and table edges,
  on uneven and whole-multiple signed tables. This holds for exact polygons and
  for the raster passed as solid cells, and the raster is never less
  conservative;
- out-of-bounds and non-finite queries, and foreign layers;
- two-sided inflation against true centre distances at 5 mm and 10 mm cells:
  never under, at most `R` over, and so under one cell;
- the review wall fixture at 5 mm and 10 mm cells, with literal cells;
- Euclidean rather than chessboard distance at a rectangle corner;
- a 60 mm passage that closes and opens predictably and monotonically as the
  radius grows, at 5 mm and 10 mm cells, with the concrete thresholds above;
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
- blocked cells derived exactly from it, no solid cells for a manual-only map,
  and the field and inflated grid equal to a direct build from its polygons;
- the review wall fixture through the published map at 5 mm and 10 mm cells,
  inflated within one cell, with the literal 21.5 mm cell free;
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
| Dropping the edge term | 9 |
| Measuring the edge term from the cell centre | 7 |
| Skipping the polygon refinement (box gap only) | 5 |
| Centre gap instead of box gap (no dilation) | 5 |
| Starting the edge-cell search one gap too far | 4 |
| Searching one quadrant only | 8 |
| Box-to-segment distance without the corner terms | 5 |
| Skipping crowded cells in the search | 1 |
| Marking only the sub-boxes an edge endpoint lies in | 1 |
| Reporting no crowded slack | 1 |
| Dropping the half-spacing bound | 1 |
| Counting the margin twice | 2 |
| Skipping the last arc sample | 2 |
