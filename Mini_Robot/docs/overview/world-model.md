# Authoritative world model

Source: [WorldModel.hpp](../../src/world/WorldModel.hpp),
[WorldModel.cpp](../../src/world/WorldModel.cpp),
[RobotState.hpp](../../src/world/RobotState.hpp),
[Obstacle.hpp](../../src/world/Obstacle.hpp), and
[WorldSnapshot.hpp](../../src/world/WorldSnapshot.hpp).

The composition root owns one `WorldModel` and injects references. It is neither
copyable nor movable. Access is serialized on its owning thread; no mutex,
callbacks, background work, or clock reads are supplied. The private ordered
registry stores independent state by RobotId. Camera/transport connection does
not implicitly register a robot or update its pose.

## API and update rules

| API | Result |
| --- | --- |
| `registerRobot(id, at)` | True for a new record; false for a duplicate, without resetting state. |
| `removeRobot(id)` | True only when a record was removed. |
| `updatePose(id, pose, at)` | Explicit PoseUpdateResult; rejected updates leave state unchanged. |
| `robot(id)` | Optional value copy; absent for unknown IDs. |
| `robotCount()` | Number of registered records. |
| `snapshot()` | Detached registry, optional workspace-bounds copy and frame-bound obstacle set. |
| `setWorkspaceBounds(optionalBounds)` | Set measured metric bounds or clear them; does not change robot poses. Removes obstacles. |
| `addObstacle` / `changeObstacle` / `removeObstacle` | `ObstacleEditResult`; see [obstacles](#obstacles). |
| `obstacle(id)`, `obstacleCount()`, `obstacleRevision()`, `obstacles()` | Value copy, count, revision and detached `ObstacleSet`. |

Registration records `registeredAt` with both pose fields absent. Epoch is a valid
timestamp, not a missing-value sentinel. Pose and `poseUpdatedAt` become present
together. The first update may equal registration time; later updates must be
strictly newer for that robot. Re-registration after removal starts with unknown
pose and a new registration time.

Updates are checked in this order: unknown ID returns `UnknownRobot`; a non-finite
x, y, or heading returns `InvalidPose`; time before registration or at/before the
last accepted pose returns `StaleTimestamp`; otherwise the result is `Applied`.
Heading is stored unchanged, without filtering or normalization. Coordinates use
metres and radians in the [common world frame](architecture.md#domain-conventions).

```cpp
#include "world/WorldModel.hpp"
#include <chrono>
#include <cassert>

int main()
{
    using namespace micro_robot;
    using namespace std::chrono_literals;
    WorldModel world;
    const RobotId id{1};
    assert(world.registerRobot(id, Timestamp{1s}));
    assert(world.updatePose(id, {Meters{0.25}, Meters{0.15}, Radians{0.0}},
                            Timestamp{2s}) == PoseUpdateResult::Applied);
    const auto state = world.robot(id);
    assert(state && state->pose && state->poseUpdatedAt == Timestamp{2s});
    auto snapshot = world.snapshot();
    snapshot.robots.clear();
    assert(world.robotCount() == 1);
}
```

Tracked measurements expose status and age through `tracking(id, now)`, and
`evaluateTracking(state, now)` applies the same rule to a detached snapshot
state (#320); see
[robot tracking](robot-tracking.md). Consumers must apply explicit safety rules. [Workspace bounds](workspace.md) are optional
authoritative state; they do not establish calibrated localization. Task storage, velocity,
quality, filtering, and connection state are not yet WorldModel features. Future issue-scoped domain
storage can extend private state and the detached snapshot.

## Obstacles

Static obstacles are operator-authored world-frame polygons (#89): the domain
model, explicit save/load and the operator editor described in
[operator editing](#operator-editing). The [occupancy grid](#occupancy-grid)
layout (#90) does not rasterize them yet, and camera detection (#94) is separate
work.

**Geometry.** `ObstaclePolygon::validate(vertices, bounds)` is the only way to
obtain a polygon. It checks, in this order and reporting the first failure as an
`ObstacleGeometryError`:

| Rule | Error |
| --- | --- |
| 3 to `kMaxObstacleVertices` (256) vertices | `TooFewVertices`, `TooManyVertices` |
| Every coordinate finite | `NonFiniteVertex` |
| Every vertex inside the closed workspace bounds (so the whole polygon is, since bounds are a rectangle) | `OutOfBounds` |
| No two vertices equal, consecutive or not, including a repeated closing vertex | `DuplicateVertex` |
| Simple: non-adjacent edges never touch or overlap; adjacent edges never fold back | `SelfIntersecting` |
| Area at least `kMinObstacleAreaSquareMeters` (1 mm²) | `Degenerate` |

Values are never clamped or snapped. Clockwise input is reversed so stored
polygons are always counterclockwise (positive area in the +X right, +Y up
frame); counterclockwise input keeps its vertex order. Collinear forward vertices
and concave shapes are valid. Overlapping obstacles are allowed.

**Storage.** Obstacles exist only while a workspace frame is installed with
`setWorkspaceFrame()`; dimensions-only bounds give `NoWorkspaceFrame`. Edits run
on the WorldModel owner thread. Results are checked in this order, and anything
other than `Applied` leaves obstacles, revision and ID allocator untouched:
`NoWorkspaceFrame`, `UnknownObstacle` (change/remove), `CapacityExceeded`
(add beyond `kMaxObstacles`, 256), `IdsExhausted`, `InvalidGeometry` (with
`geometryError`).

- `addObstacle` assigns the next `ObstacleId`, starting at 1. IDs are never
  reused after removal or a frame change.
- `changeObstacle` keeps the ID. Identical geometry is `Applied` without a new
  revision.
- `removeObstacle` deletes the ID permanently.
- `clearMeasurements()` and reinstalling the identical frame ID and bounds keep
  obstacles. Any other `setWorkspaceFrame()`, and every `setWorkspaceBounds()`
  call, removes them, because coordinates cannot be reinterpreted in another
  frame or extent.

**Snapshots.** `obstacles()` and `WorldSnapshot::obstacles` return an
`ObstacleSet`: the bound `ObstacleFrame` (frame ID and bounds, absent without a
frame), the revision, and obstacle values ordered by ID. The revision increases
on every obstacle change and every frame-binding change, including installing
the first frame, and is never reset, so consumers can skip rebuilding when it is
unchanged.

### Save and load

An `ObstacleMap` is the unit of explicit save/load: frame ID, signed bounds, the
ID allocator position (`nextObstacleId`) and the obstacles. Source:
[ObstacleMapFile.hpp](../../src/world/ObstacleMapFile.hpp).

- `WorldModel::obstacleMap()` exports the current map (absent without a frame).
- `WorldModel::loadObstacles(map)` returns `ObstacleLoadResult`. It requires an
  installed frame (`NoWorkspaceFrame`) with the same frame ID and bounds
  (`WrongFrame`) and a valid map (`InvalidMap`, with an error). On success it
  replaces every obstacle, keeps loaded IDs, advances the allocator to at least
  `nextObstacleId` (never backwards) and advances the revision. Any rejection
  changes nothing.
- `validateObstacleMap(map)` requires a nonempty frame ID, at most
  `kMaxObstacles` obstacles, nonzero IDs matching their keys, polygons valid and
  already canonical for the map bounds, and `nextObstacleId` above every ID.

The Qt-free codec writes strict, classic-locale text with `max_digits10` doubles,
so coordinates round-trip exactly and re-serialization is byte-identical:

```text
micro_robot_obstacles 1
frame "<quoted frame ID>"
dimensions <width m> <height m>
minimum <min x m> <min y m>
next_id <allocator position>
count <number of obstacles>
obstacle <id> <vertex count> <x1> <y1> <x2> <y2> ...
```

`parseObstacleMap()` is all-or-nothing. It rejects files over
`MaximumObstacleMapBytes` (4 MiB, enough for the largest allowed map), unknown
versions, signed or non-decimal integers, non-finite numbers, counts above the
limits (before reading records), missing, extra or trailing records, duplicate
or zero IDs, and any invalid polygon. Clockwise polygons are normalized.

`QtObstacleMapStore` (`micro_robot_obstacle_store`, desktop builds only)
implements `IObstacleMapStore`, patterned on the workspace profile store. Each
frame has one `<sha256(frame ID)>.obstacles` file, so frame IDs never become path
components. `load(frameId, bounds)` returns `Missing` when no file exists and
`Rejected` for unreadable, oversized or invalid content, another frame ID, or
different bounds. `save(map)` validates first and writes atomically with
`QSaveFile` (no direct-write fallback), so a failed save keeps the previous file.
The desktop composes it under `AppConfigLocation/obstacles`; the editor below
calls it only for explicit **Save map** and **Load map** actions.

### Operator editing

Source: [ObstacleDraft.hpp](../../src/world/ObstacleDraft.hpp) (Qt-free),
[ObstacleEditorController.hpp](../../src/app/ObstacleEditorController.hpp) and
[ObstacleEditorPanel.hpp](../../src/ui/ObstacleEditorPanel.hpp).

`ObstacleDraft` is an editable `ObstacleMap` keyed by frame ID and bounds, with a
tool (`None`, `Select`, `Rectangle`, `Polygon`), pending points and a selection.
A rectangle is two opposite corners (axis-aligned in the world frame); a polygon
collects clicked vertices until **Finish polygon**. Clicks outside the draft
bounds are rejected, never clamped. Completed shapes go through
`ObstaclePolygon::validate()`; an invalid shape keeps its pending points and
reports the rule it broke. **Select** picks the topmost (highest ID) obstacle
containing the point, boundary included. With **Redraw selected**, the next
rectangle or polygon replaces the selected obstacle and keeps its ID;
**Delete selected** removes it. IDs are never reused.

`ObstacleEditorController` owns the one draft on the GUI thread, so recreating
views, resizing, letterboxing and camera stop cannot lose it:

- The first installed frame starts an empty draft. `DesktopController` emits
  `workspaceFrameChanged()` after every bounds/frame change, and the controller
  then pushes the draft to `WorldModel::loadObstacles()` only while the installed
  frame ID and bounds equal the draft key.
- When the frame is dropped (for example camera/optical invalidation), the draft
  is kept and stays editable in the top-down world view. Reinstalling the same
  frame restores the same obstacles and IDs in the model.
- When a different frame is installed, the draft is kept for its own frame but is
  read-only, not drawn on the preview and never applied. Its tool and any
  unfinished rectangle corner or polygon vertices are kept too, but own no clicks
  until that frame returns. **Save map** still works;
  **Discard draft** explicitly starts an empty map for the active frame, continuing
  the model's ID allocator so no ID is reissued.
- **Load map** (active frame only) replaces the draft; the allocator never moves
  backwards. Save and load run on a private worker thread; edits are refused while
  one is in progress. Unsaved changes are shown in the panel.

Views translate clicks into world points before calling the controller:

- The **top-down world view** works without a camera. It draws the draft bounds
  with preserved aspect ratio, obstacles, the selection and pending points, and
  maps clicks with `viewToWorkspace()` inside that rectangle only.
- On the **calibrated preview** in the visual-control panel, an active obstacle
  tool owns clicks and never sets a target or a path waypoint. Clicks pass the
  live preview gate (`canMapImage`: same source, resolution, calibration revision
  and frame, fresh capture; no robot is required) and `mapImagePointToWorld()`;
  an unusable click is reported in the obstacle status, never clamped. Obstacle
  outlines (edges densified so lens distortion is visible) are drawn only on a
  qualifying preview for the active draft, and are reprojected only when the
  draft or calibration revision changes.
- Tool arbitration: an obstacle tool disables **Draw path** and **Start visual
  control**; path editing or running visual control turns the obstacle tool off
  and blocks it. The workspace distance tool keeps its own separate view, so its
  clicks never reach the obstacle editor.

[World tests](../../tests/world/WorldModelTest.cpp) verify insert/update/query,
rejection, independent robot ordering, snapshots, and the ownership contract.
[Obstacle tests](../../tests/world/ObstacleTest.cpp) cover every geometry rule,
winding normalization, unchanged state after rejection, ID stability, capacity,
detached snapshots and frame rebinding.
[Obstacle map tests](../../tests/world/ObstacleMapFileTest.cpp) cover exact round
trips, the size limit, every rejection class and model load, and the
[Qt store tests](../../tests/world/QtObstacleMapStoreTest.cpp) cover recreation,
frame/bounds binding, failed saves and corrupt files.
[Draft tests](../../tests/world/ObstacleDraftTest.cpp),
[editor tests](../../tests/ui/ObstacleEditorTest.cpp) and the obstacle case in the
[live visual control tests](../../tests/ui/LiveVisualControlTest.cpp) cover the
tools, frame loss/reactivation, other-frame isolation, save/load, resize,
letterbox clicks, view recreation and click arbitration.

## Occupancy grid

Source: [OccupancyGrid.hpp](../../src/world/OccupancyGrid.hpp) and
[OccupancyMap.hpp](../../src/world/OccupancyMap.hpp) (Qt-free, in
`micro_robot_world`). #90 adds the square cell layout (task 90a) and the
manual-only obstacle raster with its desktop debug layer (task 90b), which
[clearance](clearance.md) (#91) and grid planning (#92) build on. The layout itself holds no
obstacles, cell states or GUI drawing.

**Layout.** `OccupancyGridLayout::create(bounds, spec)` tessellates one
`WorkspaceBounds` (for example the `ObstacleFrame` bounds in a `WorldSnapshot`)
into uniform squares of `spec.cellSize` metres. It returns a layout or the first
`GridLayoutError`, checked in this order:

| Rule | Error |
| --- | --- |
| Cell size finite and within `kMinGridCellSizeMeters`–`kMaxGridCellSizeMeters` (1–500 mm) | `CellSizeOutOfRange` |
| Connectivity is `Four` or `Eight` | `InvalidConnectivity` |
| At most `kMaxGridCells` (250 000) cells, computed before any narrowing | `TooManyCells` |

`kDefaultGridCellSizeMeters` (5 mm) is provisional until 5 mm and 10 mm cells are
compared (#322/#96).

- The origin is `bounds.minimum()`, so signed minima work. Column grows with +X
  and row with +Y; `CellId = row * columns + column` is dense in `[0, cellCount)`.
- `columns = ceil(width / cellSize)` and `rows = ceil(height / cellSize)`, each at
  least 1. A relative tolerance of `kGridToleranceCells` (1e-9) absorbs IEEE-754
  noise, so exact decimal multiples such as 0.14 m / 5 mm give 28 columns, not 29.
- Otherwise the last column and row extend past the bounds. The closed maximum
  edge belongs to them, matching `WorkspaceBounds::contains`.
- `LayoutKey` (bounds, spec, columns, rows) identifies the tessellation. A built
  layout is an immutable value and safe to read from several threads.

**Conversions.**

- `cellAt(point)` returns `nullopt` for points outside the closed bounds or with a
  non-finite coordinate; it never clamps.
- `centre(cell)` returns the geometric cell centre, or `nullopt` for an unknown
  `CellId`. Any point inside the bounds is within `circumradius()`
  (`cellSize * sqrt(2) / 2`) of its cell's centre, plus at most the
  sub-tolerance remainder when the cell count was rounded down.
- A partial last cell's centre can lie outside the bounds, where `cellAt` rejects
  it. `indexOf` and `cellAt(GridIndex)` convert between `CellId` and column/row.

**Neighbours.** `neighbours(cell, out)` lists planner motion steps for the spec's
connectivity with centre-to-centre costs (`cellSize`, or `cellSize * sqrt(2)`
diagonally), ordered east, north, west, south, then north-east, north-west,
south-west, south-east. `edgeNeighbours` always lists the four edge-sharing cells.
Both return nothing for an unknown `CellId`.

**Segment supercover.** `coverSegment(a, b, out)` returns, in ascending `CellId`
order, every cell whose closed box touches the closed segment, with tolerance
`kGridToleranceCells`.

- A segment through a grid vertex covers all four cells around it. A diagonal
  step between neighbouring centres therefore also covers both flank cells, so
  checking every covered cell forbids corner cutting.
- If an endpoint is outside the bounds or non-finite, it returns `false` with
  `out` empty.

**Layers.** `CellLayer<T>` is dense per-cell storage built from a layout and
fixed to its `LayoutKey`. `matches(layout)` compares keys, and `at(CellId)`
throws `std::out_of_range` outside the layer. `bool` is rejected at compile time;
use `std::uint8_t`. Layers are not internally synchronized.

**Polygon cover.** `coverPolygon(polygon, out)` is conservative: it returns, in
ascending `CellId` order, every cell whose closed box overlaps the closed
polygon, within `kGridToleranceCells`.

- Cells an edge touches come from `coverSegment`. Slivers thinner than a cell,
  edges lying on grid lines (both neighbouring cells) and single touching
  points are therefore covered.
- A cell no edge touches is wholly inside or wholly outside, so its centre
  decides, by an even-odd scanline at the cell-centre height. Concave notches
  stay free where no edge reaches.
- It returns `false` with `out` empty when a vertex lies outside the layout
  bounds (a polygon validated for other bounds).

**Boundary cells.** `boundaryCells(out)` lists the partial cells of the last
column and/or row that extend past the workspace maximum edges by more than the
tolerance. It is empty when width and height are whole multiples of the cell
size, including inexact decimal multiples such as 0.14 m / 5 mm.

**Manual occupancy map.** `OccupancyMap::build(obstacleSet, spec)`, or the
overload taking a frame, obstacles and revision, rasterizes one frame's obstacles
into an immutable map. The map holds:

- the layout;
- the frame ID and obstacle revision it was built from;
- `classes()` (`CellLayer<CellClass>`) and `provenance()` (a `CellProvenance`
  bitmask per cell);
- counts of occupied, unknown, boundary and manual cells.

How cells are classified:

- `Boundary` marks partial boundary cells and `Manual` marks every cell
  `coverPolygon` returns. Either bit makes the cell `Occupied`, and a cell can
  carry both.
- Every other cell is `Free`. `Unknown` exists in `CellClass` for detector
  evidence (#94/#95), but a manual-only map never produces it.

Build errors:

- `NoObstacleFrame`: the snapshot has no obstacle frame.
- `InvalidLayout`: the spec is rejected; `layoutError` holds the
  `GridLayoutError`.
- `ObstacleOutsideBounds`: a polygon was validated for other bounds.

**Debug layer.** The obstacle editor panel has a **Grid off / 5 mm / 10 mm**
selector. `ObstacleEditorController::setOccupancyPreview(spec)` rasterizes the
draft (the map pushed to `WorldModel` while its frame is installed) with
`OccupancyMap` on the GUI thread. It rebuilds only when the draft map or spec
changes, and keeps working offline with the draft after frame loss.

The top-down world view draws one image pixel per cell, clipped to the
workspace, coloured by provenance: manual orange, boundary grey, both purple.
A legend is drawn under the view, and a summary line reports the cell size,
dimensions, occupied/manual/boundary counts and `unknown 0`. When the spec would
exceed `kMaxGridCells`, the summary says the layer is unavailable. It is
presentation only; nothing reads the preview for planning. The **Planning map**
check box next to it shows the published, inflated
[planning map](clearance.md#planning-map-publication) instead.

[Grid tests](../../tests/world/OccupancyGridTest.cpp) cover:

- known signed points, the closed maximum edge, and outside/non-finite rejection;
- round trips within the circumradius, partial-cell centres, and exact
  floating-point multiples;
- spec rejection order and the cell-count bound without overflow;
- 4/8-neighbour symmetry, costs and order (1×1, 1×N and N×1 grids included), and
  layer keys;
- supercover against an independent segment–box reference on random,
  vertex-aligned and grid-line segments at 5 mm with signed bounds, including
  diagonal flanks and the same tolerance for columns and rows (transpose
  symmetry).

[Occupancy map tests](../../tests/world/OccupancyMapTest.cpp) cover:

- polygon cover against an independent polygon–box overlap reference on random
  convex and concave polygons;
- touching grid-line edges, sub-cell slivers and concave notches;
- foreign polygons;
- boundary cells for whole, inexact-multiple, one-axis and oversized-cell
  layouts;
- map classes, provenance bits (including both), counts, frame/revision binding,
  no Unknown cells, and every build error.

The [editor tests](../../tests/ui/ObstacleEditorTest.cpp) cover:

- the preview following the draft (identical to rasterizing the `WorldModel`
  snapshot) across frame loss, cell-size changes, the cell limit and switching
  off;
- partial boundary columns;
- the panel selector tinting occupied cells only and surviving panel
  recreation.
