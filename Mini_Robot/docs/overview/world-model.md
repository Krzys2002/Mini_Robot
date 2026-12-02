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

Tracked measurements expose status and age through `tracking(id, now)`; see
[robot tracking](robot-tracking.md). Consumers must apply explicit safety rules. [Workspace bounds](workspace.md) are optional
authoritative state; they do not establish calibrated localization. Task storage, velocity,
quality, filtering, and connection state are not yet WorldModel features. Future issue-scoped domain
storage can extend private state and the detached snapshot.

## Obstacles

Static obstacles are operator-authored world-frame polygons (#89, task 89a). They
are domain values only: saving/loading (89b), operator editing and overlays
(89c), occupancy rasterization (#90) and camera detection (#94) are separate work.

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

[World tests](../../tests/world/WorldModelTest.cpp) verify insert/update/query,
rejection, independent robot ordering, snapshots, and the ownership contract.
[Obstacle tests](../../tests/world/ObstacleTest.cpp) cover every geometry rule,
winding normalization, unchanged state after rejection, ID stability, capacity,
detached snapshots and frame rebinding.
