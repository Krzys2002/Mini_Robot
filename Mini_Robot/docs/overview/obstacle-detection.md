# Camera obstacle detection

Source: [ObstacleDetection.hpp](../../src/vision/ObstacleDetection.hpp),
[BackgroundDifferenceDetector.hpp](../../src/vision/BackgroundDifferenceDetector.hpp),
[CellLabelMap.hpp](../../src/vision/CellLabelMap.hpp),
[CameraCellEvidence.hpp](../../src/vision/CameraCellEvidence.hpp) and
[ObstacleObservation.hpp](../../src/vision/ObstacleObservation.hpp) (Qt- and
OpenCV-free, in `micro_robot_obstacle_detection`), the
[tabletop projector](../../src/calibration/TabletopProjection.hpp) in
`micro_robot_calibration`, the contour helper
[ObstacleContours.hpp](../../src/world/ObstacleContours.hpp) in
`micro_robot_world`, and the
[ObstacleDetectionController](../../src/app/ObstacleDetectionController.hpp)
worker and [panel](../../src/ui/ObstacleDetectionPanel.hpp) in the desktop.
The [temporal filter](#temporal-persistence-95a) lives in
[ObstacleTracker.hpp](../../src/tracking/ObstacleTracker.hpp)
(`micro_robot_obstacle_tracking`), with its published cell types in
[DetectedOccupancy.hpp](../../src/world/DetectedOccupancy.hpp).

#94 extracts obstacle evidence from the overhead or oblique camera without deep
learning. It produces **sensor-neutral metric cell evidence** on the planning
grid and derives world polygons from confirmed cells. It does **not** change the
world model or the planning maps. Turning evidence into persistent obstacles is
#95: its exact hysteresis filter (95a) exists and is tested, but it is not yet
wired into the desktop, the world model or the planning maps (revisions, records
and detector states are 95b, replanning and the UI are 95c). Full robot masking
and keep-outs are #320. With detection off (the default) planning uses manual
obstacles only.

## Controlled-arena assumptions and reference method

The detector is only meaningful inside this envelope. None of it has been
validated on the physical arena yet (see [validation](#validation)).

| Assumption | Why |
| --- | --- |
| The camera is rigidly mounted and calibrated (intrinsics plus the workspace homography, optionally v4/v5 extrinsics). | The pixel-to-cell map is built from that calibration. Moving the camera invalidates both the map and the background. |
| A matte, non-specular tabletop under stable diffuse indoor light, without moving cast shadows. | The difference to the background is the only signal. Soft shadows are tolerated by the higher luma threshold; strong shadows, glare or a light change beyond the gain band need a new background. |
| **Explicit empty-table reference.** The operator removes every obstacle and robot, then presses **Capture empty table**. | The reference never adapts on its own, so an obstacle that stays still is never absorbed. A capture with something on the table makes that object invisible until the next capture. |
| Obstacles rest on the table and differ from it in brightness or (colour frames) chroma by more than the thresholds, and cover at least `min_blob_pixels` connected pixels. | Smaller or same-coloured objects are not detected; enter them as manual obstacles. |
| Robots carry their AprilTag and are measured in the same camera frame. | Their cells are masked; see [robot masking](#robot-masking). |
| Tall objects seen obliquely occupy their projected silhouette on the table. | The silhouette contains the footprint and the area hidden behind it, which is conservative. Low overhangs facing the camera are not; enter them manually. |

The reference method is the **explicit empty-table background difference**:
nothing is learned, and nothing changes unless the operator captures again.

## Pipeline

```text
VisionController (AprilTag + metric batch, ~30 Hz)
   └─ matchedFrameAvailable(source, raw frame, batch of that frame)
        └─ ObstacleDetectionController (own worker, newest pair, every period_ms)
             ├─ BackgroundDifferenceDetector  → foreground PixelMask   (camera pixels)
             ├─ CellLabelMap (cached)         → pixel → grid cell      (camera pixels)
             ├─ robot masking from the batch  → Masked cells
             └─ buildCellEvidence             → ObstacleObservation    (metric cells only)
```

### Segmentation (94a)

`BackgroundDifferenceDetector` implements `IObstacleDetector`:

- **Formats:** `Gray8`, `Rgb8` and `Rgba8` (alpha ignored), read through
  `Frame::strideBytes`. A frame with another size or format than the background
  is `IncompatibleFrame`; an invalid frame is `InvalidFrame`; detecting before a
  capture is `NoBackground`.
- **Gain:** the median brightness ratio of frame to background over workspace
  pixels only (the label map's workspace mask), clamped to [0.7, 1.4]. Off-table
  motion cannot move it, and foreground covering less than half the table cannot
  either.
- **Difference:** a pixel is foreground when `|Y - gain·Y_bg| > luma_threshold`
  or, for colour frames, when the larger BT.601 chroma difference exceeds
  `chroma_threshold`. Grey frames cannot separate shadows from obstacles; the
  status line says so.
- **Speckle:** 8-connected components smaller than `min_blob_pixels` are
  removed. No erosion or opening is applied, so a connected cable or wall one or
  two pixels wide survives.

### Pixel-to-cell projection (94b)

`CellLabelMap::build` maps every raw pixel to at most one grid cell:

1. Raw pixel `(column, row)` is sampled at `(u, v) = (column, row)`, the same
   convention as frames, detections and `projectWorkspacePoint` (no +0.5 shift).
2. Each image row is undistorted in one batch call
   (`ICalibrationUndistorter::undistortPoints`, vectorized in the OpenCV
   adapter) and re-distorted; a round trip beyond 1 px is lens **fold-back** and
   left unlabelled. An adapter without batch support is reported, never
   silently replaced.
3. `TabletopProjector` maps the undistorted pixel onto the table (`z = 0`). With
   v4/v5 extrinsics it intersects the camera ray with the table; with only a
   homography it rejects pixels whose homogeneous denominator has the other sign
   than the workspace corners, so sky, walls and ceiling past the **horizon**
   never land on the table.
4. The table point goes to `OccupancyGridLayout::cellAt`; points **outside the
   workspace** stay unlabelled, which also removes the table border.

The map is keyed by source, image size, calibration revision, frame ID and grid
layout, built on the worker on the first frame of a key and then reused. It
counts the pixels of every cell (its geometric support) and provides the
detector's workspace mask. Pixels and labels never leave the camera pipeline.

### Cell evidence

`buildCellEvidence` counts foreground pixels per cell in one pass:

| Evidence | Rule |
| --- | --- |
| `Unobservable` | fewer than `min_pixels_per_cell` labelled pixels (outside the view, past the horizon, too far away) |
| `Masked` | observable, but suppressed (a robot measured in this frame) |
| `Hit` | at least `min_hit_pixels` foreground pixels and at least `hit_fraction` of the cell |
| `Free` | foreground fraction at most `free_fraction` |
| `Ambiguous` | anything in between |

The default `hit_fraction` of 0.2 keeps thin obstacles: a 2 px cable crossing a
10 × 10 px cell is a hit, in line with the "any overlap occupies a cell" raster
rule used for manual obstacles.

`ObstacleObservation` carries the evidence of every cell plus its binding:
source, input generation, calibration revision (FNV-1a of the serialized
workspace profile), world frame ID, grid `LayoutKey`, frame sequence, capture
time, processing time, counts and the matched metric batch with its v5
placement report. A consumer rejects an observation whose binding differs from
its own.

### Robot masking

Cells whose box can touch a disc of `robot_mask_radius_m` around a robot
measured **in the same frame's batch** are `Masked`: they carry no evidence
either way, so a robot never becomes a static obstacle and its cells are never
certified free. The pairing is exact: a batch whose sequence or capture time
differs from the frame is rejected and counted. The batch is the one
`VisionController` publishes, before the tracker's localization quality gates,
so a robot whose measurement the tracker later rejects is still masked (the
conservative choice).

This is the approximate ground-disc fallback. A tall robot seen obliquely can
project beyond the disc, and a robot whose tag is missed in a frame is not
masked; height-aware silhouettes, the missed-tag fallback and keep-outs are
#320.

### Worker, generations and diagnostics (94c)

`ObstacleDetectionController` runs one job at a time on its own thread with at
most one pending pair, which a newer pair replaces; pairs closer than
`period_ms` to the last accepted frame are skipped. The AprilTag worker is never
blocked and no backlog forms.

**Capture empty table** applies to the next frame of the bound source, so it is
ignored until the camera delivers frames; after a pixel-to-cell map failure it
retries the map once. A map that cannot be rebuilt for the current source, size
or calibration is a failure, never a reason to reuse the previous one. The job
then does no capture or detection, the detector keeps its background and mask,
and the coverage diagnostics are cleared rather than showing the old map's
coverage. A new capture request withdraws the previous foreground
and cell evidence at once (a null observation is published), drops the pending
pair, and discards any result still computed against the old background, so the
panel never shows an old result beside the new background's frame number.
Changing the source, the image size, the calibration or
the enable switch, or a stopped camera, starts a new input generation: the pending pair is dropped, the
result of a running job is discarded, the background must be captured again and
a null observation is published.

The **Obstacle detection** panel shows the enable switch, **Capture empty
table**, **Clear background**, a status line (background frame, observable and
total cells, share of the image on the table, evidence counts, gain, foreground
and removed speckle pixels, processing time, v5 placement message) and two
debug views: the latest foreground mask and a top-down cell-evidence image (red
hit, orange ambiguous, blue masked, grey unobservable, green free).

## Derived world contours (94d)

`deriveCellContours(layout, cells)` turns a layer of confirmed cells into one
simple **counterclockwise** `ObstaclePolygon` per 4-connected component, with
its cell count and axis-aligned hitbox:

- holes are filled before tracing, which also removes diagonal pinch vertices,
  so the outline is one simple loop;
- collinear runs are merged and partial boundary cells are clipped to the
  workspace bounds, so every vertex lies inside the workspace;
- an outline with more than `kMaxObstacleVertices` vertices falls back to its
  convex hull, then to the hitbox (`ContourShape` records which), so every
  contour still encloses all its cells.

The helper is pure and is tested on confirmed-cell fixtures. It stays off the
camera worker: #95 calls it for live obstacle records. Collision checks keep
using the exact cells, never these polygons.

## Temporal persistence (95a)

`ObstacleTracker` turns the per-frame evidence into filtered cell states with
exact integer hysteresis, so single noisy frames never become persistent
obstacles and a removed obstacle clears after a fixed number of frames. Each
cell is `Unverified`, `Free`, `Confirmed` or `Unobservable`, plus an orthogonal
`tentative` flag and `maskedSince`.

| Evidence | Effect on the cell |
| --- | --- |
| `Hit` | Extends the hit run, ends the miss run, records the hit time. `confirmAfterHits` consecutive hits confirm a cell from `Unverified`, `Free` or `Unobservable`. |
| `Free` | Extends the miss run, ends the hit run. `initFreeMisses` certify an `Unverified`/`Unobservable` cell `Free`; `clearAfterMisses` clear a `Confirmed` cell to `Free`, counting from the first miss after confirmation. |
| `Ambiguous` | No evidence: state and both runs are kept. |
| `Masked` | No evidence either: state, runs and tentative flag are kept, and `maskedSince` records the capture time when the masking run began. A masked cell is never certified `Free`. |
| `Unobservable` | Ends both runs. A non-confirmed cell becomes `Unobservable` (a `Free` cell loses its certification); a `Confirmed` cell stays `Confirmed`, because only misses clear an obstacle. |

A cell that is not `Confirmed` is `tentative` while its last hit is at most
`tentativeWindow` old and it has had fewer than `tentativeClearMisses`
consecutive misses since. One hit therefore raises the fast guard flag without
confirming anything. Both conditions use capture time, so a replay gives the same
result. A masked cell keeps its flag until it is seen again. Certifying a cell `Free` keeps its miss run, so it cannot revive a
tentative flag that misses already ended.

The defaults are the architecture's provisional bring-up values: 3 hits confirm
(600 ms at 5 Hz), 2 misses certify `Free` (400 ms), 10 misses clear (2 s), and a
tentative flag lasts 600 ms or 2 misses. Counts are limited to
`kMaxObstacleTrackerCount` (10 000) and the counters saturate far above it.

The tracker is bound to one evidence stream (source, input generation,
calibration revision, world frame and grid layout); `bind` starts every cell
`Unverified`. `ingest` validates the whole observation before touching any cell
and rejects, with an explicit status and no state change:

- a malformed observation (cell count, summary counts or an unknown evidence value);
- a different source, generation, calibration, frame or layout;
- a capture time after `now`, an observation `maxObservationAge` (1 s) old or older,
  or one that is not strictly newer than the last applied one in both capture
  time and frame sequence.

Each applied ingest reports how many cells changed state, tentative flag or
masking, so a consumer can tell collision-relevant changes from metadata-only
ones. `snapshot()` returns one coherent value copy of every cell. The tracker is
owner-thread only, never writes the world model, never touches manual obstacles
and never commands motion. Not in 95a: detector pipeline states, world-model
revisions, obstacle records with IDs and contours, configuration keys (95b), path
revalidation, replan requests and the UI (95c).

## Configuration

`[obstacle_detection]` in the [configuration file](configuration.md): `enabled`
(default `false`), `period_ms`, `luma_threshold`, `chroma_threshold`,
`min_blob_pixels`, `min_pixels_per_cell`, `min_hit_pixels`, `hit_fraction`,
`free_fraction` and `robot_mask_radius_m`. All thresholds are **provisional
bring-up values**; #96 measures them on recorded fixtures. The detection grid is
the planning grid, so evidence and planning maps share one layout.

## Tests

- `micro_robot_obstacle_detection_tests` (`core`): segmentation in all formats
  with stride padding, chroma versus soft shadows, the workspace-only median
  gain, speckle rejection that keeps thin structures; overhead raw-pixel
  alignment, oblique H-only horizon and perspective support, v4 and H-only
  agreement for an oblique and an overhead camera, fold-back; a rendered
  obstacle at a known world rectangle, overhead and oblique, detected end to end
  in exactly its cells with a matching contour; the two-pixel cable at 20 % cell overlap registering as
  `Hit`; evidence thresholds and injected suppression masks.
- `micro_robot_obstacle_tracking_tests` (`core`): the temporal filter with
  deterministic sequences: exact confirm, certify and clear counts from every
  state (including the first miss after confirmation), runs restarted by the
  opposite evidence, `Ambiguous` and `Masked` keeping the runs, masked cells never
  certified `Free`, `maskedSince`, `Unobservable`, tentative expiry by misses and
  by capture time and its retention while masked, every rejection leaving the state unchanged, transient noise
  that never persists, an obstacle that clears on schedule, and identical replays.
- `micro_robot_calibration_tests` (`core`): the tabletop projector.
- `micro_robot_calibration_detector_tests`: OpenCV batch remapping matches the
  single-point transforms.
- `micro_robot_world_tests` (`core`): contours from confirmed-cell fixtures,
  including holes, pinches, clipping, the hull fallback and random fixtures.
- `micro_robot_configuration_tests` (`core`): keys, ranges and defaults.
- `ObstacleDetectionControllerTest.*` in `micro_robot_tests` (`ui`): with
  synthetic foreground masks, the disabled default (manual planning maps
  unchanged, no `Unknown` cells), capture, observation binding, same-frame
  masking, mismatched pairs, placement pass-through, throttling, newest-only
  replacement, discarded generations, a failed map rebuild for an incompatible
  size or source (no capture, reset or detection with the previous map, and
  empty coverage), shutdown and the panel.

## Validation

Only automated, synthetic and replay-free tests have run. **Not run:** detection
on the physical arena, recorded-video replay fixtures, false-positive and
false-negative rates, threshold measurement (#96) and manual X11/Wayland checks
of the panel. The temporal filter is tested on synthetic evidence sequences
only. Do not treat a detected cell as safe free space or as a validated obstacle
until #95 and #96 are complete.
