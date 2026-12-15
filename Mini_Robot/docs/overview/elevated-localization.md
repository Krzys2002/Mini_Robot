# Elevated parallel-tag localization

Issue #270 adds an explicit height-aware profile upgrade. Legacy v1/v2/v3
profiles still map undistorted pixels with their original H and world frame.
Their measurements are labelled **tabletop tag centre only**; they are not
corrected axle/body poses. The calibration boundary remains independent of
tracking, planning, RobotManager and transport. No controller is added.

## Measurement procedure

Keep the camera, lens settings, resolution and table fixed. Accept the camera,
workspace and tabletop stages before opening **Robot calibration**.

1. In **Tabletop → Camera survey**, enter the reference surface height, board and backing
   thicknesses in metres, and the survey method or evidence ID. The reference
   surface height includes board, backing and any stand-off. A verified bare
   table uses zero height and zero thicknesses.
2. In **Survey reference points**, choose **Fit** or **Check**, enter **U**
   and **V** in native pixels and **X** and **Y** in metres, then select
   **Add point**. Use pixels from the matching frozen undistorted image and
   physically measured X/Y in the stored tabletop coordinate frame. Leave
   **Z** blank for the reference surface height or enter a different measured
   height in metres. With at least four Fit points spread across both axes,
   select **Preview camera position** to compare the estimated workspace X/Y
   and height Z above the tabletop against a physical measurement. The preview
   uses Fit points only and reports their reprojection RMS. It keeps the survey
   in the editor. Add at least four separately measured Check points across
   both axes for validation.
   Select a row to edit or remove it.
   Review the validation limits (2 px and 0.005 m per axis by default),
   confirm the survey measurements, and select **Apply camera survey** before
   continuing to Robot.
3. In **Robot geometry**, select the application Robot ID. Use **Add robot**
   for another robot. The rear-left bottom corner is the measurement origin.
   Point the robot's front along +X, measure +Y to its right, and measure +Z
   above the tabletop. Enter X length, Y width and the Z height of the
   AprilTag's surface in millimetres.
4. Enter the tracking point's X and Y offsets from the corner. The tracking
   point is usually the axle centre. Each blank coordinate uses half its
   corresponding dimension. Enter the tag centre's X/Y offsets if it is
   off-centre, and its angle counterclockwise from the robot's front if it
   is rotated. Blank tag positions are centred along those axes. A blank
   angle means the tag faces forward. Record the mounting revision and
   measurement method. Saved legacy tag-to-body offsets can be retained or
   replaced by entering the new corner measurements.
5. Confirm the robot and tag measurements and select **Estimate calibration**.
   Estimation uses the applied Tabletop survey, runs off the GUI thread, and
   rejects inconsistent or ambiguous geometry. Compare the **Review** tab against
   your measurements, then select **Accept and next** to install the calibration
   or save a copy with **Save as…**. Change the mounting revision after remeasuring
   or moving the tag.
6. Reopen **Tabletop → Camera survey** to review the validated camera pose and
   its points. Loading the saved Robot profile restores them there for review
   or editing. Applying edits requires a new Robot estimate.

Use **Import tabletop points** to reuse measurements from a Tabletop acquisition.
Confirm that the imported **C1–C4** boundary corners are on the tabletop. They
enter the survey as Fit points with Z = 0 m. The importer fills up to six points
of each role, counting rows already in the survey. When there are extra
eligible candidates, it randomly selects the final two for each role.
If the placements with missing heights all used the same measured corner height,
enter that height above the table and the measurement method in **Reference
surface** before importing. Confirm the shared height in the import dialog. It
fills missing Z values in the survey and leaves the acquisition record intact.
The editor offers the lowest-index
retained Fit point per detection. A Check-only detection can contribute its
retained, directly measured anchor. Confirm the Check anchors were surveyed
independently of the Fit placements and the camera and workspace stayed fixed.
If there are too few Check-only detections, the importer can hold out unused
chessboard captures with independently measured absolute anchors, orientation and
square spacing. It offers up to three spread-out Check corners per held-out
capture. These captures stay out of the camera Fit, and their roles in the
saved Tabletop acquisition are preserved. If a board used for Fit relies on a
relative anchor, use separate Check-only captures or manual Check points.
For new Check captures, enable **Check-only placement** in **Chessboard capture**
and use a directly measured anchor. Add any remaining independent Check points
manually. Imported points keep their
recorded Z and are added to the current survey, skipping duplicates.

The corner entry uses rightward +Y for measurement convenience. The solver
converts the tracked-point displacement into the existing tag-heading axes
with +left at 90° counterclockwise. The signed workspace frame and robot
identity mapping stay consistent with the accepted Tabletop calibration.

A survey has at most 256 references and 64 mounts. The point list enforces the reference limit before adding another point. The persisted profile remains
bounded at 128 KiB, including the survey. The 4 MiB v3 acquisition sidecar and its
original references/placement evidence are retained separately and unchanged.

## Geometry and validation

OpenCV's planar IPPE estimator receives measured Fit references and calibrated K,
with **no distortion** because these image points are already undistorted. It
estimates both planar pose candidates on a canonical zero-height plane, then
converts translation back to the measured reference-surface height. It does not
decompose or infer camera pose from the runtime tabletop H.

The stored transform is `X_camera = R_world_to_camera * X_world + t`.
Camera axes are +X right, +Y down, +Z forward; world +Z is above the table, with
world X/Y and signed origin unchanged. Positive heading is CCW about world +Z
from +X. Camera world position is `C = -transpose(R) * t`. Reject non-finite or
non-orthonormal/reflected rotations, cameras below the reference surface or tag
planes, and references behind the camera. Candidate ranking uses Fit RMS only.
If two physically admissible solutions differ by less than 0.25 px of Fit RMS,
reject the unresolved ambiguity. An absent alternate-gap field means all other
IPPE candidates failed the above-table/positive-depth tests; it does not mean a
survey was independently certified. Require every reference to pass the chosen
pixel limit and every held-out Check to pass the chosen x **and** y limits.
The stored survey is rechecked when loading/using the profile.

At runtime, the existing OpenCV converter undistorts each native tag's four
corners **once**. Domain code computes the projective centre, rotates each camera
ray with `transpose(R)`, and intersects it with the measured robot plane:
`P = C + ((height - C.z) / direction.z) * direction`. Reject horizontal,
backwards, non-finite or unsupported rays. Derive tag heading from the transformed
front/back corners, rotate the measured planar translation by tag heading, then
add the measured heading offset and wrap the angle before tracker publication.
All distances are metres, angles radians, capture times monotonic.

Support policy requires all undistorted tag corners inside the native image, and
all corrected tag corners, tag centre **and body centre** inside the existing
workspace rectangle. This is a conservative tag-support policy, not a physical
body-footprint, obstacle or control-clearance check. Tags whose support crosses
the boundary are rejected even if their body centre is inside. Survey residuals
do not guarantee accuracy between references or outside their distribution.
Tilted/nonparallel tags and nonplanar surfaces are outside this model.

## Revisions and persistence

The v4 extension contains the measured survey (including reference-surface and
board/backing heights), pose, candidate separation, calibration revision and
per-RobotId measured mounts/revisions/methods. The versioned localization
payload stores optional corner measurements alongside the runtime transform.
Existing payloads load their original tag height, offsets and orientation.
It binds to the exact canonical
legacy profile: camera/device, resolution, K/distortion, tabletop H, signed bounds,
frame ID and immutable acquisition ID. A mismatched binding rejects the profile;
geometry is never silently rescaled or relabelled. V1/v2/v3 import creates no
extrinsics or mounting geometry. Without an explicit validated upgrade the
writer continues to emit v3 tabletop semantics. Older software cannot read v4;
retain old profile backups and their sidecars for rollback.

Load the camera profile first, then load the workspace profile and its linked
acquisition sidecar from the Workspace stage. A saved profile with Robot or
surveyed reference geometry shows which linked calibrations will be installed
when you accept it in Tabletop. Keep the workspace file and its sidecar
together when moving it. A rejected load preserves the current calibration.
A replacement camera optical model clears the dependent calibrations.

Adding/changing the extension does not rewrite the acquisition record or make it
claim a later camera/body transform. Store/controller binding comparisons use the
unchanged tabletop portion when checking a v4 profile against its original v3
sidecar. The sidecar's immutable byte/collision protections remain in force.
Runtime measurement metadata records whether its reference is tabletop tag or
axle/body centre, plus camera, world-frame, calibration and mounting revisions.
The worker snapshots the complete profile; changing the active calibration
invalidates its generation, clears tracker measurements, and drops late results.
The single WorldModel still owns Pose2D; no 3D state or independent pose authority
is introduced. Future common-world multi-camera fusion (#108) remains separate.

## Tabletop verification and diagnostics

Verify checks tabletop correspondences independently of the derived v4 geometry.
Its input-validation copy excludes the old H and localization extension; the
original complete profile is still validated when evaluating held-out checks.
Neither the active/draft body transform nor its acquisition provenance is changed
by verification. Invalid camera metadata and mismatched original profiles remain
rejected.

Diagnostics and distance measurements pair an active v4 profile with its original
v3 sidecar using the exact `tabletopProfileBinding`: camera/K/resolution, signed
frame/bounds, H and acquisition identity. Comparing the entire extended profile
would incorrectly reject an unchanged sidecar. The original evidence is never
rewritten to make a comparison pass. Distance/cache/export revision identity still
uses the complete active profile, so derived-geometry changes remain distinguishable.
Scale/error maps and distance uncertainty remain **tabletop z=0**, not propagated
robot-body accuracy. The compatibility adaptation is now part of the implementation,
including regressions for verification, sidecar bytes and nominal distance.

## Verification and physical acceptance

Deterministic suites cover oblique near/far/edge/interior geometry, 30/50/70 mm
planes, off-centre/rotated mounts, signed origins, z=0/H equivalence and homogeneous
H scaling, Brown-Conrady corner undistortion, multiple heights, invalid geometry,
planar ambiguity, bounded surveys, migration/sidecar preservation and worker fences.
They do not establish camera-loaded throughput or physical accuracy.

[Issue #224](https://github.com/Krzys2002/Mini_Robot/issues/224) already owns static
physical elevated axle/body checks; [#63](https://github.com/Krzys2002/Mini_Robot/issues/63)
owns quantitative and moving benchmarks, including survey uncertainty and update
availability. All new physical checks are **NOT RUN**. Commission the recorded
1.0×0.5 m workspace with camera 0.5–1.0 m high and 0.1–0.3 m outside the long edge,
1080p/30 FPS (or separately calibrated 720p), actual 30–70 mm mounts, and timestamped
independent x/y errors. No ±5 mm guarantee, current-time prediction guarantee,
complete perception-to-motion loop or production motor-safety claim follows from
this implementation. Reference monitoring and timing instrumentation remain
#271/#272.

## Surveyed reference successor

[Reference-marker acquisition and monitoring](reference-markers.md) adds explicit v5 per-reference heights, a separate surveyed support domain and strict drift/expiry gating. The manual/common-plane workflow and immutable old sidecars retain their existing meanings. Runtime monitoring does not refit geometry or certify physical accuracy.
