#pragma once

#include "common/RobotId.hpp"
#include "common/Time.hpp"
#include "vision/ObstacleObservation.hpp"
#include "world/OccupancyGrid.hpp"
#include "world/RobotBody.hpp"
#include "world/RobotState.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

struct WorkspaceCalibrationProfile;

// PROVISIONAL bring-up values for robot masking (#320); #96 measures them on
// recorded fixtures.
inline constexpr double kDefaultRobotMaskMarginMeters = 0.010;
// A missed tag may fall back to a tracked pose at most this far from the frame.
inline constexpr std::chrono::milliseconds kDefaultMaxMaskPoseSkew{250};
// Cap on the motion allowance added to a fallback mask.
inline constexpr double kDefaultMaxMaskMotionGrowthMeters = 0.050;
// A lost robot keeps its fallback mask this long (when the skew still allows it).
inline constexpr std::chrono::milliseconds kDefaultLostRobotHold{3000};
// Limits that reject typos rather than physical bounds.
inline constexpr std::chrono::milliseconds kMaxMaskPoseSkew{10'000};
inline constexpr std::chrono::milliseconds kMaxLostRobotHold{600'000};
// A camera must be at least this much higher than the robot top to bound its
// projected silhouette; lower cameras fall back to the approximate ground disc.
inline constexpr double kMinCameraClearanceMeters = 1e-3;

struct RobotMaskSettings {
    RobotBodyModel body;
    // Extra table-plane dilation of every mask, beyond the localization uncertainty.
    Meters margin{kDefaultRobotMaskMarginMeters};
    Duration maxPoseSkew{kDefaultMaxMaskPoseSkew};
    Meters maxMotionGrowth{kDefaultMaxMaskMotionGrowthMeters};
    Duration lostRobotHold{kDefaultLostRobotHold};
};

// Empty when the body is valid, margin and growth are finite, non-negative and at
// most kMaxRobotBodyDistanceMeters, and both durations are within their limits
// (skew and hold may be zero).
[[nodiscard]] std::string validateRobotMaskSettings(const RobotMaskSettings& settings);

// Calibrated geometry for height-aware silhouettes. Without a camera position
// (no v4 extrinsics) every mask is the approximate ground disc.
struct RobotMaskCamera {
    // Camera centre in world metres, z above the tabletop.
    std::optional<std::array<double, 3>> position;
    // Measured v4 tag heights; the silhouette uses the larger of this and the body height.
    std::map<RobotId, double> mountHeights;
};

// Camera position and mount heights of a profile's v4 elevated localization;
// empty geometry for a homography-only profile.
[[nodiscard]] RobotMaskCamera robotMaskCameraOf(const WorkspaceCalibrationProfile& profile);

// The camera frame a mask is built for. The matched batch must belong to exactly
// this frame (sequence and capture time) and world frame.
struct RobotMaskFrame {
    std::string sourceId;
    std::string frameId;
    std::uint64_t frameSequence{};
    Timestamp capturedAt{};
    MetricObservationBatchPtr matchedBatch;
};

enum class RobotMaskStatus : std::uint8_t {
    Applied,
    // The batch or one of its measurements belongs to another camera frame, source
    // or world frame: nothing is masked and the frame must not become evidence.
    MatchedFrameMismatch,
};

enum class RobotMaskReason : std::uint8_t {
    MatchedFrame,        // Measured in this exact frame: masked with zero timing skew.
    RecentPose,          // Tag missed: masked from a recent tracked pose with motion growth.
    NoTrackedPose,       // Registered but never tracked (or measurements cleared): not masked.
    TrackingInvalidated, // Input or calibration invalidated the pose: not masked.
    PoseFrameMismatch,   // The pose has no provenance or belongs to another world frame: not masked.
    SkewExceeded,        // The pose is further than maxPoseSkew from the frame: not masked.
    LostBeyondHold,      // Lost for at least lostRobotHold: not masked, so it can become an obstacle.
};

[[nodiscard]] const char* robotMaskReasonName(RobotMaskReason reason) noexcept;

// Diagnostics of one robot's mask in one frame.
struct RobotMaskEntry {
    RobotId robot{0};
    RobotMaskReason reason{RobotMaskReason::NoTrackedPose};
    TrackingStatus tracking{TrackingStatus::Unknown}; // At max(capture, pose time); Fresh for matched robots.
    std::optional<Duration> poseSkew;                 // |capturedAt - poseUpdatedAt| for a tracked pose.
    Meters motionGrowth{};                            // min(v_max * skew, maxMotionGrowth) when masked.
    // Ground disc only: no v4 camera position, or the camera is not above the robot.
    bool approximate{};
    std::size_t cells{}; // Cells this robot's silhouette covers (overlaps between robots count twice).

    [[nodiscard]] bool masked() const noexcept
    {
        return reason == RobotMaskReason::MatchedFrame || reason == RobotMaskReason::RecentPose;
    }
};

struct RobotMask {
    RobotMaskStatus status{RobotMaskStatus::Applied};
    std::vector<std::uint8_t> cells; // One entry per cell, 1 = masked; empty when not Applied.
    std::vector<RobotMaskEntry> robots; // Matched measurements first, then registered robots by ID.
    std::size_t maskedCells{};

    [[nodiscard]] bool applied() const noexcept { return status == RobotMaskStatus::Applied; }
    [[nodiscard]] bool approximate() const noexcept;
};

// Matched-frame robot masking (#320). Every robot measured in the frame's batch is
// masked at its measured pose. Every other robot in `robots` (registered robots,
// value copies) falls back to its tracked pose when that pose is in the frame's
// world frame, not invalidated, at most maxPoseSkew from the capture time and not
// lost for lostRobotHold or longer; the mask then grows by
// min(v_max * skew, maxMotionGrowth). Anything else is not masked, so a robot the
// masker cannot place shows up as an obstacle rather than hiding one.
//
// A silhouette is the convex hull of the robot's ground disc and its top disc
// (at the larger of the body and mount height) projected onto the table from the
// camera position, both dilated by margin + localization uncertainty + motion
// growth (the top disc scaled by its projection factor). Without a camera
// position it is the dilated ground disc and the entry is `approximate`. Cells
// whose box can touch the silhouette are masked.
//
// Pure and deterministic; safe on any thread.
[[nodiscard]] RobotMask buildRobotMask(const OccupancyGridLayout& layout, const RobotMaskFrame& frame,
                                       const std::map<RobotId, RobotState>& robots, const RobotMaskCamera& camera,
                                       const RobotMaskSettings& settings);

// Marks every observable cell of `observation` that `mask` covers Masked and
// recounts. Unobservable cells stay Unobservable. False, with the observation
// unchanged, when the mask is not Applied or has another cell count.
[[nodiscard]] bool applyRobotMask(ObstacleObservation& observation, const RobotMask& mask);

// Signed distance from `point` to the convex hull of two discs (negative inside).
[[nodiscard]] double discHullDistance(WorldPoint2D point, WorldPoint2D firstCentre, double firstRadius,
                                      WorldPoint2D secondCentre, double secondRadius) noexcept;

} // namespace micro_robot
