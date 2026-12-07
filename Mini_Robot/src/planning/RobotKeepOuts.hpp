#pragma once

#include "common/RobotId.hpp"
#include "common/Time.hpp"
#include "planning/CollisionChecker.hpp"
#include "world/DetectedOccupancy.hpp"
#include "world/OccupancyGrid.hpp"
#include "world/RobotBody.hpp"
#include "world/RobotState.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// PROVISIONAL cap on the motion allowance of a keep-out (#320): a stale disc
// grows by v_max * age up to this, and a lost disc holds it.
inline constexpr double kDefaultKeepOutMaxGrowthMeters = 0.050;

struct RobotKeepOutSettings {
    RobotBodyModel body;
    Meters maxGrowth{kDefaultKeepOutMaxGrowthMeters};
};

// Empty when the body is valid and maxGrowth is finite, non-negative and at most
// kMaxRobotBodyDistanceMeters.
[[nodiscard]] std::string validateRobotKeepOutSettings(const RobotKeepOutSettings& settings);

enum class KeepOutState : std::uint8_t {
    Fresh,
    Stale,
    Lost, // Retained at the last pose with the full motion allowance until released.
};

[[nodiscard]] const char* keepOutStateName(KeepOutState state) noexcept;

// One other robot as an analytic obstacle. The disc covers that robot's body,
// localization uncertainty and possible motion; never the ego footprint or the
// safety margin, which CollisionChecker adds once.
struct RobotKeepOut {
    RobotId robot{0};
    KeepOutDisc disc;
    KeepOutState state{KeepOutState::Fresh};
    Timestamp poseCapturedAt{};      // Capture time of the pose the disc is centred on.
    Duration age{};                  // Pose age at the last update (Lost: when it became lost).
    Meters motionAllowance{};        // min(v_max * age, maxGrowth); maxGrowth while Lost.
    std::optional<Timestamp> lostAt; // When it became lost; set while Lost.
};

enum class KeepOutRelease : std::uint8_t {
    Recovered,       // A newer tracked pose that is not lost.
    OperatorRemoved, // Explicit operator action.
    CoverageVerified, // A current Valid detected map covers the whole disc with Confirmed or verified Free cells.
    FrameChanged,    // A new world frame: the old coordinates no longer exist.
};

[[nodiscard]] const char* keepOutReleaseName(KeepOutRelease release) noexcept;

struct KeepOutReleaseEvent {
    RobotId robot{0};
    KeepOutRelease reason{KeepOutRelease::Recovered};
};

// Detected-map evidence a lost keep-out may be released against. 95b supplies it
// from the published detector state; until then the desktop has none, so lost
// keep-outs are released only by recovery or the operator.
struct KeepOutCoverage {
    std::string frameId;
    // True only while the detector pipeline is Valid and the map current. ManualOnly,
    // WarmUp, Stale and InvalidCalibration maps never release anything.
    bool detectorValid{};
    std::shared_ptr<const OccupancyGridLayout> layout;
    std::shared_ptr<const DetectedOccupancy> occupancy; // Must be bound to `layout`.
};

// Uncertainty-aware keep-out discs for every tracked robot (#320), derived on the
// owner thread from detached robot states:
//
//   Fresh / Stale  radius r + u + min(v_max * age, maxGrowth), centred on the pose;
//   Lost           retained at the last pose with radius r + u + maxGrowth.
//
// r is the body radius about the pose reference point, u the localization
// uncertainty. A robot whose pose disappears (measurements cleared, robot
// unregistered) after it was tracked is retained as Lost too. Elapsed time alone
// never releases a lost disc. Only these do:
//   - recovery: a newer tracked pose that is not Lost;
//   - remove(): explicit operator removal;
//   - releaseCovered(): a Valid, current detected map in the same world frame,
//     observed after the loss, that covers the whole disc: the disc lies inside
//     the workspace bounds, and every cell touching it is unmasked and either
//     Confirmed or Free with verified Free evidence and no tentative hit.
//     Partial (including a disc crossing a table edge), stale, masked, Unknown
//     (Unverified/Unobservable) and manual-only coverage release nothing.
// A released lost disc stays released: the world model keeps the lost robot's
// old pose, but only a newer pose can create a disc for that robot again.
// Discs belong to one world frame; bindFrame() with another frame drops them.
// Owner-thread only; keepOuts() and discsFor() return value copies.
class RobotKeepOutTracker final {
public:
    // Throws std::invalid_argument when validateRobotKeepOutSettings fails.
    explicit RobotKeepOutTracker(RobotKeepOutSettings settings = {});

    [[nodiscard]] const RobotKeepOutSettings& settings() const noexcept { return settings_; }
    [[nodiscard]] const std::optional<std::string>& frameId() const noexcept { return frameId_; }

    // Binds the world frame the poses belong to. Another frame (or none) drops every
    // keep-out and reports each as FrameChanged; the same frame changes nothing.
    std::vector<KeepOutReleaseEvent> bindFrame(std::optional<std::string> frameId);

    // Re-derives every disc at `now` from the robots' stored states.
    std::vector<KeepOutReleaseEvent> update(const std::map<RobotId, RobotState>& robots, Timestamp now);

    // Releases each lost keep-out the coverage fully verifies (see the class comment).
    std::vector<KeepOutReleaseEvent> releaseCovered(const KeepOutCoverage& coverage);

    // Explicit operator removal of a lost keep-out. False when the robot has none.
    bool remove(RobotId robot);

    [[nodiscard]] std::vector<RobotKeepOut> keepOuts() const;
    [[nodiscard]] std::size_t lostCount() const noexcept;
    // Discs of every robot except `ego` (all robots when nullopt), for CollisionChecker.
    [[nodiscard]] std::vector<KeepOutDisc> discsFor(std::optional<RobotId> ego) const;

    // True when the whole disc lies inside the workspace bounds (so cells cover all
    // of it) and every cell of `layout` that can touch it is unmasked and either
    // Confirmed or verified Free without a tentative hit.
    [[nodiscard]] static bool coverageVerifies(const OccupancyGridLayout& layout, const DetectedOccupancy& occupancy,
                                               const KeepOutDisc& disc);

private:
    [[nodiscard]] RobotKeepOut lostAt(RobotId robot, WorldPoint2D centre, Timestamp poseAt, Timestamp lostAt) const;
    void markReleased(const RobotKeepOut& keepOut);

    RobotKeepOutSettings settings_;
    std::optional<std::string> frameId_;
    std::map<RobotId, RobotKeepOut> keepOuts_;
    // Capture time of the pose each released lost disc was centred on.
    std::map<RobotId, Timestamp> released_;
};

} // namespace micro_robot
