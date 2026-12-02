#pragma once

#include "common/Pose2D.hpp"
#include "common/RobotId.hpp"
#include "common/Time.hpp"
#include "world/TrackingState.hpp"

#include <optional>

namespace micro_robot {

// Stored application state only. Registration does not imply connection or
// tracking. Pose and its timestamp are either both present or both absent.
struct RobotState {
    RobotId id;
    Timestamp registeredAt;
    std::optional<Pose2D> pose;
    std::optional<Timestamp> poseUpdatedAt;
    std::optional<TrackingMetadata> tracking;
};

// Pure tracking classification of one stored state at `now` (same steady clock
// as poseUpdatedAt): Fresh below staleAfter, Stale until lostAfter, then Lost.
// Unknown without a tracked pose; an invalidated pose or a time before its
// capture is conservatively Lost. WorldModel::tracking uses the same rule, so a
// consumer of detached snapshots never re-implements the thresholds.
[[nodiscard]] TrackingInfo evaluateTracking(const RobotState& state, Timestamp now);

} // namespace micro_robot
