#pragma once

#include "world/Obstacle.hpp"
#include "world/RobotState.hpp"
#include "world/Workspace.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace micro_robot {

// Workspace frame that obstacle coordinates belong to. Obstacles never outlive it.
struct ObstacleFrame {
    std::string frameId;
    WorkspaceBounds bounds;
};

// Frame-bound obstacle values ordered by ObstacleId. Without a frame there are no
// obstacles. The revision increases on every change to the obstacles or their
// frame binding and is never reset, so equal revisions mean equal content.
struct ObstacleSet {
    std::optional<ObstacleFrame> frame;
    std::uint64_t revision{};
    std::map<ObstacleId, Obstacle> obstacles;
};

// Independent value copy, ordered by RobotId. Mutating a snapshot cannot change
// WorldModel, and later model updates cannot change an existing snapshot.
// Future task state should be copied here when that issue-scoped type exists.
struct WorldSnapshot {
    std::map<RobotId, RobotState> robots;
    std::optional<WorkspaceBounds> workspace; // Absent until measured/configured.
    std::optional<std::string> workspaceFrameId; // Absent for dimensions-only configuration.
    ObstacleSet obstacles;
};

} // namespace micro_robot
