#pragma once

#include "world/ObstacleMapFile.hpp"
#include "world/WorldSnapshot.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

enum class PoseUpdateResult { Applied, UnknownRobot, StaleTimestamp, InvalidPose };

// Checked in this order; any status other than Applied leaves the model unchanged.
enum class ObstacleEditStatus {
    Applied,
    NoWorkspaceFrame,  // Obstacles need an installed frame (setWorkspaceFrame).
    UnknownObstacle,   // Change/remove of an absent or already removed ID.
    CapacityExceeded,  // Add beyond kMaxObstacles.
    IdsExhausted,      // The allocator cannot issue another unused ID.
    InvalidGeometry,   // See geometryError.
};

struct ObstacleEditResult {
    ObstacleEditStatus status;
    std::optional<ObstacleId> id;                       // Set when Applied.
    std::optional<ObstacleGeometryError> geometryError; // Set for InvalidGeometry.

    [[nodiscard]] explicit operator bool() const noexcept { return status == ObstacleEditStatus::Applied; }
};

enum class ObstacleLoadStatus {
    Applied,
    NoWorkspaceFrame, // No installed frame to bind the loaded map to.
    WrongFrame,       // Map frame ID or bounds differ from the installed frame.
    InvalidMap,       // validateObstacleMap() failed; see error.
};

struct ObstacleLoadResult {
    ObstacleLoadStatus status;
    std::string error; // Empty when Applied.

    [[nodiscard]] explicit operator bool() const noexcept { return status == ObstacleLoadStatus::Applied; }
};

// One authoritative registry, used on its owning thread. No background work,
// automatic clock reads, filtering, communication, capture, or rendering.
// Snapshot copies may be handed off to other threads through the application.
// The composition root owns one instance and injects references into services.
// Copying/moving the registry is forbidden; use snapshot() for detached state.
// Obstacles are stored here too, bound to the installed workspace frame.
// Future task domain storage belongs here, with corresponding
// value fields in WorldSnapshot, rather than separate authoritative registries.
class WorldModel final {
public:
    WorldModel() = default;
    WorldModel(const WorldModel&) = delete;
    WorldModel& operator=(const WorldModel&) = delete;
    WorldModel(WorldModel&&) = delete;
    WorldModel& operator=(WorldModel&&) = delete;

    // False for an existing ID; duplicates never reset its pose or timestamps.
    [[nodiscard]] bool registerRobot(RobotId id, Timestamp registeredAt);
    [[nodiscard]] bool removeRobot(RobotId id);

    // Pose is already in world metres/radians. Heading is stored as supplied.
    // Updates cannot precede registration. Once a pose exists, only a strictly
    // newer timestamp is accepted. Failed updates leave all state unchanged.
    [[nodiscard]] PoseUpdateResult updatePose(RobotId id, const Pose2D& pose,
                                            Timestamp updatedAt);

    // Apply tracked measurements on the owner thread. Rejections leave state intact.
    [[nodiscard]] PoseUpdateResult updateTrackedPose(RobotId id, const Pose2D& pose,
                                                     Timestamp capturedAt, TrackingThresholds thresholds,
                                                     std::optional<Pose2D> rawPose = {}, double continuousHeading = 0,
                                                     std::optional<PlanarVelocity> velocity = {},
                                                     std::optional<double> quality = {},
                                        std::optional<MeasurementProvenance> provenance = {}, std::optional<Timestamp> publishedAt = {});
    void invalidateTracking(RobotId id);
    // Explicit active-frame replacement: old coordinates cannot survive in a new frame.
    // Registry/transport identity remains intact. Owner thread only.
    void clearMeasurements();
    // Explicit time avoids hidden clocks. A time before capture is conservatively lost.
    [[nodiscard]] TrackingInfo tracking(RobotId id, Timestamp now) const;
    [[nodiscard]] std::optional<RobotState> robot(RobotId id) const;
    [[nodiscard]] std::size_t robotCount() const noexcept;
    [[nodiscard]] WorldSnapshot snapshot() const;

    // Same owning thread as robot state. Bounds describe the table; they do not
    // establish camera calibration or clamp/rewrite existing robot measurements.
    void setWorkspaceBounds(std::optional<WorkspaceBounds> bounds);
    [[nodiscard]] std::optional<WorkspaceBounds> workspaceBounds() const;
    [[nodiscard]] std::optional<std::string> workspaceFrameId() const { return workspaceFrameId_; }
    // Explicit active-frame installation clears old coordinates and keeps its identity
    // in detached snapshots. A nonempty frame identity is required with bounds.
    // Reinstalling the identical frame ID and bounds keeps obstacles; any other
    // frame, and every setWorkspaceBounds() call, removes them.
    void setWorkspaceFrame(WorkspaceBounds bounds, std::string frameId);

    // Owner thread only. Vertices are world metres in the installed frame; see
    // ObstaclePolygon::validate() for geometry rules and winding normalization.
    // A new obstacle gets a fresh ID that is never reused. A change keeps the ID;
    // an identical change is Applied without advancing the revision.
    [[nodiscard]] ObstacleEditResult addObstacle(std::vector<WorldPoint2D> vertices);
    [[nodiscard]] ObstacleEditResult changeObstacle(ObstacleId id, std::vector<WorldPoint2D> vertices);
    [[nodiscard]] ObstacleEditResult removeObstacle(ObstacleId id);
    [[nodiscard]] std::optional<Obstacle> obstacle(ObstacleId id) const;
    [[nodiscard]] std::size_t obstacleCount() const noexcept { return obstacles_.size(); }
    [[nodiscard]] std::uint64_t obstacleRevision() const noexcept { return obstacleRevision_; }
    [[nodiscard]] ObstacleSet obstacles() const;

    // Explicit save/load (owner thread). obstacleMap() is absent without a frame.
    // loadObstacles() replaces every obstacle at once or, on any failure, nothing.
    // Loaded IDs are kept and the allocator advances to at least the map's
    // nextObstacleId (never backwards), so later adds cannot collide with them.
    [[nodiscard]] std::optional<ObstacleMap> obstacleMap() const;
    [[nodiscard]] ObstacleLoadResult loadObstacles(const ObstacleMap& map);

private:
    [[nodiscard]] std::optional<ObstacleFrame> obstacleFrame() const;
    void rebindObstacles(const std::optional<ObstacleFrame>& previous);

    std::map<RobotId, RobotState> robots_;
    std::optional<WorkspaceBounds> workspace_;
    std::optional<std::string> workspaceFrameId_;
    std::map<ObstacleId, Obstacle> obstacles_;
    std::uint64_t obstacleRevision_{};
    std::uint64_t nextObstacleId_{1};
};

} // namespace micro_robot
