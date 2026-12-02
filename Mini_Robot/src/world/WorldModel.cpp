#include "world/WorldModel.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace micro_robot {

bool WorldModel::registerRobot(RobotId id, Timestamp registeredAt)
{
    return robots_.try_emplace(id, RobotState{id, registeredAt, std::nullopt, std::nullopt, std::nullopt}).second;
}

bool WorldModel::removeRobot(RobotId id) { return robots_.erase(id) != 0; }

PoseUpdateResult WorldModel::updatePose(RobotId id, const Pose2D& pose, Timestamp updatedAt)
{
    const auto found = robots_.find(id);
    if (found == robots_.end()) {
        return PoseUpdateResult::UnknownRobot;
    }
    if (!std::isfinite(pose.x.value) || !std::isfinite(pose.y.value)
        || !std::isfinite(pose.heading.value)) {
        return PoseUpdateResult::InvalidPose;
    }
    auto& state = found->second;
    if (updatedAt < state.registeredAt
        || (state.poseUpdatedAt && updatedAt <= *state.poseUpdatedAt)) {
        return PoseUpdateResult::StaleTimestamp;
    }
    state.pose = pose;
    state.poseUpdatedAt = updatedAt;
    state.tracking.reset();
    return PoseUpdateResult::Applied;
}

PoseUpdateResult WorldModel::updateTrackedPose(RobotId id, const Pose2D& pose,
                                             Timestamp capturedAt, TrackingThresholds thresholds,
                                             std::optional<Pose2D> rawPose, double continuousHeading,
                                             std::optional<PlanarVelocity> velocity, std::optional<double> quality, std::optional<MeasurementProvenance> provenance, std::optional<Timestamp> publishedAt)
{
    if ((provenance && provenance->observedAt!=capturedAt) || (publishedAt && *publishedAt<capturedAt)) return PoseUpdateResult::InvalidPose;
    if (thresholds.staleAfter <= Duration::zero() || thresholds.lostAfter <= thresholds.staleAfter)
        return PoseUpdateResult::InvalidPose;
    if (!std::isfinite(continuousHeading)
        || (quality && (!std::isfinite(*quality) || *quality < 0 || *quality > 1))
        || (velocity && (!std::isfinite(velocity->xMetersPerSecond)
            || !std::isfinite(velocity->yMetersPerSecond) || !std::isfinite(velocity->radiansPerSecond)))
        || (rawPose && (!std::isfinite(rawPose->x.value) || !std::isfinite(rawPose->y.value)
            || !std::isfinite(rawPose->heading.value)))) return PoseUpdateResult::InvalidPose;
    const auto result = updatePose(id, pose, capturedAt);
    if (result == PoseUpdateResult::Applied) robots_.at(id).tracking = TrackingMetadata{thresholds, false, rawPose, velocity, quality, continuousHeading, std::move(provenance), publishedAt};
    return result;
}
void WorldModel::invalidateTracking(RobotId id)
{
    const auto found = robots_.find(id);
    if (found != robots_.end() && found->second.tracking) found->second.tracking->invalidated = true;
}
void WorldModel::clearMeasurements()
{
    for (auto& [id, state] : robots_) {
        state.pose.reset();
        state.poseUpdatedAt.reset();
        state.tracking.reset();
    }
}
TrackingInfo evaluateTracking(const RobotState& state, Timestamp now)
{
    if (!state.tracking || !state.poseUpdatedAt) return {};
    if (now < *state.poseUpdatedAt) return {TrackingStatus::Lost, {}, {}};
    const auto age = now - *state.poseUpdatedAt;
    const double confidence = state.tracking->measurementQuality.value_or(1.0)
        * std::max(0.0, 1.0 - std::chrono::duration<double>(age).count()
            / std::chrono::duration<double>(state.tracking->thresholds.lostAfter).count());
    if (state.tracking->invalidated || age >= state.tracking->thresholds.lostAfter)
        return {TrackingStatus::Lost, age, 0.0};
    if (age >= state.tracking->thresholds.staleAfter) return {TrackingStatus::Stale, age, confidence};
    return {TrackingStatus::Fresh, age, confidence};
}

TrackingInfo WorldModel::tracking(RobotId id, Timestamp now) const
{
    const auto found = robots_.find(id);
    if (found == robots_.end()) return {};
    return evaluateTracking(found->second, now);
}

std::optional<RobotState> WorldModel::robot(RobotId id) const
{
    const auto found = robots_.find(id);
    if (found == robots_.end()) {
        return std::nullopt;
    }
    return found->second;
}

std::size_t WorldModel::robotCount() const noexcept { return robots_.size(); }

WorldSnapshot WorldModel::snapshot() const { return {robots_, workspace_, workspaceFrameId_, obstacles()}; }

std::optional<WorkspaceBounds> WorldModel::workspaceBounds() const { return workspace_; }

void WorldModel::setWorkspaceBounds(std::optional<WorkspaceBounds> bounds)
{
    const auto previous = obstacleFrame();
    workspace_ = bounds;
    workspaceFrameId_.reset();
    rebindObstacles(previous);
}
void WorldModel::setWorkspaceFrame(WorkspaceBounds bounds, std::string frameId)
{
    if (frameId.empty()) throw std::invalid_argument("Workspace frame identity is required.");
    const auto previous = obstacleFrame();
    clearMeasurements();
    workspace_ = bounds;
    workspaceFrameId_ = std::move(frameId);
    rebindObstacles(previous);
}

std::optional<ObstacleFrame> WorldModel::obstacleFrame() const
{
    if (!workspace_ || !workspaceFrameId_) return std::nullopt;
    return ObstacleFrame{*workspaceFrameId_, *workspace_};
}

void WorldModel::rebindObstacles(const std::optional<ObstacleFrame>& previous)
{
    const auto current = obstacleFrame();
    const bool sameBinding = previous.has_value() == current.has_value()
        && (!previous || (previous->frameId == current->frameId && previous->bounds == current->bounds));
    if (sameBinding) return;
    // Obstacle coordinates cannot be reinterpreted in another frame or extent.
    obstacles_.clear();
    ++obstacleRevision_;
}

ObstacleEditResult WorldModel::addObstacle(std::vector<WorldPoint2D> vertices)
{
    if (!obstacleFrame()) return {ObstacleEditStatus::NoWorkspaceFrame, std::nullopt, std::nullopt};
    if (obstacles_.size() >= kMaxObstacles) return {ObstacleEditStatus::CapacityExceeded, std::nullopt, std::nullopt};
    if (nextObstacleId_ == std::numeric_limits<std::uint64_t>::max())
        return {ObstacleEditStatus::IdsExhausted, std::nullopt, std::nullopt};
    auto validation = ObstaclePolygon::validate(std::move(vertices), *workspace_);
    if (!validation) return {ObstacleEditStatus::InvalidGeometry, std::nullopt, validation.error};
    const ObstacleId id{nextObstacleId_++};
    obstacles_.emplace(id, Obstacle{id, std::move(*validation.polygon)});
    ++obstacleRevision_;
    return {ObstacleEditStatus::Applied, id, std::nullopt};
}

ObstacleEditResult WorldModel::changeObstacle(ObstacleId id, std::vector<WorldPoint2D> vertices)
{
    if (!obstacleFrame()) return {ObstacleEditStatus::NoWorkspaceFrame, std::nullopt, std::nullopt};
    const auto found = obstacles_.find(id);
    if (found == obstacles_.end()) return {ObstacleEditStatus::UnknownObstacle, std::nullopt, std::nullopt};
    auto validation = ObstaclePolygon::validate(std::move(vertices), *workspace_);
    if (!validation) return {ObstacleEditStatus::InvalidGeometry, std::nullopt, validation.error};
    if (!(found->second.polygon == *validation.polygon)) {
        found->second.polygon = std::move(*validation.polygon);
        ++obstacleRevision_;
    }
    return {ObstacleEditStatus::Applied, id, std::nullopt};
}

ObstacleEditResult WorldModel::removeObstacle(ObstacleId id)
{
    if (!obstacleFrame()) return {ObstacleEditStatus::NoWorkspaceFrame, std::nullopt, std::nullopt};
    if (obstacles_.erase(id) == 0) return {ObstacleEditStatus::UnknownObstacle, std::nullopt, std::nullopt};
    ++obstacleRevision_;
    return {ObstacleEditStatus::Applied, id, std::nullopt};
}

std::optional<Obstacle> WorldModel::obstacle(ObstacleId id) const
{
    const auto found = obstacles_.find(id);
    if (found == obstacles_.end()) return std::nullopt;
    return found->second;
}

ObstacleSet WorldModel::obstacles() const { return {obstacleFrame(), obstacleRevision_, obstacles_}; }

std::optional<ObstacleMap> WorldModel::obstacleMap() const
{
    const auto frame = obstacleFrame();
    if (!frame) return std::nullopt;
    return ObstacleMap{frame->frameId, frame->bounds, nextObstacleId_, obstacles_};
}

ObstacleLoadResult WorldModel::loadObstacles(const ObstacleMap& map)
{
    const auto frame = obstacleFrame();
    if (!frame) return {ObstacleLoadStatus::NoWorkspaceFrame, "No workspace frame is installed."};
    if (map.frameId != frame->frameId || !(map.bounds == frame->bounds))
        return {ObstacleLoadStatus::WrongFrame, "Obstacle map belongs to another workspace frame or extent."};
    if (auto error = validateObstacleMap(map); !error.empty())
        return {ObstacleLoadStatus::InvalidMap, std::move(error)};
    obstacles_ = map.obstacles;
    nextObstacleId_ = std::max(nextObstacleId_, map.nextObstacleId);
    ++obstacleRevision_;
    return {ObstacleLoadStatus::Applied, {}};
}

} // namespace micro_robot
