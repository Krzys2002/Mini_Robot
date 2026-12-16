#include "control/PathTrackingController.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {
GoalPointControllerConfig positionOnly(GoalPointControllerConfig config)
{
    config.alignFinalHeading = false;
    config.bench.continuousBearingCorrection = true;
    // The first and last approach keep the forward-only bench behaviour; the
    // point-goal plant adaptations are not tuned or validated for paths.
    config.compensatePlant = false;
    return config;
}

Pose2D asPointGoal(WorldPoint2D point)
{
    return {point.x, point.y, Radians{0.0}};
}
}

PathTrackingController::PathTrackingController(GoalPointControllerConfig config, Meters lookahead)
    : pointController_(positionOnly(config)), lookahead_(lookahead)
{
    if (!std::isfinite(lookahead.value) || lookahead.value <= 0.0)
        throw std::invalid_argument("Path lookahead must be positive and finite");
}

bool PathTrackingController::setPath(std::span<const WorldPoint2D> points, const WorkspaceBounds& bounds)
{
    std::vector<Knot> path;
    path.reserve(points.size());
    for (const auto point : points) {
        if (!bounds.contains(point)) return false;
        if (path.empty()) {
            path.push_back({point, 0.0});
            continue;
        }
        const auto& previous = path.back();
        const auto length = std::hypot(point.x.value - previous.point.x.value,
                                       point.y.value - previous.point.y.value);
        const double distance = previous.distance + length;
        if (!std::isfinite(distance)) return false;
        if (length >= MinimumSegmentMeters && distance > previous.distance)
            path.push_back({point, distance});
    }
    if (path.size() < 2 || path.back().distance <= pointController_.config().positionTolerance.value) return false;
    path_ = std::move(path);
    progress_ = 0.0;
    lastProgressAt_.reset();
    stalled_ = false;
    approachingStart_ = true;
    arrived_ = false;
    pulseRequested_ = false;
    pointController_.reset();
    aimPoint_ = path_.front().point;
    return true;
}

Pose2D PathTrackingController::destination() const noexcept
{
    return path_.empty() ? Pose2D{} : asPointGoal(path_.back().point);
}
double PathTrackingController::lookaheadMeters() const noexcept
{
    return std::min(lookahead_.value, lengthMeters() * ShortPathLookaheadFraction);
}

std::size_t PathTrackingController::segmentAt(double distance) const
{
    const auto next = std::ranges::upper_bound(path_, distance, {}, &Knot::distance);
    return next == path_.end() ? path_.size() - 2
                               : static_cast<std::size_t>(std::distance(path_.begin(), next) - 1);
}

WorldPoint2D PathTrackingController::pointAt(double distance) const
{
    const auto index = segmentAt(distance);
    const auto& a = path_[index];
    const auto& b = path_[index + 1];
    const double t = (distance - a.distance) / (b.distance - a.distance);
    return {Meters{std::lerp(a.point.x.value, b.point.x.value, t)},
            Meters{std::lerp(a.point.y.value, b.point.y.value, t)}};
}

void PathTrackingController::updateProgress(WorldPoint2D position, double lookahead)
{
    // Restrict projection to the contiguous section ahead. A crossing or a
    // nearby endpoint further along the sketch cannot select a distant segment.
    const double end = std::min(progress_ + lookahead, lengthMeters());
    double bestDistance = std::numeric_limits<double>::infinity();
    double bestProgress = progress_;
    for (auto index = segmentAt(progress_); index + 1 < path_.size() && path_[index].distance < end; ++index) {
        const auto& a = path_[index];
        const auto& b = path_[index + 1];
        const double length = b.distance - a.distance;
        const double directionX = (b.point.x.value - a.point.x.value) / length;
        const double directionY = (b.point.y.value - a.point.y.value) / length;
        const double projection = (position.x.value - a.point.x.value) * directionX
            + (position.y.value - a.point.y.value) * directionY;
        const double along = std::clamp(a.distance + projection, std::max(a.distance, progress_),
                                        std::min(b.distance, end));
        const double offset = along - a.distance;
        const double error = std::hypot(position.x.value - (a.point.x.value + offset * directionX),
                                        position.y.value - (a.point.y.value + offset * directionY));
        if (error < bestDistance) {
            bestDistance = error;
            bestProgress = along;
        }
    }
    progress_ = bestProgress;
}

bool PathTrackingController::checkProgress(double remaining, Timestamp now)
{
    if (!lastProgressAt_ || bestRemaining_ - remaining >= MinimumSegmentMeters) {
        bestRemaining_ = remaining;
        lastProgressAt_ = now;
    }
    stalled_ = now >= *lastProgressAt_ && now - *lastProgressAt_ >= NoProgressTimeout;
    return !stalled_;
}

std::optional<VelocityCommand> PathTrackingController::calculate(const ControlInput& input)
{
    pulseRequested_ = false;
    if (path_.empty() || !input.robot.pose || input.tracking.status != TrackingStatus::Fresh) return {};
    if (arrived_ || stalled_) return VelocityCommand{};
    const auto& pose = *input.robot.pose;
    const auto& config = pointController_.config();
    const double lookahead = lookaheadMeters();
    if (approachingStart_) {
        const auto& start = path_.front().point;
        // The first waypoint is a handoff to pursuit. Limit the capture radius
        // to a fraction of both lookahead and the first segment on short paths.
        const double entryRadius = std::min({.012, lookahead / 4., path_[1].distance / 4.});
        const double startDistance = std::hypot(pose.x.value - start.x.value, pose.y.value - start.y.value);
        if (config.bench.forwardMinimumMetersPerSecond == 0. || startDistance > entryRadius) {
            auto pointInput = input;
            pointInput.target = asPointGoal(start);
            const auto approach = pointController_.calculate(pointInput);
            if (!approach) return {};
            if (pointController_.controlState() != GoalControlState::Arrived) {
                if (!checkProgress(startDistance, input.cycleAt)) return VelocityCommand{};
                pulseRequested_ = pointController_.commandIsPulse();
                return approach;
            }
        }
        approachingStart_ = false;
        lastProgressAt_.reset();
        pointController_.reset();
    }

    updateProgress({pose.x, pose.y}, lookahead);
    const double remaining = lengthMeters() - progress_;
    const auto& end = path_.back().point;
    const double endpointDistance = std::hypot(pose.x.value - end.x.value, pose.y.value - end.y.value);
    const double distanceToGo = remaining > lookahead ? remaining : std::min(lookahead, endpointDistance);
    if (!checkProgress(distanceToGo, input.cycleAt)) return VelocityCommand{};
    aimPoint_ = pointAt(std::min(progress_ + lookahead, lengthMeters()));
    if (remaining <= lookahead) {
        auto pointInput = input;
        pointInput.target = destination();
        const auto command = pointController_.calculate(pointInput);
        pulseRequested_ = pointController_.commandIsPulse();
        if (pointController_.controlState() == GoalControlState::Arrived) {
            progress_ = lengthMeters();
            arrived_ = true;
        }
        return command;
    }
    auto approach = pointController_.evaluate(pose, asPointGoal(*aimPoint_));
    if (!approach) return {};

    // A loop may put the lookahead point back at the measured position. Aim at
    // an earlier point in the same pursuit window instead of faulting or
    // skipping the loop. Avoid dividing by a near-zero pursuit chord.
    auto knot = std::ranges::lower_bound(path_, progress_ + lookahead, {}, &Knot::distance);
    while (approach && approach->error.distanceMeters < MinimumPursuitChordMeters && knot != path_.begin()) {
        --knot;
        aimPoint_ = pointAt(std::max(progress_, knot->distance));
        approach = pointController_.evaluate(pose, asPointGoal(*aimPoint_));
        if (knot->distance <= progress_) break;
    }
    if (!approach) return {};
    const double bearing = approach->error.bearingRadians;
    const double distance = approach->error.distanceMeters;
    if (distance < MinimumPursuitChordMeters) return VelocityCommand{};
    if (std::abs(bearing) >= config.turnInPlaceAngle.value) {
        const double requested = std::copysign(std::max(std::abs(config.bearingGainPerSecond * bearing),
            config.bench.turnMinimumRadiansPerSecond), bearing);
        const double angular = std::clamp(requested,
            -config.maximumAngularRadiansPerSecond, config.maximumAngularRadiansPerSecond);
        return VelocityCommand{0.0, angular};
    }

    const double speedForDistance = std::min(config.maximumLinearMetersPerSecond,
        config.positionGainPerSecond * distance);
    const double turnScale = 1.0 - std::abs(bearing) / config.turnInPlaceAngle.value;
    const double curvatureNumerator = 2.0 * std::sin(bearing);
    const double speedForTurn = curvatureNumerator == 0.0 ? config.maximumLinearMetersPerSecond
        : (config.maximumAngularRadiansPerSecond / std::abs(curvatureNumerator)) * distance;
    // Keep the pursuit curvature when applying the forward minimum. The
    // angular cap may still reduce the speed through a tight turn.
    const double linear = std::min(std::max(speedForDistance * turnScale, config.bench.forwardMinimumMetersPerSecond),
                                   speedForTurn);
    const double angular = std::clamp((linear / distance) * curvatureNumerator,
        -config.maximumAngularRadiansPerSecond, config.maximumAngularRadiansPerSecond);
    return VelocityCommand{linear, angular};
}

} // namespace micro_robot
