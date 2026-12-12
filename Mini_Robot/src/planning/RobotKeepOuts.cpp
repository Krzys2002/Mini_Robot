#include "planning/RobotKeepOuts.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {

[[nodiscard]] double seconds(Duration duration) noexcept
{
    return std::chrono::duration<double>(duration).count();
}

// Distance from `point` to the closed axis-aligned box [low, high].
[[nodiscard]] double boxDistance(WorldPoint2D point, WorldPoint2D low, WorldPoint2D high) noexcept
{
    const double dx = std::max({low.x.value - point.x.value, 0.0, point.x.value - high.x.value});
    const double dy = std::max({low.y.value - point.y.value, 0.0, point.y.value - high.y.value});
    return std::hypot(dx, dy);
}

[[nodiscard]] bool cellVerifies(const DetectedCell& cell) noexcept
{
    if (cell.maskedSince) return false;
    if (cell.state == DetectedCellState::Confirmed) return true;
    return cell.state == DetectedCellState::Free && !cell.tentative && cell.verifiedFreeSince.has_value();
}

} // namespace

std::string validateRobotKeepOutSettings(const RobotKeepOutSettings& settings)
{
    if (auto error = validateRobotBodyModel(settings.body); !error.empty()) return error;
    if (!std::isfinite(settings.maxGrowth.value) || settings.maxGrowth.value < 0.0
        || settings.maxGrowth.value > kMaxRobotBodyDistanceMeters)
        return "Keep-out maximum growth must be non-negative and at most 0.5 m.";
    return {};
}

const char* keepOutStateName(KeepOutState state) noexcept
{
    switch (state) {
    case KeepOutState::Fresh: return "fresh";
    case KeepOutState::Stale: return "stale";
    case KeepOutState::Lost: return "lost";
    }
    return "unknown keep-out state";
}

const char* keepOutReleaseName(KeepOutRelease release) noexcept
{
    switch (release) {
    case KeepOutRelease::Recovered: return "tracking recovered";
    case KeepOutRelease::OperatorRemoved: return "removed by the operator";
    case KeepOutRelease::CoverageVerified: return "covered by a valid detected map";
    case KeepOutRelease::FrameChanged: return "world frame changed";
    }
    return "unknown keep-out release";
}

RobotKeepOutTracker::RobotKeepOutTracker(RobotKeepOutSettings settings) : settings_(settings)
{
    if (const auto error = validateRobotKeepOutSettings(settings_); !error.empty())
        throw std::invalid_argument("Invalid keep-out settings: " + error);
}

std::optional<std::string> RobotKeepOutTracker::frameId() const
{
    if (!bound_) return std::nullopt;
    return workspace_->frameId;
}

std::optional<std::string> RobotKeepOutTracker::suspendedFrameId() const
{
    if (bound_ || !workspace_) return std::nullopt;
    return workspace_->frameId;
}

std::vector<KeepOutReleaseEvent> RobotKeepOutTracker::bindFrame(std::optional<std::string> frameId,
                                                                std::optional<WorkspaceBounds> bounds)
{
    std::vector<KeepOutReleaseEvent> released;
    if (!frameId) {
        // A lost frame is not a new one: suspend, so a lost robot is never forgotten
        // just because calibration was briefly unavailable.
        bound_ = false;
        return released;
    }
    Workspace next{std::move(*frameId), bounds};
    if (workspace_ && *workspace_ == next) {
        bound_ = true;
        return released;
    }
    for (const auto& [robot, keepOut] : keepOuts_) released.push_back({robot, KeepOutRelease::FrameChanged});
    keepOuts_.clear();
    released_.clear();
    workspace_ = std::move(next);
    bound_ = true;
    return released;
}

RobotKeepOut RobotKeepOutTracker::lostAt(RobotId robot, WorldPoint2D centre, Timestamp poseAt, Timestamp lostAt) const
{
    const double radius =
        settings_.body.radius.value + settings_.body.localizationUncertainty.value + settings_.maxGrowth.value;
    return RobotKeepOut{robot,
                        KeepOutDisc{centre, Meters{radius}},
                        KeepOutState::Lost,
                        poseAt,
                        lostAt >= poseAt ? lostAt - poseAt : Duration::zero(),
                        settings_.maxGrowth,
                        lostAt};
}

void RobotKeepOutTracker::markReleased(const RobotKeepOut& keepOut)
{
    released_[keepOut.robot] = keepOut.poseCapturedAt;
}

std::vector<KeepOutReleaseEvent> RobotKeepOutTracker::update(const std::map<RobotId, RobotState>& robots, Timestamp now)
{
    std::vector<KeepOutReleaseEvent> released;
    if (!bound_) return released;
    const std::string& frameId = workspace_->frameId;
    std::map<RobotId, RobotKeepOut> next;
    for (const auto& [robot, state] : robots) {
        const auto previous = keepOuts_.find(robot);
        const bool wasLost = previous != keepOuts_.end() && previous->second.state == KeepOutState::Lost;
        const bool tracked = state.pose && state.poseUpdatedAt && state.tracking && std::isfinite(state.pose->x.value)
            && std::isfinite(state.pose->y.value);
        // WorldModel clears poses when its frame changes, so a stored pose belongs to
        // the installed frame; a pose that names another frame is not trusted.
        const bool inFrame = tracked
            && (!state.tracking->provenance || !state.tracking->provenance->frameId
                || *state.tracking->provenance->frameId == frameId);
        // A released lost disc comes back only with a newer pose.
        if (const auto done = released_.find(robot); done != released_.end()) {
            if (!tracked || !inFrame || *state.poseUpdatedAt <= done->second) continue;
            released_.erase(done);
        }
        if (!tracked || !inFrame) {
            if (previous != keepOuts_.end()) {
                // Tracking disappeared: keep the last disc as lost, never drop it.
                next.emplace(robot, wasLost ? previous->second
                                            : lostAt(robot, previous->second.disc.centre,
                                                     previous->second.poseCapturedAt, now));
            }
            continue;
        }
        const WorldPoint2D centre{state.pose->x, state.pose->y};
        const auto poseAt = *state.poseUpdatedAt;
        const auto info = evaluateTracking(state, now);
        if (info.status == TrackingStatus::Lost) {
            if (wasLost && previous->second.poseCapturedAt >= poseAt) {
                next.emplace(robot, previous->second);
            } else {
                const auto becameLost = state.tracking->invalidated || now < poseAt
                    ? now
                    : std::min(now, poseAt + state.tracking->thresholds.lostAfter);
                next.emplace(robot, lostAt(robot, centre, poseAt, becameLost));
            }
            continue;
        }
        if (wasLost && poseAt <= previous->second.poseCapturedAt) {
            // Not a newer measurement: the lost disc stays.
            next.emplace(robot, previous->second);
            continue;
        }
        if (wasLost) released.push_back({robot, KeepOutRelease::Recovered});
        const auto age = info.age.value_or(Duration::zero());
        const auto growth = motionAllowance(settings_.body, seconds(age), settings_.maxGrowth);
        const double radius = settings_.body.radius.value + settings_.body.localizationUncertainty.value + growth.value;
        next.emplace(robot, RobotKeepOut{robot, KeepOutDisc{centre, Meters{radius}},
                                         info.status == TrackingStatus::Fresh ? KeepOutState::Fresh : KeepOutState::Stale,
                                         poseAt, age, growth, std::nullopt});
    }
    // Robots no longer registered keep their last disc as lost.
    for (const auto& [robot, keepOut] : keepOuts_) {
        if (robots.contains(robot)) continue;
        next.emplace(robot, keepOut.state == KeepOutState::Lost
                                ? keepOut
                                : lostAt(robot, keepOut.disc.centre, keepOut.poseCapturedAt, now));
    }
    keepOuts_ = std::move(next);
    return released;
}

bool RobotKeepOutTracker::coverageVerifies(const OccupancyGridLayout& layout, const DetectedOccupancy& occupancy,
                                           const KeepOutDisc& disc)
{
    if (!(occupancy.layout == layout.key()) || occupancy.cells.size() != layout.cellCount()) return false;
    const double x = disc.centre.x.value, y = disc.centre.y.value, radius = disc.radius.value;
    // Every point of the disc must lie on the table the map observes. A disc
    // reaching past a workspace edge has area no cell (and no evidence) covers,
    // so the robot may still be there: the disc is retained.
    const auto minimum = layout.bounds().minimum();
    const auto maximum = layout.bounds().maximum();
    if (!(x - radius >= minimum.x.value && x + radius <= maximum.x.value && y - radius >= minimum.y.value
          && y + radius <= maximum.y.value))
        return false;
    const double cell = layout.cellSize().value;
    const double half = cell / 2.0;
    const auto columns = static_cast<long long>(layout.columns());
    const auto rows = static_cast<long long>(layout.rows());
    const auto firstColumn = std::max(0LL, static_cast<long long>(std::floor((x - radius - minimum.x.value) / cell)) - 1);
    const auto lastColumn = std::min(columns - 1, static_cast<long long>(std::floor((x + radius - minimum.x.value) / cell)) + 1);
    const auto firstRow = std::max(0LL, static_cast<long long>(std::floor((y - radius - minimum.y.value) / cell)) - 1);
    const auto lastRow = std::min(rows - 1, static_cast<long long>(std::floor((y + radius - minimum.y.value) / cell)) + 1);
    std::size_t covered = 0;
    for (auto row = firstRow; row <= lastRow; ++row) {
        for (auto column = firstColumn; column <= lastColumn; ++column) {
            const auto id = layout.cellAt(GridIndex{static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(row)});
            if (!id) continue;
            const auto centre = *layout.centre(*id);
            const WorldPoint2D low{Meters{centre.x.value - half}, Meters{centre.y.value - half}};
            const WorldPoint2D high{Meters{centre.x.value + half}, Meters{centre.y.value + half}};
            if (boxDistance(disc.centre, low, high) > radius) continue;
            if (!cellVerifies(occupancy.cells[id->value()])) return false;
            ++covered;
        }
    }
    return covered != 0;
}

std::vector<KeepOutReleaseEvent> RobotKeepOutTracker::releaseCovered(const KeepOutCoverage& coverage)
{
    std::vector<KeepOutReleaseEvent> released;
    if (!coverage.detectorValid || !coverage.layout || !coverage.occupancy || !bound_
        || coverage.frameId != workspace_->frameId || !coverage.occupancy->lastObservationAt)
        return released;
    // A map with the same frame ID but other bounds observes another workspace,
    // even when its occupancy and layout agree with each other.
    if (workspace_->bounds && !(coverage.layout->bounds() == *workspace_->bounds)) return released;
    for (auto it = keepOuts_.begin(); it != keepOuts_.end();) {
        const auto& keepOut = it->second;
        // The evidence must come from an observation after the robot was lost.
        const bool eligible = keepOut.state == KeepOutState::Lost && keepOut.lostAt
            && *coverage.occupancy->lastObservationAt > *keepOut.lostAt
            && coverageVerifies(*coverage.layout, *coverage.occupancy, keepOut.disc);
        if (eligible) {
            released.push_back({it->first, KeepOutRelease::CoverageVerified});
            markReleased(it->second);
            it = keepOuts_.erase(it);
        } else {
            ++it;
        }
    }
    return released;
}

bool RobotKeepOutTracker::remove(RobotId robot)
{
    const auto found = keepOuts_.find(robot);
    if (found == keepOuts_.end() || found->second.state != KeepOutState::Lost) return false;
    markReleased(found->second);
    keepOuts_.erase(found);
    return true;
}

std::vector<RobotKeepOut> RobotKeepOutTracker::keepOuts() const
{
    std::vector<RobotKeepOut> out;
    out.reserve(keepOuts_.size());
    for (const auto& [robot, keepOut] : keepOuts_) out.push_back(keepOut);
    return out;
}

std::size_t RobotKeepOutTracker::lostCount() const noexcept
{
    return static_cast<std::size_t>(std::count_if(keepOuts_.begin(), keepOuts_.end(), [](const auto& entry) {
        return entry.second.state == KeepOutState::Lost;
    }));
}

std::vector<KeepOutDisc> RobotKeepOutTracker::discsFor(std::optional<RobotId> ego) const
{
    std::vector<KeepOutDisc> discs;
    if (!bound_) return discs;
    for (const auto& [robot, keepOut] : keepOuts_)
        if (!ego || robot != *ego) discs.push_back(keepOut.disc);
    return discs;
}

} // namespace micro_robot
