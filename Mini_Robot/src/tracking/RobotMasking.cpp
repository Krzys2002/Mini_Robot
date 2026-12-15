#include "tracking/RobotMasking.hpp"

#include "calibration/ElevatedLocalization.hpp"
#include "calibration/WorkspaceCalibration.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace micro_robot {
namespace {

[[nodiscard]] bool validDistance(Meters value) noexcept
{
    return std::isfinite(value.value) && value.value >= 0.0 && value.value <= kMaxRobotBodyDistanceMeters;
}

[[nodiscard]] double seconds(Duration duration) noexcept
{
    return std::chrono::duration<double>(duration).count();
}

[[nodiscard]] Duration absoluteDifference(Timestamp a, Timestamp b) noexcept
{
    return a >= b ? a - b : b - a;
}

struct Disc {
    WorldPoint2D centre;
    double radius{};
};

// The silhouette of one robot on the table: the hull of two discs (equal when flat).
struct Silhouette {
    Disc ground;
    Disc top;
    bool approximate{};
};

[[nodiscard]] Silhouette silhouetteAt(WorldPoint2D pose, RobotId robot, double dilation, const RobotMaskCamera& camera,
                                      const RobotBodyModel& body)
{
    const Disc ground{pose, body.radius.value + dilation};
    if (!camera.position) return {ground, ground, true};
    double height = body.height.value;
    if (const auto mount = camera.mountHeights.find(robot); mount != camera.mountHeights.end())
        height = std::max(height, mount->second);
    const auto& c = *camera.position;
    if (!(height > 0.0)) return {ground, ground, false};
    if (!std::isfinite(c[0]) || !std::isfinite(c[1]) || !std::isfinite(c[2]) || c[2] < height + kMinCameraClearanceMeters)
        return {ground, ground, true};
    // A point at height z above table point q projects onto the table at
    // C + s (q - C) with s = cz / (cz - z), so the top disc maps to a disc scaled
    // by s about the camera foot; intermediate heights lie in the hull.
    const double scale = c[2] / (c[2] - height);
    const WorldPoint2D topCentre{Meters{c[0] + scale * (pose.x.value - c[0])},
                                 Meters{c[1] + scale * (pose.y.value - c[1])}};
    return {ground, Disc{topCentre, scale * ground.radius}, false};
}

// Marks every cell whose box can touch the silhouette: its centre lies within
// the cell circumradius of the hull. Returns the number of cells covered.
std::size_t cover(const OccupancyGridLayout& layout, const Silhouette& shape, std::vector<std::uint8_t>& cells)
{
    const double reach = layout.circumradius().value;
    const double cell = layout.cellSize().value;
    const auto minimum = layout.bounds().minimum();
    const double left = std::min(shape.ground.centre.x.value - shape.ground.radius, shape.top.centre.x.value - shape.top.radius) - reach;
    const double right = std::max(shape.ground.centre.x.value + shape.ground.radius, shape.top.centre.x.value + shape.top.radius) + reach;
    const double bottom = std::min(shape.ground.centre.y.value - shape.ground.radius, shape.top.centre.y.value - shape.top.radius) - reach;
    const double top = std::max(shape.ground.centre.y.value + shape.ground.radius, shape.top.centre.y.value + shape.top.radius) + reach;
    const auto columns = static_cast<long long>(layout.columns());
    const auto rows = static_cast<long long>(layout.rows());
    const auto firstColumn = std::max(0LL, static_cast<long long>(std::floor((left - minimum.x.value) / cell)));
    const auto lastColumn = std::min(columns - 1, static_cast<long long>(std::floor((right - minimum.x.value) / cell)));
    const auto firstRow = std::max(0LL, static_cast<long long>(std::floor((bottom - minimum.y.value) / cell)));
    const auto lastRow = std::min(rows - 1, static_cast<long long>(std::floor((top - minimum.y.value) / cell)));
    std::size_t covered = 0;
    for (auto row = firstRow; row <= lastRow; ++row) {
        for (auto column = firstColumn; column <= lastColumn; ++column) {
            const auto id = layout.cellAt(GridIndex{static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(row)});
            if (!id) continue;
            const auto centre = *layout.centre(*id);
            if (discHullDistance(centre, shape.ground.centre, shape.ground.radius, shape.top.centre, shape.top.radius)
                <= reach) {
                cells[id->value()] = 1;
                ++covered;
            }
        }
    }
    return covered;
}

[[nodiscard]] bool finitePose(const Pose2D& pose) noexcept
{
    return std::isfinite(pose.x.value) && std::isfinite(pose.y.value);
}

} // namespace

std::string validateRobotMaskSettings(const RobotMaskSettings& settings)
{
    if (auto error = validateRobotBodyModel(settings.body); !error.empty()) return error;
    if (!validDistance(settings.margin)) return "Robot mask margin must be non-negative and at most 0.5 m.";
    if (!validDistance(settings.maxMotionGrowth))
        return "Maximum mask motion growth must be non-negative and at most 0.5 m.";
    if (settings.maxPoseSkew < Duration::zero() || settings.maxPoseSkew > kMaxMaskPoseSkew)
        return "Maximum mask pose skew must be from 0 to 10000 ms.";
    if (settings.lostRobotHold < Duration::zero() || settings.lostRobotHold > kMaxLostRobotHold)
        return "Lost robot hold must be from 0 to 600000 ms.";
    return {};
}

RobotMaskCamera robotMaskCameraOf(const WorkspaceCalibrationProfile& profile)
{
    RobotMaskCamera camera;
    if (!profile.localization) return camera;
    camera.position = cameraWorldPosition(*profile.localization);
    if (!camera.position) return camera;
    for (const auto& mount : profile.localization->mounts)
        if (std::isfinite(mount.tagHeightMeters) && mount.tagHeightMeters >= 0.0)
            camera.mountHeights[mount.robotId] = mount.tagHeightMeters;
    return camera;
}

const char* robotMaskReasonName(RobotMaskReason reason) noexcept
{
    switch (reason) {
    case RobotMaskReason::MatchedFrame: return "measured in this frame";
    case RobotMaskReason::RecentPose: return "tag missed, recent pose";
    case RobotMaskReason::NoTrackedPose: return "no tracked pose";
    case RobotMaskReason::TrackingInvalidated: return "tracking invalidated";
    case RobotMaskReason::PoseFrameMismatch: return "pose from another world frame";
    case RobotMaskReason::SkewExceeded: return "pose too old for this frame";
    case RobotMaskReason::LostBeyondHold: return "lost beyond the hold";
    }
    return "unknown robot mask reason";
}

bool RobotMask::approximate() const noexcept
{
    return std::any_of(robots.begin(), robots.end(),
                       [](const RobotMaskEntry& entry) { return entry.masked() && entry.approximate; });
}

double discHullDistance(WorldPoint2D point, WorldPoint2D firstCentre, double firstRadius, WorldPoint2D secondCentre,
                        double secondRadius) noexcept
{
    const double dx = secondCentre.x.value - firstCentre.x.value;
    const double dy = secondCentre.y.value - firstCentre.y.value;
    const double length = std::hypot(dx, dy);
    const double toFirst = std::hypot(point.x.value - firstCentre.x.value, point.y.value - firstCentre.y.value);
    const double toSecond = std::hypot(point.x.value - secondCentre.x.value, point.y.value - secondCentre.y.value);
    // One disc contains the other: the hull is the larger disc.
    if (length + std::min(firstRadius, secondRadius) <= std::max(firstRadius, secondRadius))
        return firstRadius >= secondRadius ? toFirst - firstRadius : toSecond - secondRadius;
    // Uneven capsule in axis coordinates: `along` from the first centre towards the
    // second, `across` the unsigned distance from that axis.
    const double ux = dx / length, uy = dy / length;
    const double px = point.x.value - firstCentre.x.value, py = point.y.value - firstCentre.y.value;
    const double along = px * ux + py * uy;
    const double across = std::abs(px * uy - py * ux);
    const double sine = (firstRadius - secondRadius) / length; // Tangent-line slope.
    const double cosine = std::sqrt(std::max(0.0, 1.0 - sine * sine));
    const double k = -sine * across + cosine * along;
    if (k < 0.0) return toFirst - firstRadius;
    if (k > cosine * length) return toSecond - secondRadius;
    return cosine * across + sine * along - firstRadius;
}

RobotMask buildRobotMask(const OccupancyGridLayout& layout, const RobotMaskFrame& frame,
                         const std::map<RobotId, RobotState>& robots, const RobotMaskCamera& camera,
                         const RobotMaskSettings& settings)
{
    RobotMask mask;
    const auto mismatch = [&mask] {
        mask = {};
        mask.status = RobotMaskStatus::MatchedFrameMismatch;
        return mask;
    };

    // Matched robots: every measurement must come from exactly this frame.
    std::vector<const MetricPoseMeasurement*> matched;
    if (const auto& batch = frame.matchedBatch) {
        const auto& provenance = batch->provenance;
        if (provenance.frameSequence != frame.frameSequence || provenance.observedAt != frame.capturedAt
            || (!provenance.sourceId.empty() && provenance.sourceId != frame.sourceId)
            || (provenance.frameId && *provenance.frameId != frame.frameId))
            return mismatch();
        if (batch->status == MetricObservationStatus::Valid) {
            for (const auto& measurement : batch->measurements) {
                if (measurement.frameSequence != frame.frameSequence || measurement.capturedAt != frame.capturedAt
                    || measurement.worldFrameId != frame.frameId)
                    return mismatch();
                matched.push_back(&measurement);
            }
        }
    }

    mask.cells.assign(layout.cellCount(), 0);
    const double baseDilation = settings.margin.value + settings.body.localizationUncertainty.value;
    std::set<RobotId> measured;
    for (const auto* measurement : matched) {
        RobotMaskEntry entry;
        entry.robot = measurement->robotId;
        entry.reason = RobotMaskReason::MatchedFrame;
        entry.tracking = TrackingStatus::Fresh;
        entry.poseSkew = Duration::zero();
        measured.insert(measurement->robotId);
        if (finitePose(measurement->pose)) {
            const auto shape = silhouetteAt({measurement->pose.x, measurement->pose.y}, measurement->robotId,
                                            baseDilation, camera, settings.body);
            entry.approximate = shape.approximate;
            entry.cells = cover(layout, shape, mask.cells);
        }
        mask.robots.push_back(entry);
    }

    // Registered robots whose tag this frame missed.
    for (const auto& [id, state] : robots) {
        if (measured.contains(id)) continue;
        RobotMaskEntry entry;
        entry.robot = id;
        if (!state.pose || !state.poseUpdatedAt || !state.tracking || !finitePose(*state.pose)) {
            mask.robots.push_back(entry);
            continue;
        }
        const auto poseAt = *state.poseUpdatedAt;
        const auto info = evaluateTracking(state, std::max(frame.capturedAt, poseAt));
        entry.tracking = info.status;
        entry.poseSkew = absoluteDifference(frame.capturedAt, poseAt);
        const auto& provenance = state.tracking->provenance;
        if (state.tracking->invalidated) {
            entry.reason = RobotMaskReason::TrackingInvalidated;
        } else if (!provenance || !provenance->frameId || *provenance->frameId != frame.frameId) {
            entry.reason = RobotMaskReason::PoseFrameMismatch;
        } else if (info.status == TrackingStatus::Lost && info.age
                   && *info.age - state.tracking->thresholds.lostAfter >= settings.lostRobotHold) {
            entry.reason = RobotMaskReason::LostBeyondHold;
        } else if (*entry.poseSkew > settings.maxPoseSkew) {
            entry.reason = RobotMaskReason::SkewExceeded;
        } else {
            entry.reason = RobotMaskReason::RecentPose;
            entry.motionGrowth = motionAllowance(settings.body, seconds(*entry.poseSkew), settings.maxMotionGrowth);
            const auto shape = silhouetteAt({state.pose->x, state.pose->y}, id,
                                            baseDilation + entry.motionGrowth.value, camera, settings.body);
            entry.approximate = shape.approximate;
            entry.cells = cover(layout, shape, mask.cells);
        }
        mask.robots.push_back(entry);
    }
    mask.maskedCells = static_cast<std::size_t>(std::count(mask.cells.begin(), mask.cells.end(), std::uint8_t{1}));
    return mask;
}

bool applyRobotMask(ObstacleObservation& observation, const RobotMask& mask)
{
    if (!mask.applied() || mask.cells.size() != observation.cells.size()) return false;
    for (std::size_t cell = 0; cell < observation.cells.size(); ++cell) {
        auto& kind = observation.cells[cell];
        if (mask.cells[cell] == 0 || kind == CellEvidenceKind::Unobservable || kind == CellEvidenceKind::Masked) continue;
        switch (kind) {
        case CellEvidenceKind::Free: --observation.counts.free; break;
        case CellEvidenceKind::Hit: --observation.counts.hit; break;
        case CellEvidenceKind::Ambiguous: --observation.counts.ambiguous; break;
        case CellEvidenceKind::Unobservable:
        case CellEvidenceKind::Masked: break;
        }
        kind = CellEvidenceKind::Masked;
        ++observation.counts.masked;
    }
    return true;
}

} // namespace micro_robot
