#include "planning/CollisionChecker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace micro_robot {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kHalf = 0.5;

[[nodiscard]] bool finite(WorldPoint2D point) noexcept
{
    return std::isfinite(point.x.value) && std::isfinite(point.y.value);
}

[[nodiscard]] double distance(WorldPoint2D a, WorldPoint2D b) noexcept
{
    return std::hypot(a.x.value - b.x.value, a.y.value - b.y.value);
}

// Exact Euclidean distance from p to the closed segment [a, b].
[[nodiscard]] double distanceToSegment(WorldPoint2D p, WorldPoint2D a, WorldPoint2D b) noexcept
{
    const double dx = b.x.value - a.x.value;
    const double dy = b.y.value - a.y.value;
    const double lengthSquared = dx * dx + dy * dy;
    if (lengthSquared == 0.0) return distance(p, a);
    const double t = std::clamp(((p.x.value - a.x.value) * dx + (p.y.value - a.y.value) * dy) / lengthSquared,
                                0.0, 1.0);
    return distance(p, WorldPoint2D{Meters{a.x.value + t * dx}, Meters{a.y.value + t * dy}});
}

[[nodiscard]] CollisionCheck verdict(double minExcess)
{
    return {minExcess >= 0.0 ? CollisionStatus::Clear : CollisionStatus::Blocked, Meters{minExcess}};
}

} // namespace

CollisionChecker::Build CollisionChecker::create(std::shared_ptr<const ClearanceField> field,
                                                 const RobotFootprint& footprint, std::vector<KeepOutDisc> discs)
{
    if (!field) return {std::nullopt, CollisionCheckerError::MissingField};
    if (validateRobotFootprint(footprint)) return {std::nullopt, CollisionCheckerError::InvalidFootprint};
    for (const KeepOutDisc& disc : discs) {
        if (!finite(disc.centre) || !std::isfinite(disc.radius.value) || disc.radius.value < 0.0) {
            return {std::nullopt, CollisionCheckerError::InvalidKeepOutDisc};
        }
    }
    if (discs.size() > kMaxKeepOutDiscs) return {std::nullopt, CollisionCheckerError::TooManyKeepOutDiscs};
    return {CollisionChecker{std::move(field), footprint, std::move(discs)}, std::nullopt};
}

double CollisionChecker::discExcess(WorldPoint2D point) const noexcept
{
    double excess = kInfinity;
    for (const KeepOutDisc& disc : discs_) {
        excess = std::min(excess, distance(point, disc.centre) - (footprint_.required().value + disc.radius.value));
    }
    return excess;
}

CollisionCheck CollisionChecker::point(WorldPoint2D point) const
{
    if (!finite(point)) return {CollisionStatus::InvalidInput, std::nullopt};
    const auto clearance = field_->clearanceAt(point);
    if (!clearance) return {CollisionStatus::OutOfBounds, std::nullopt};
    return verdict(std::min(clearance->value - footprint_.required().value, discExcess(point)));
}

CollisionCheck CollisionChecker::segment(WorldPoint2D a, WorldPoint2D b) const
{
    if (!finite(a) || !finite(b)) return {CollisionStatus::InvalidInput, std::nullopt};
    std::vector<CellId> cells;
    if (!field_->layout().coverSegment(a, b, cells)) return {CollisionStatus::OutOfBounds, std::nullopt};
    const double required = footprint_.required().value;
    double excess = kInfinity;
    for (const CellId cell : cells) excess = std::min(excess, field_->cellClearance(cell)->value - required);
    for (const KeepOutDisc& disc : discs_) {
        excess = std::min(excess, distanceToSegment(disc.centre, a, b) - (required + disc.radius.value));
    }
    return verdict(excess);
}

WorldPoint2D CollisionChecker::arcPoint(const Pose2D& start, double curvature, double s) noexcept
{
    // Chord form: the chord to the point after s has length s * sinc(turn / 2) and
    // points along the mean heading, which stays exact as curvature tends to zero.
    const double halfTurn = kHalf * curvature * s;
    const double chordScale = halfTurn == 0.0 ? 1.0 : std::sin(halfTurn) / halfTurn;
    const double heading = start.heading.value + halfTurn;
    return {Meters{start.x.value + s * chordScale * std::cos(heading)},
            Meters{start.y.value + s * chordScale * std::sin(heading)}};
}

CollisionCheck CollisionChecker::arc(const Pose2D& start, double curvature, Meters length) const
{
    if (!std::isfinite(start.x.value) || !std::isfinite(start.y.value) || !std::isfinite(start.heading.value)
        || !std::isfinite(curvature) || !std::isfinite(length.value)) {
        return {CollisionStatus::InvalidInput, std::nullopt};
    }
    const double pathLength = std::abs(length.value);
    const double maxSpacing = kArcSampleSpacingCells * field_->layout().cellSize().value;
    const double intervalsNeeded = std::ceil(pathLength / maxSpacing);
    if (intervalsNeeded + 1 > static_cast<double>(kMaxArcSamples)) {
        return {CollisionStatus::SampleLimitExceeded, std::nullopt};
    }
    // At least one interval, so a zero-length arc is its single start sample.
    const auto intervals = static_cast<std::size_t>(std::max(1.0, intervalsNeeded));
    const double halfSpacing = kHalf * pathLength / static_cast<double>(intervals);
    const double required = footprint_.required().value;
    double excess = kInfinity;
    for (std::size_t k = 0; k <= intervals; ++k) {
        const double s = length.value * static_cast<double>(k) / static_cast<double>(intervals);
        const WorldPoint2D sample = arcPoint(start, curvature, s);
        const auto clearance = field_->clearanceAt(sample);
        if (!clearance) return {CollisionStatus::OutOfBounds, std::nullopt};
        excess = std::min({excess, clearance->value - required - halfSpacing, discExcess(sample) - halfSpacing});
    }
    return verdict(excess);
}

} // namespace micro_robot
