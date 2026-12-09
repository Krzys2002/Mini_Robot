#include "planning/MetricPath.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace micro_robot {

bool MetricPath::append(WorldPoint2D point, const WorkspaceBounds& bounds)
{
    if (!bounds.contains(point)) return false;
    points_.push_back(point);
    return true;
}

void MetricPath::appendSmoothedStroke(std::span<const WorldPoint2D> samples, const WorkspaceBounds& bounds)
{
    constexpr double WaypointSpacingMeters = 0.02;
    constexpr double SmoothingWeight = 0.5;
    const auto distance = [](WorldPoint2D a, WorldPoint2D b) {
        return std::hypot(a.x.value - b.x.value, a.y.value - b.y.value);
    };
    if (points_.empty() || samples.size() < 2 || distance(points_.back(), samples.front()) != 0
        || !std::ranges::all_of(samples, [&bounds](auto point) { return bounds.contains(point); }))
        return;

    for (std::size_t i = 1; i < samples.size() - 1; ++i) {
        const auto smooth = [weight = SmoothingWeight](double before, double middle, double after) {
            return std::lerp(middle, std::midpoint(before, after), weight);
        };
        const WorldPoint2D point{
            Meters{smooth(samples[i - 1].x.value, samples[i].x.value, samples[i + 1].x.value)},
            Meters{smooth(samples[i - 1].y.value, samples[i].y.value, samples[i + 1].y.value)}};
        if (distance(points_.back(), point) >= WaypointSpacingMeters
            && distance(point, samples.back()) >= WaypointSpacingMeters)
            (void)append(point, bounds);
    }
    if (distance(points_.back(), samples.back()) > 0) (void)append(samples.back(), bounds);
}

bool MetricPath::undo() noexcept
{
    if (points_.empty()) return false;
    points_.pop_back();
    return true;
}

} // namespace micro_robot
