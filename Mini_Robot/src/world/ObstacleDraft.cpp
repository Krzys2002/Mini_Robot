#include "world/ObstacleDraft.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {

// Closed point-in-polygon test: boundary points count as inside.
[[nodiscard]] bool containsClosed(const std::vector<WorldPoint2D>& polygon, WorldPoint2D point)
{
    const double px = point.x.value, py = point.y.value;
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const double xi = polygon[i].x.value, yi = polygon[i].y.value;
        const double xj = polygon[j].x.value, yj = polygon[j].y.value;
        // On the edge (collinear and within the segment's box).
        const double cross = (xj - xi) * (py - yi) - (yj - yi) * (px - xi);
        if (cross == 0 && px >= std::min(xi, xj) && px <= std::max(xi, xj)
            && py >= std::min(yi, yj) && py <= std::max(yi, yj))
            return true;
        if ((yi > py) != (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi) + xi) inside = !inside;
    }
    return inside;
}

} // namespace

std::vector<WorldPoint2D> rectangleFromCorners(WorldPoint2D a, WorldPoint2D b)
{
    const double x0 = std::min(a.x.value, b.x.value), x1 = std::max(a.x.value, b.x.value);
    const double y0 = std::min(a.y.value, b.y.value), y1 = std::max(a.y.value, b.y.value);
    return {{Meters{x0}, Meters{y0}}, {Meters{x1}, Meters{y0}}, {Meters{x1}, Meters{y1}}, {Meters{x0}, Meters{y1}}};
}

ObstacleDraft::ObstacleDraft(std::string frameId, WorkspaceBounds bounds)
    : ObstacleDraft(ObstacleMap{std::move(frameId), bounds, 1, {}})
{
}

ObstacleDraft::ObstacleDraft(ObstacleMap map) : map_(std::move(map))
{
    if (auto error = validateObstacleMap(map_); !error.empty()) throw std::invalid_argument(error);
}

void ObstacleDraft::setTool(ObstacleTool tool, bool replaceSelected)
{
    tool_ = tool;
    pending_.clear();
    geometryError_.reset();
    const bool drawing = tool == ObstacleTool::Rectangle || tool == ObstacleTool::Polygon;
    replacing_ = drawing && replaceSelected ? selected_ : std::nullopt;
}

ObstacleClickResult ObstacleDraft::click(WorldPoint2D point)
{
    geometryError_.reset();
    if (tool_ == ObstacleTool::None) return ObstacleClickResult::Ignored;
    if (!map_.bounds.contains(point)) return ObstacleClickResult::OutOfBounds;
    switch (tool_) {
    case ObstacleTool::Select: {
        selected_ = obstacleAt(point);
        return selected_ ? ObstacleClickResult::Selected : ObstacleClickResult::Deselected;
    }
    case ObstacleTool::Rectangle:
        if (pending_.empty()) {
            pending_.push_back(point);
            return ObstacleClickResult::PointAdded;
        }
        return commit(rectangleFromCorners(pending_.front(), point));
    case ObstacleTool::Polygon:
        if (pending_.size() >= kMaxObstacleVertices) return ObstacleClickResult::TooManyVertices;
        pending_.push_back(point);
        return ObstacleClickResult::PointAdded;
    case ObstacleTool::None: break;
    }
    return ObstacleClickResult::Ignored;
}

ObstacleClickResult ObstacleDraft::finishPolygon()
{
    geometryError_.reset();
    if (tool_ != ObstacleTool::Polygon) return ObstacleClickResult::Ignored;
    return commit(pending_);
}

ObstacleClickResult ObstacleDraft::commit(std::vector<WorldPoint2D> vertices)
{
    const bool replace = replacing_ && map_.obstacles.contains(*replacing_);
    if (!replace) {
        if (map_.obstacles.size() >= kMaxObstacles) return ObstacleClickResult::CapacityExceeded;
        if (map_.nextObstacleId == std::numeric_limits<std::uint64_t>::max())
            return ObstacleClickResult::CapacityExceeded;
    }
    auto validation = ObstaclePolygon::validate(std::move(vertices), map_.bounds);
    if (!validation) {
        // Keep the pending points so the operator can undo or finish differently.
        geometryError_ = validation.error;
        return ObstacleClickResult::InvalidShape;
    }
    pending_.clear();
    ++mapRevision_;
    if (replace) {
        map_.obstacles.at(*replacing_).polygon = std::move(*validation.polygon);
        selected_ = replacing_;
        replacing_.reset();
        // One redraw per request; further shapes add new obstacles.
        return ObstacleClickResult::ObstacleChanged;
    }
    const ObstacleId id{map_.nextObstacleId++};
    map_.obstacles.emplace(id, Obstacle{id, std::move(*validation.polygon)});
    selected_ = id;
    return ObstacleClickResult::ObstacleAdded;
}

bool ObstacleDraft::undoPoint() noexcept
{
    if (pending_.empty()) return false;
    pending_.pop_back();
    geometryError_.reset();
    return true;
}

void ObstacleDraft::cancelShape() noexcept
{
    pending_.clear();
    replacing_.reset();
    geometryError_.reset();
}

bool ObstacleDraft::removeSelected()
{
    if (!selected_ || map_.obstacles.erase(*selected_) == 0) return false;
    if (replacing_ == selected_) cancelShape();
    selected_.reset();
    ++mapRevision_;
    return true;
}

std::optional<ObstacleId> ObstacleDraft::obstacleAt(WorldPoint2D point) const
{
    if (!std::isfinite(point.x.value) || !std::isfinite(point.y.value)) return std::nullopt;
    for (auto it = map_.obstacles.rbegin(); it != map_.obstacles.rend(); ++it) {
        if (containsClosed(it->second.polygon.vertices(), point)) return it->first;
    }
    return std::nullopt;
}

} // namespace micro_robot
