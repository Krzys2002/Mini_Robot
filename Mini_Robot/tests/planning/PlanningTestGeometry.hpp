#pragma once

#include "planning/ClearanceField.hpp"
#include "world/OccupancyMap.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

// Independent reference geometry for the clearance tests: exact point-to-polygon
// and point-to-edge distances computed directly from the obstacle polygons, never
// from the grid under test.
namespace micro_robot::planning_test {

inline WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

inline OccupancyGridLayout layoutFor(const WorkspaceBounds& bounds, double cellSize)
{
    auto result = OccupancyGridLayout::create(bounds, GridSpec{Meters{cellSize}, GridConnectivity::Eight});
    if (!result) throw std::logic_error("test layout rejected");
    return *result.layout;
}

inline ObstaclePolygon polygon(std::vector<WorldPoint2D> vertices, const WorkspaceBounds& bounds)
{
    auto result = ObstaclePolygon::validate(std::move(vertices), bounds);
    if (!result) throw std::logic_error("test polygon rejected");
    return *result.polygon;
}

inline ObstaclePolygon rectangle(double x0, double y0, double x1, double y1, const WorkspaceBounds& bounds)
{
    return polygon({pt(x0, y0), pt(x1, y0), pt(x1, y1), pt(x0, y1)}, bounds);
}

inline double segmentDistance(WorldPoint2D p, WorldPoint2D a, WorldPoint2D b)
{
    const double dx = b.x.value - a.x.value;
    const double dy = b.y.value - a.y.value;
    const double lengthSquared = dx * dx + dy * dy;
    double t = 0.0;
    if (lengthSquared > 0.0) {
        t = std::clamp(((p.x.value - a.x.value) * dx + (p.y.value - a.y.value) * dy) / lengthSquared, 0.0, 1.0);
    }
    return std::hypot(p.x.value - (a.x.value + t * dx), p.y.value - (a.y.value + t * dy));
}

inline bool inside(WorldPoint2D p, const ObstaclePolygon& shape)
{
    const auto& v = shape.vertices();
    bool in = false;
    for (std::size_t i = 0, j = v.size() - 1; i < v.size(); j = i++) {
        if ((v[i].y.value > p.y.value) != (v[j].y.value > p.y.value)) {
            const double x = v[j].x.value + (p.y.value - v[j].y.value) * (v[i].x.value - v[j].x.value)
                / (v[i].y.value - v[j].y.value);
            if (p.x.value < x) in = !in;
        }
    }
    return in;
}

// Distance from p to the closed polygon (zero inside or on it).
inline double polygonDistance(WorldPoint2D p, const ObstaclePolygon& shape)
{
    if (inside(p, shape)) return 0.0;
    const auto& v = shape.vertices();
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < v.size(); ++i) best = std::min(best, segmentDistance(p, v[i], v[(i + 1) % v.size()]));
    return best;
}

// Signed distance from p to the nearest of the four workspace edges.
inline double edgeDistance(WorldPoint2D p, const WorkspaceBounds& bounds)
{
    const WorldPoint2D low = bounds.minimum();
    const WorldPoint2D high = bounds.maximum();
    return std::min({p.x.value - low.x.value, high.x.value - p.x.value, p.y.value - low.y.value,
                     high.y.value - p.y.value});
}

// True clearance of p: distance to every obstacle and every table edge.
inline double trueClearance(WorldPoint2D p, const std::vector<ObstaclePolygon>& shapes,
                            const WorkspaceBounds& bounds)
{
    double best = edgeDistance(p, bounds);
    for (const ObstaclePolygon& shape : shapes) best = std::min(best, polygonDistance(p, shape));
    return best;
}

inline OccupancyMap rasterFor(const WorkspaceBounds& bounds, double cellSize,
                              const std::vector<ObstaclePolygon>& shapes)
{
    std::map<ObstacleId, Obstacle> obstacles;
    std::uint64_t id = 1;
    for (const ObstaclePolygon& shape : shapes) {
        obstacles.emplace(ObstacleId{id}, Obstacle{ObstacleId{id}, shape});
        ++id;
    }
    auto built = OccupancyMap::build(ObstacleFrame{"test", bounds}, obstacles, 1,
                                     GridSpec{Meters{cellSize}, GridConnectivity::Eight});
    if (!built) throw std::logic_error("test map rejected");
    return *built.map;
}

// Field with exact obstacle geometry: the polygons themselves and no blocking
// cells. The Boundary cells past the maximum edges need no blocking, since the
// edge term already measures every box to the table edges exactly.
inline ClearanceField fieldFor(const WorkspaceBounds& bounds, double cellSize,
                               const std::vector<ObstaclePolygon>& shapes)
{
    const OccupancyGridLayout layout = layoutFor(bounds, cellSize);
    auto field = ClearanceField::build(layout, CellLayer<std::uint8_t>{layout, 0}, shapes);
    if (!field) throw std::logic_error("test field rejected");
    return *field;
}

// Field from the raster alone: every non-Free cell is a solid box.
inline ClearanceField solidFieldFor(const WorkspaceBounds& bounds, double cellSize,
                                    const std::vector<ObstaclePolygon>& shapes)
{
    const OccupancyMap map = rasterFor(bounds, cellSize, shapes);
    CellLayer<std::uint8_t> blocked{map.layout(), 0};
    for (std::uint32_t value = 0; value < map.layout().cellCount(); ++value) {
        blocked.at(CellId{value}) = map.classes().at(CellId{value}) != CellClass::Free ? 1 : 0;
    }
    auto field = ClearanceField::build(map.layout(), blocked);
    if (!field) throw std::logic_error("test field rejected");
    return *field;
}

// Random simple star-shaped polygon around centre, kept inside bounds.
inline ObstaclePolygon randomStar(std::mt19937& rng, WorldPoint2D centre, double maxRadius,
                                  const WorkspaceBounds& bounds)
{
    std::uniform_int_distribution<int> count(3, 9);
    std::uniform_real_distribution<double> radius(0.2 * maxRadius, maxRadius);
    const int n = count(rng);
    std::vector<WorldPoint2D> vertices;
    for (int i = 0; i < n; ++i) {
        const double angle = 2.0 * std::numbers::pi * i / n;
        const double r = radius(rng);
        vertices.push_back(pt(centre.x.value + r * std::cos(angle), centre.y.value + r * std::sin(angle)));
    }
    return polygon(std::move(vertices), bounds);
}

inline WorldPoint2D randomPoint(std::mt19937& rng, const WorkspaceBounds& bounds)
{
    std::uniform_real_distribution<double> x(bounds.minimum().x.value, bounds.maximum().x.value);
    std::uniform_real_distribution<double> y(bounds.minimum().y.value, bounds.maximum().y.value);
    return pt(x(rng), y(rng));
}

} // namespace micro_robot::planning_test
