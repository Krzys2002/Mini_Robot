#include "world/Obstacle.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace micro_robot {
namespace {

struct Vec {
    double x, y;
};

[[nodiscard]] Vec toVec(WorldPoint2D p) noexcept { return {p.x.value, p.y.value}; }
[[nodiscard]] Vec sub(Vec a, Vec b) noexcept { return {a.x - b.x, a.y - b.y}; }
[[nodiscard]] double cross(Vec a, Vec b) noexcept { return a.x * b.y - a.y * b.x; }
[[nodiscard]] double dot(Vec a, Vec b) noexcept { return a.x * b.x + a.y * b.y; }
[[nodiscard]] bool samePoint(Vec a, Vec b) noexcept { return a.x == b.x && a.y == b.y; }

// Sign of the turn p -> q -> r: +1 counterclockwise, -1 clockwise, 0 collinear.
[[nodiscard]] int orientation(Vec p, Vec q, Vec r) noexcept
{
    const double value = cross(sub(q, p), sub(r, p));
    return (value > 0) - (value < 0);
}

// For collinear p, q, r: whether r lies on the closed segment pq.
[[nodiscard]] bool onSegment(Vec p, Vec q, Vec r) noexcept
{
    return std::min(p.x, q.x) <= r.x && r.x <= std::max(p.x, q.x)
        && std::min(p.y, q.y) <= r.y && r.y <= std::max(p.y, q.y);
}

// Closed-segment contact, including touching endpoints and collinear overlap.
[[nodiscard]] bool segmentsTouch(Vec a, Vec b, Vec c, Vec d) noexcept
{
    const int o1 = orientation(a, b, c);
    const int o2 = orientation(a, b, d);
    const int o3 = orientation(c, d, a);
    const int o4 = orientation(c, d, b);
    if (o1 != o2 && o3 != o4) return true;
    return (o1 == 0 && onSegment(a, b, c)) || (o2 == 0 && onSegment(a, b, d))
        || (o3 == 0 && onSegment(c, d, a)) || (o4 == 0 && onSegment(c, d, b));
}

[[nodiscard]] bool isSimple(const std::vector<Vec>& v) noexcept
{
    const std::size_t n = v.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec a = v[i];
        const Vec b = v[(i + 1) % n];
        const Vec c = v[(i + 2) % n];
        // Adjacent edges share b; they may not fold back over each other.
        const Vec ba = sub(a, b);
        const Vec bc = sub(c, b);
        if (cross(ba, bc) == 0 && dot(ba, bc) > 0) return false;
        // Non-adjacent edges may not touch at all.
        for (std::size_t j = i + 2; j < n; ++j) {
            if (i == 0 && j == n - 1) continue; // Adjacent through the closing vertex.
            if (segmentsTouch(a, b, v[j], v[(j + 1) % n])) return false;
        }
    }
    return true;
}

[[nodiscard]] double signedArea(const std::vector<Vec>& v) noexcept
{
    double twiceArea = 0;
    for (std::size_t i = 0; i < v.size(); ++i) twiceArea += cross(v[i], v[(i + 1) % v.size()]);
    return twiceArea / 2;
}

[[nodiscard]] ObstaclePolygon::Validation reject(ObstacleGeometryError error)
{
    return {std::nullopt, error};
}

} // namespace

ObstaclePolygon::Validation ObstaclePolygon::validate(std::vector<WorldPoint2D> vertices,
                                                      const WorkspaceBounds& bounds)
{
    if (vertices.size() < kMinObstacleVertices) return reject(ObstacleGeometryError::TooFewVertices);
    if (vertices.size() > kMaxObstacleVertices) return reject(ObstacleGeometryError::TooManyVertices);
    std::vector<Vec> points;
    points.reserve(vertices.size());
    for (const auto& vertex : vertices) {
        if (!std::isfinite(vertex.x.value) || !std::isfinite(vertex.y.value))
            return reject(ObstacleGeometryError::NonFiniteVertex);
        points.push_back(toVec(vertex));
    }
    if (!std::all_of(vertices.begin(), vertices.end(),
                     [&bounds](WorldPoint2D vertex) { return bounds.contains(vertex); }))
        return reject(ObstacleGeometryError::OutOfBounds);
    for (std::size_t i = 0; i < points.size(); ++i) {
        for (std::size_t j = i + 1; j < points.size(); ++j) {
            if (samePoint(points[i], points[j])) return reject(ObstacleGeometryError::DuplicateVertex);
        }
    }
    if (!isSimple(points)) return reject(ObstacleGeometryError::SelfIntersecting);
    double area = signedArea(points);
    if (!std::isfinite(area) || std::abs(area) < kMinObstacleAreaSquareMeters)
        return reject(ObstacleGeometryError::Degenerate);
    if (area < 0) {
        std::reverse(vertices.begin(), vertices.end());
        area = -area;
    }
    return {ObstaclePolygon{std::move(vertices), area}, std::nullopt};
}

bool ObstaclePolygon::operator==(const ObstaclePolygon& other) const noexcept
{
    return area_ == other.area_
        && std::equal(vertices_.begin(), vertices_.end(), other.vertices_.begin(), other.vertices_.end(),
                      [](WorldPoint2D a, WorldPoint2D b) {
                          return a.x.value == b.x.value && a.y.value == b.y.value;
                      });
}

} // namespace micro_robot
