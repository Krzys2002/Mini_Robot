#pragma once

#include "world/Workspace.hpp"

#ifndef Q_MOC_RUN
// Qt 6.4 moc cannot parse GCC 13's C++20 comparison headers.
#include <compare>
#endif
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace micro_robot {

// Stable obstacle identity inside one WorldModel. IDs are allocated by the model,
// never reused after removal and kept across geometry changes. Zero is never
// allocated; represent a missing identity with std::optional<ObstacleId>.
class ObstacleId final {
public:
    explicit constexpr ObstacleId(std::uint64_t value) noexcept : value_(value) {}

    [[nodiscard]] constexpr std::uint64_t value() const noexcept { return value_; }

    constexpr auto operator<=>(const ObstacleId&) const noexcept = default;

private:
    std::uint64_t value_;
};

// Resource bounds for operator-authored and future persisted obstacle maps.
inline constexpr std::size_t kMinObstacleVertices = 3;
inline constexpr std::size_t kMaxObstacleVertices = 256;
inline constexpr std::size_t kMaxObstacles = 256;
// Smaller polygons are treated as degenerate (1 mm² in world square metres).
inline constexpr double kMinObstacleAreaSquareMeters = 1e-6;

enum class ObstacleGeometryError {
    TooFewVertices,
    TooManyVertices,
    NonFiniteVertex,
    OutOfBounds,
    DuplicateVertex,
    SelfIntersecting,
    Degenerate,
};

// Finite simple polygon in world-frame metres, stored counterclockwise (positive
// signed area, +X right, +Y up) without a repeated closing vertex. Instances only
// exist through validate(); they hold no frame identity, Qt or camera data.
class ObstaclePolygon final {
public:
    struct Validation;

    // Validates without clamping or reordering beyond winding normalization:
    // clockwise input is reversed, counterclockwise input is kept as supplied.
    // Every vertex must lie inside the closed workspace bounds; since the bounds
    // are a rectangle, the whole polygon then lies inside the workspace.
    [[nodiscard]] static Validation validate(std::vector<WorldPoint2D> vertices,
                                             const WorkspaceBounds& bounds);

    [[nodiscard]] const std::vector<WorldPoint2D>& vertices() const noexcept { return vertices_; }
    // Strictly positive after validation.
    [[nodiscard]] double areaSquareMeters() const noexcept { return area_; }
    [[nodiscard]] bool operator==(const ObstaclePolygon& other) const noexcept;

private:
    ObstaclePolygon(std::vector<WorldPoint2D> vertices, double area)
        : vertices_(std::move(vertices)), area_(area) {}

    std::vector<WorldPoint2D> vertices_;
    double area_{};
};

// Either a valid polygon or the first rule it failed, checked in enum order.
// Edges that touch or overlap anywhere other than at their shared vertex, and
// collinear spikes that fold back along an edge, are SelfIntersecting.
struct ObstaclePolygon::Validation {
    std::optional<ObstaclePolygon> polygon;
    std::optional<ObstacleGeometryError> error;

    [[nodiscard]] explicit operator bool() const noexcept { return polygon.has_value(); }
};

struct Obstacle {
    ObstacleId id;
    ObstaclePolygon polygon;
};

} // namespace micro_robot

template <>
struct std::hash<micro_robot::ObstacleId> {
    [[nodiscard]] std::size_t operator()(micro_robot::ObstacleId id) const noexcept
    {
        return std::hash<std::uint64_t>{}(id.value());
    }
};
