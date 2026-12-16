#pragma once

#include "world/Obstacle.hpp"
#include "world/OccupancyGrid.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace micro_robot {

// How a contour was obtained. Exact traces the cell outline; the fallbacks only
// grow the shape, so every one still encloses all cells of its component.
enum class ContourShape : std::uint8_t {
    Exact,       // Outer outline of the cells, collinear runs merged.
    ConvexHull,  // The exact outline exceeded kMaxObstacleVertices or failed validation.
    BoundingBox, // The hull did too.
};

// One 4-connected component of set cells summarized as a world polygon.
struct CellContour {
    // Simple counterclockwise polygon inside the workspace bounds. It encloses
    // every cell of the component (each cell clipped to the bounds) and fills any
    // holes, so it is conservative for drawing, logging and records. Collision
    // checks keep using the exact cells.
    ObstaclePolygon polygon;
    ContourShape shape{ContourShape::Exact};
    CellId firstCell{0};           // Lowest CellId of the component, for stable ordering.
    std::uint32_t cellCount{};
    WorldPoint2D boxMin, boxMax;   // Axis-aligned hitbox of the clipped cells.
};

struct CellContourSet {
    std::vector<CellContour> contours; // Ordered by firstCell.
    // Components no valid polygon could describe (only a sliver of a partial
    // boundary cell below the minimum obstacle area can end up here).
    std::size_t unrepresentable{};
};

// Derives one contour per 4-connected component of non-zero cells in `cells`
// (#94 94d). Pure, deterministic and Qt-free; meant for confirmed-cell layers
// owned by the temporal filter (#95), never for the camera worker.
// nullopt when the layer belongs to another layout.
[[nodiscard]] std::optional<CellContourSet> deriveCellContours(const OccupancyGridLayout& layout,
                                                               const CellLayer<std::uint8_t>& cells);

} // namespace micro_robot
