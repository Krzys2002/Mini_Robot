#pragma once

#include "world/OccupancyGrid.hpp"

#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace micro_robot {

// Upper bounds that reject absurd footprint configuration before any geometry runs.
inline constexpr double kMaxRobotRadiusMeters = 0.5;
inline constexpr double kMaxSafetyMarginMeters = 0.5;

// Circular robot approximation for point planning in configuration space: the
// disc of radius `radius` around the robot centre must contain the whole chassis,
// and `safetyMargin` is extra clearance demanded between that disc and anything
// blocking. A robot centre is admissible when its clearance is at least
// required() = radius + safetyMargin. Metres.
struct RobotFootprint {
    Meters radius{};
    Meters safetyMargin{};

    [[nodiscard]] Meters required() const noexcept { return Meters{radius.value + safetyMargin.value}; }
};

enum class RobotFootprintError {
    InvalidRadius,       // Non-finite, not positive or above kMaxRobotRadiusMeters.
    InvalidSafetyMargin, // Non-finite, negative or above kMaxSafetyMarginMeters.
};

// First rule the footprint fails, checked in enum order; nullopt when valid.
[[nodiscard]] std::optional<RobotFootprintError> validateRobotFootprint(const RobotFootprint& footprint) noexcept;

// Squared cell distance reported when no cell is blocked.
inline constexpr std::uint64_t kNoBlockedCell = std::numeric_limits<std::uint64_t>::max();
// Absolute and relative amounts every clearance is lowered by before it is stored,
// covering double rounding of world coordinates and square roots (1 pm, 4 ulp).
inline constexpr double kClearanceGuardMeters = 1e-12;
inline constexpr double kClearanceGuardRelative = 4 * std::numeric_limits<double>::epsilon();

// Exact squared Euclidean distance transform on cell indices: for every cell, the
// squared column/row offset (dc^2 + dr^2) to the nearest cell whose `blocked`
// value is non-zero, or kNoBlockedCell when none is. Separable
// Felzenszwalb-Huttenlocher lower envelope in exact integer arithmetic, O(cells).
// Throws std::invalid_argument when `blocked` belongs to another layout.
[[nodiscard]] CellLayer<std::uint64_t> squaredCellDistances(const OccupancyGridLayout& layout,
                                                            const CellLayer<std::uint8_t>& blocked);

// A cell touched by more than this many polygon edges is measured through a
// kCrowdedSubCells x kCrowdedSubCells grid of sub-boxes instead of edge by edge,
// which bounds the build cost when many edges cross the same cells. Such a cell
// understates distances by at most a sub-box diagonal (0.24 cellSize).
inline constexpr std::uint32_t kMaxExactEdgesPerCell = 16;
inline constexpr std::uint32_t kCrowdedSubCells = 6;

// Conservative per-cell clearance for one layout and one obstacle set.
//
// field(c) is the exact distance from the closed box of cell c to the nearest
// obstacle point or workspace edge, computed in double, lowered by the guards
// above and rounded down to float, so it never exceeds the exact value. The
// obstacles are the given polygons, taken exactly, and the given blocking cells,
// each taken as its whole closed box (cells with no finer geometry, such as
// detector evidence). The edge term is the distance from the box to the nearest
// of the four workspace edges, so it applies on every side even when the bounds
// are a whole number of cells (no boundary cells). Because field(c) already
// minimises over the cell, every point p that cellAt maps to c satisfies
//
//     g(c) = field(c) - quantisationMargin() <= true clearance of p
//
// to every obstacle and table edge, where the margin only covers the
// sub-tolerance remainder a last column or row absorbs. Cells that are blocked or
// overlap a polygon (the OccupancyGridLayout::coverPolygon rule) store 0. Every
// safety comparison uses g. Immutable and safe to read concurrently once built;
// Qt-free.
//
// Where kMaxExactEdgesPerCell is exceeded, field(c) may be up to crowdedSlack()
// below the exact distance; it never exceeds it.
class ClearanceField final {
public:
    // nullopt when `blocked` belongs to another layout (key mismatch) or a polygon
    // vertex lies outside the layout's bounds. Without polygons, every blocking
    // cell is a solid box: a raster cover passed that way is still conservative,
    // but inflation is then only tight to the raster, not to the polygons it came
    // from, so pass polygons whenever their geometry is known.
    [[nodiscard]] static std::optional<ClearanceField> build(const OccupancyGridLayout& layout,
                                                             const CellLayer<std::uint8_t>& blocked,
                                                             const std::vector<ObstaclePolygon>& polygons = {});

    [[nodiscard]] const OccupancyGridLayout& layout() const noexcept { return layout_; }
    // field(c) in metres, finite, >= 0 and never above the exact value.
    [[nodiscard]] const CellLayer<float>& field() const noexcept { return field_; }
    // The most a cell value can overstate the clearance of a point that cellAt
    // maps to that cell: twice the sub-tolerance remainder a last column or row
    // may absorb (kGridToleranceCells times the larger extent, about 2 nm on a
    // 1 m table), rounded up. The cell itself needs no margin, since field(c) is
    // the minimum over its box.
    [[nodiscard]] Meters quantisationMargin() const noexcept;

    // g(c) for a cell, nullopt for an unknown CellId.
    [[nodiscard]] std::optional<Meters> cellClearance(CellId cell) const noexcept;
    // g(p) for the cell containing p: a lower bound on the distance from p to every
    // obstacle point and every table edge (zero or negative in or next to an
    // obstacle). nullopt for a point outside the bounds or with a non-finite
    // coordinate.
    [[nodiscard]] std::optional<Meters> clearanceAt(WorldPoint2D point) const noexcept;

    // Binary configuration-space grid for one footprint: 1 where
    // g(c) < footprint.required(), i.e. where some point of the cell may be closer
    // than required() to an obstacle or table edge, 0 elsewhere. Every cell whose
    // centre is closer than required() is inflated, and no cell whose centre is
    // farther than required() + inflationOverreach() is (up to the stored-value
    // guards), measured to the obstacle geometry the field was built from.
    [[nodiscard]] CellLayer<std::uint8_t> inflate(const RobotFootprint& footprint) const;
    // R + crowdedSlack() + quantisationMargin(), where R is the cell
    // circumradius: the most inflation can extend beyond required(), measured
    // from cell centres. Below one cell: 0.71 cellSize, or 0.95 cellSize with
    // crowded cells.
    [[nodiscard]] Meters inflationOverreach() const noexcept;
    // 0 when every polygon edge was measured exactly; otherwise the sub-box
    // diagonal (cellSize * sqrt(2) / kCrowdedSubCells, rounded up) by which a
    // crowded cell may understate distances.
    [[nodiscard]] Meters crowdedSlack() const noexcept { return crowdedSlack_; }

private:
    ClearanceField(OccupancyGridLayout layout, CellLayer<float> field, Meters crowdedSlack)
        : layout_(std::move(layout)), field_(std::move(field)), crowdedSlack_(crowdedSlack) {}

    OccupancyGridLayout layout_;
    CellLayer<float> field_;
    Meters crowdedSlack_{};
};

// Largest float not above value, so storing a clearance in float never overstates
// it. +inf stays +inf.
[[nodiscard]] float floatAtMost(double value) noexcept;

} // namespace micro_robot
