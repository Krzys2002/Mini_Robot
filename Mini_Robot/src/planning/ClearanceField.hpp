#pragma once

#include "world/OccupancyGrid.hpp"

#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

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

// Conservative per-cell clearance for one layout and one set of blocking cells.
//
// field(c) = min(D(c), max(0, b(c)) + R), rounded down to float, where D(c) is the
// exact distance from centre(c) to the nearest blocking cell centre, b(c) the
// signed distance from centre(c) to the nearest of the four workspace edges and R
// the cell circumradius. Values are computed in double, lowered by the guards
// above and rounded down to float, so they never exceed the exact value. When
// blocking cells cover every obstacle point (the OccupancyGridLayout::coverPolygon
// rule), every point p in cell c satisfies
//
//     g(c) = field(c) - 2R <= true clearance of p
//
// to all obstacles and all four table edges, whatever the cell size and even
// when the bounds are a whole number of cells (no boundary cells). Every safety
// comparison uses g, never D. Blocking cells have field 0. Immutable and safe to
// read concurrently once built; Qt-free.
class ClearanceField final {
public:
    // nullopt when `blocked` belongs to another layout (key mismatch).
    [[nodiscard]] static std::optional<ClearanceField> build(const OccupancyGridLayout& layout,
                                                             const CellLayer<std::uint8_t>& blocked);

    [[nodiscard]] const OccupancyGridLayout& layout() const noexcept { return layout_; }
    // field(c) in metres, finite, >= 0 and never above the exact value.
    [[nodiscard]] const CellLayer<float>& field() const noexcept { return field_; }
    // The most a cell value can overstate the clearance of a point in that cell:
    // 2R = cellSize * sqrt(2), plus twice the sub-tolerance remainder a last
    // column or row may absorb (kGridToleranceCells times the larger extent, about
    // 1 nm on a 1 m table), rounded up.
    [[nodiscard]] Meters quantisationMargin() const noexcept;

    // g(c) for a cell, nullopt for an unknown CellId.
    [[nodiscard]] std::optional<Meters> cellClearance(CellId cell) const noexcept;
    // g(p) for the cell containing p: a lower bound on the distance from p to every
    // blocking point and every table edge (negative in or near blocking cells).
    // nullopt for a point outside the bounds or with a non-finite coordinate.
    [[nodiscard]] std::optional<Meters> clearanceAt(WorldPoint2D point) const noexcept;

    // Binary configuration-space grid for one footprint: 1 where
    // g(c) < footprint.required(), i.e. where the cell cannot certify a robot
    // centre, 0 elsewhere. With a conservative cover, every cell whose centre is
    // closer than required() to an obstacle point or table edge is inflated. When
    // every blocking cell also touches an obstacle or extends past an edge, no
    // cell whose centre is farther than required() + inflationOverreach() from all
    // of them is inflated (up to the stored-value guards).
    [[nodiscard]] CellLayer<std::uint8_t> inflate(const RobotFootprint& footprint) const;
    // 3R plus three sub-tolerance remainders: the most inflation can extend beyond
    // required(), measured from cell centres.
    [[nodiscard]] Meters inflationOverreach() const noexcept;

private:
    ClearanceField(OccupancyGridLayout layout, CellLayer<float> field)
        : layout_(std::move(layout)), field_(std::move(field)) {}

    OccupancyGridLayout layout_;
    CellLayer<float> field_;
};

// Largest float not above value, so storing a clearance in float never overstates
// it. +inf stays +inf.
[[nodiscard]] float floatAtMost(double value) noexcept;

} // namespace micro_robot
