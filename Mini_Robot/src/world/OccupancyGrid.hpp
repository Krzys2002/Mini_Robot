#pragma once

#include "world/Obstacle.hpp"
#include "world/Workspace.hpp"

#ifndef Q_MOC_RUN
// Qt 6.4 moc cannot parse GCC 13's C++20 comparison headers.
#include <compare>
#endif
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace micro_robot {

// Resource and resolution bounds for one planning grid. The default cell size is
// provisional until 5 mm and 10 mm cells are compared on fixtures (#322/#96).
inline constexpr std::size_t kMaxGridCells = 250'000;
inline constexpr double kMinGridCellSizeMeters = 0.001;
inline constexpr double kMaxGridCellSizeMeters = 0.5;
inline constexpr double kDefaultGridCellSizeMeters = 0.005;
// Relative tolerance, in cells, that absorbs IEEE-754 noise: an exact decimal
// ratio such as 0.14 m / 0.005 m gives 28 columns, not a phantom 29th, and
// segment cover includes cells whose closed box the segment touches within it.
inline constexpr double kGridToleranceCells = 1e-9;

// Dense cell index in [0, cellCount): row * columns + column.
class CellId final {
public:
    explicit constexpr CellId(std::uint32_t value) noexcept : value_(value) {}

    [[nodiscard]] constexpr std::uint32_t value() const noexcept { return value_; }

    constexpr auto operator<=>(const CellId&) const noexcept = default;

private:
    std::uint32_t value_;
};

// Column grows with +X and row with +Y from the workspace minimum corner.
struct GridIndex {
    std::uint32_t column{};
    std::uint32_t row{};

    [[nodiscard]] bool operator==(const GridIndex&) const noexcept = default;
};

// Planner motion neighbours: 4 edge-sharing cells, or those plus 4 diagonals.
enum class GridConnectivity : std::uint8_t { Four = 4, Eight = 8 };

struct GridSpec {
    Meters cellSize{kDefaultGridCellSizeMeters};
    GridConnectivity connectivity{GridConnectivity::Eight};

    // Meters has no operator==, so compare the stored values explicitly.
    [[nodiscard]] bool operator==(const GridSpec& other) const noexcept
    {
        return cellSize.value == other.cellSize.value && connectivity == other.connectivity;
    }
};

// Identifies one exact tessellation, so layers and later observations or maps
// built for different bounds or resolutions can never be combined.
struct LayoutKey {
    WorkspaceBounds bounds;
    GridSpec spec;
    std::uint32_t columns{};
    std::uint32_t rows{};

    [[nodiscard]] std::size_t cellCount() const noexcept
    {
        return static_cast<std::size_t>(columns) * static_cast<std::size_t>(rows);
    }
    [[nodiscard]] bool operator==(const LayoutKey&) const noexcept = default;
};

enum class GridLayoutError {
    CellSizeOutOfRange, // Non-finite or outside [kMinGridCellSizeMeters, kMaxGridCellSizeMeters].
    InvalidConnectivity,
    TooManyCells,       // More than kMaxGridCells.
};

// Motion step to a neighbouring cell with its centre-to-centre distance.
struct CellStep {
    CellId to;
    Meters cost;
};

// Immutable uniform square tessellation of one WorkspaceBounds, in metres.
// The origin is bounds.minimum(); there is no Qt, camera or GUI dependency.
// Cells along the maximum X/Y edges may extend past the bounds when the extent is
// not a whole number of cells; the closed maximum edge belongs to the last column
// and row. Instances only exist through create(); a built layout is a plain value
// and is safe to read concurrently.
class OccupancyGridLayout final {
public:
    struct Build;

    // columns = ceil(width / cellSize) and rows = ceil(height / cellSize), each at
    // least 1, with kGridToleranceCells absorbing floating-point noise.
    [[nodiscard]] static Build create(const WorkspaceBounds& bounds, const GridSpec& spec);

    [[nodiscard]] const LayoutKey& key() const noexcept { return key_; }
    [[nodiscard]] const WorkspaceBounds& bounds() const noexcept { return key_.bounds; }
    [[nodiscard]] const GridSpec& spec() const noexcept { return key_.spec; }
    [[nodiscard]] Meters cellSize() const noexcept { return key_.spec.cellSize; }
    [[nodiscard]] std::uint32_t columns() const noexcept { return key_.columns; }
    [[nodiscard]] std::uint32_t rows() const noexcept { return key_.rows; }
    [[nodiscard]] std::size_t cellCount() const noexcept { return key_.cellCount(); }
    // Largest distance from a cell centre to any point of that cell: cellSize * sqrt(2) / 2.
    [[nodiscard]] Meters circumradius() const noexcept;

    [[nodiscard]] bool contains(CellId cell) const noexcept { return cell.value() < cellCount(); }

    // World-to-grid. Points outside the closed workspace bounds or with a
    // non-finite coordinate return nullopt; nothing is clamped into the grid.
    [[nodiscard]] std::optional<CellId> cellAt(WorldPoint2D point) const noexcept;
    [[nodiscard]] std::optional<CellId> cellAt(GridIndex index) const noexcept;
    [[nodiscard]] std::optional<GridIndex> indexOf(CellId cell) const noexcept;
    // Grid-to-world: the geometric cell centre, nullopt for an unknown CellId.
    // A partial cell's centre can lie outside the bounds, where cellAt rejects it.
    [[nodiscard]] std::optional<WorldPoint2D> centre(CellId cell) const noexcept;

    // Replaces out with the motion neighbours for spec().connectivity, ordered
    // east, north, west, south, then north-east, north-west, south-west,
    // south-east. Empty for an unknown CellId.
    void neighbours(CellId cell, std::vector<CellStep>& out) const;
    // Replaces out with the edge-sharing (4-connected) cells in the same order,
    // whatever the connectivity, for connected components and contours.
    void edgeNeighbours(CellId cell, std::vector<CellId>& out) const;

    // Supercover of the closed segment [a, b]: replaces out with every cell whose
    // closed box touches the segment (within kGridToleranceCells), in ascending
    // CellId order. Passing through a grid vertex therefore includes all four
    // cells around it, so a diagonal step between cell centres also covers both
    // flank cells. Returns false with out empty when an endpoint is non-finite or
    // outside the bounds; since the bounds are a rectangle, true means the whole
    // segment lies inside them.
    [[nodiscard]] bool coverSegment(WorldPoint2D a, WorldPoint2D b, std::vector<CellId>& out) const;

    // Conservative cover of a closed polygon: replaces out with every cell whose
    // closed box overlaps the polygon (interior, edges or a single touching point,
    // within kGridToleranceCells), in ascending CellId order. Cells touched by an
    // edge come from coverSegment, so slivers narrower than a cell, edges lying
    // on grid lines and concave notches are all covered; cells no edge touches
    // are filled when their centre is inside. Returns false with out empty when
    // a vertex lies outside these bounds (a polygon validated for other bounds).
    [[nodiscard]] bool coverPolygon(const ObstaclePolygon& polygon, std::vector<CellId>& out) const;

    // Replaces out with the partial cells along the maximum X/Y edges that extend
    // past the bounds by more than the tolerance, in ascending CellId order.
    // Empty when width and height are whole multiples of the cell size.
    void boundaryCells(std::vector<CellId>& out) const;

private:
    explicit OccupancyGridLayout(LayoutKey key) : key_(std::move(key)) {}

    LayoutKey key_;
};

// Either a layout or the first rule its inputs failed, checked in enum order.
struct OccupancyGridLayout::Build {
    std::optional<OccupancyGridLayout> layout;
    std::optional<GridLayoutError> error;

    [[nodiscard]] explicit operator bool() const noexcept { return layout.has_value(); }
};

// Dense per-cell values for exactly one layout, indexed by CellId. The key is
// fixed at construction, so a layer cannot be read through another tessellation
// without an explicit key comparison. Not internally synchronized.
template <class T>
class CellLayer final {
    static_assert(!std::is_same_v<T, bool>, "use std::uint8_t: std::vector<bool> is not dense storage");

public:
    explicit CellLayer(const OccupancyGridLayout& layout, const T& initial = T{})
        : key_(layout.key()), values_(layout.cellCount(), initial)
    {
    }

    [[nodiscard]] const LayoutKey& key() const noexcept { return key_; }
    [[nodiscard]] bool matches(const OccupancyGridLayout& layout) const noexcept { return key_ == layout.key(); }
    [[nodiscard]] std::size_t size() const noexcept { return values_.size(); }
    [[nodiscard]] bool contains(CellId cell) const noexcept { return cell.value() < values_.size(); }

    // Throws std::out_of_range for a CellId outside this layer.
    [[nodiscard]] const T& at(CellId cell) const { return values_[checked(cell)]; }
    [[nodiscard]] T& at(CellId cell) { return values_[checked(cell)]; }

    void fill(const T& value) { std::fill(values_.begin(), values_.end(), value); }
    [[nodiscard]] const std::vector<T>& values() const noexcept { return values_; }

private:
    [[nodiscard]] std::size_t checked(CellId cell) const
    {
        if (!contains(cell)) throw std::out_of_range("CellId outside this layer's layout");
        return cell.value();
    }

    LayoutKey key_;
    std::vector<T> values_;
};

} // namespace micro_robot

template <>
struct std::hash<micro_robot::CellId> {
    [[nodiscard]] std::size_t operator()(micro_robot::CellId cell) const noexcept
    {
        return std::hash<std::uint32_t>{}(cell.value());
    }
};
