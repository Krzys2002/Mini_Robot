#include "world/OccupancyGrid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace micro_robot {
namespace {

struct Offset {
    int column, row;
};

// East, north, west, south, then north-east, north-west, south-west, south-east.
constexpr std::array<Offset, 8> kNeighbourOffsets{{
    {1, 0}, {0, 1}, {-1, 0}, {0, -1}, {1, 1}, {-1, 1}, {-1, -1}, {1, -1},
}};
constexpr std::size_t kEdgeNeighbourCount = 4;
constexpr double kHalfCell = 0.5;

[[nodiscard]] OccupancyGridLayout::Build reject(GridLayoutError error)
{
    return {std::nullopt, error};
}

// Whole cells needed to span extent, at least one. Computed in double so oversized
// bounds are rejected before any narrowing; may be +inf for absurd extents.
[[nodiscard]] double cellsAlong(double extent, double cellSize) noexcept
{
    const double ratio = extent / cellSize;
    return std::max(1.0, std::ceil(ratio - kGridToleranceCells * ratio));
}

// Cell containing a non-negative offset (in cells) along one axis. The closed
// maximum edge, and any sub-tolerance remainder past the last whole cell, belong
// to the last cell.
[[nodiscard]] std::uint32_t axisIndex(double offsetCells, std::uint32_t count) noexcept
{
    const double last = static_cast<double>(count - 1);
    return static_cast<std::uint32_t>(std::clamp(std::floor(offsetCells), 0.0, last));
}

// Inclusive cell range along one axis whose closed extents touch [low, high]
// (in cells) within kGridToleranceCells, clamped into the grid.
struct AxisRange {
    std::uint32_t first, last;
};

[[nodiscard]] AxisRange touchingRange(double low, double high, std::uint32_t count) noexcept
{
    return {axisIndex(low - kGridToleranceCells, count), axisIndex(high + kGridToleranceCells, count)};
}

// Whether count cells overrun extent by more than the tolerance, i.e. the last
// cell along this axis is partial. Mirrors the rounding in cellsAlong().
[[nodiscard]] bool lastCellIsPartial(double extent, double cellSize, std::uint32_t count) noexcept
{
    const double ratio = extent / cellSize;
    return static_cast<double>(count) - ratio > kGridToleranceCells * ratio;
}

} // namespace

OccupancyGridLayout::Build OccupancyGridLayout::create(const WorkspaceBounds& bounds, const GridSpec& spec)
{
    const double size = spec.cellSize.value;
    if (!std::isfinite(size) || size < kMinGridCellSizeMeters || size > kMaxGridCellSizeMeters) {
        return reject(GridLayoutError::CellSizeOutOfRange);
    }
    if (spec.connectivity != GridConnectivity::Four && spec.connectivity != GridConnectivity::Eight) {
        return reject(GridLayoutError::InvalidConnectivity);
    }
    const double columns = cellsAlong(bounds.width().value, size);
    const double rows = cellsAlong(bounds.height().value, size);
    if (columns * rows > static_cast<double>(kMaxGridCells)) return reject(GridLayoutError::TooManyCells);
    return {OccupancyGridLayout{LayoutKey{bounds, spec, static_cast<std::uint32_t>(columns),
                                          static_cast<std::uint32_t>(rows)}},
            std::nullopt};
}

Meters OccupancyGridLayout::circumradius() const noexcept
{
    return Meters{cellSize().value * std::numbers::sqrt2 / 2};
}

std::optional<CellId> OccupancyGridLayout::cellAt(WorldPoint2D point) const noexcept
{
    if (!bounds().contains(point)) return std::nullopt;
    const double size = cellSize().value;
    const WorldPoint2D minimum = bounds().minimum();
    return cellAt(GridIndex{axisIndex((point.x.value - minimum.x.value) / size, columns()),
                            axisIndex((point.y.value - minimum.y.value) / size, rows())});
}

std::optional<CellId> OccupancyGridLayout::cellAt(GridIndex index) const noexcept
{
    if (index.column >= columns() || index.row >= rows()) return std::nullopt;
    return CellId{index.row * columns() + index.column};
}

std::optional<GridIndex> OccupancyGridLayout::indexOf(CellId cell) const noexcept
{
    if (!contains(cell)) return std::nullopt;
    return GridIndex{cell.value() % columns(), cell.value() / columns()};
}

std::optional<WorldPoint2D> OccupancyGridLayout::centre(CellId cell) const noexcept
{
    const auto index = indexOf(cell);
    if (!index) return std::nullopt;
    const double size = cellSize().value;
    const WorldPoint2D minimum = bounds().minimum();
    return WorldPoint2D{Meters{minimum.x.value + (index->column + kHalfCell) * size},
                        Meters{minimum.y.value + (index->row + kHalfCell) * size}};
}

void OccupancyGridLayout::neighbours(CellId cell, std::vector<CellStep>& out) const
{
    out.clear();
    const auto index = indexOf(cell);
    if (!index) return;
    const std::size_t count = spec().connectivity == GridConnectivity::Eight
        ? kNeighbourOffsets.size() : kEdgeNeighbourCount;
    const double size = cellSize().value;
    for (std::size_t i = 0; i < count; ++i) {
        const Offset offset = kNeighbourOffsets[i];
        // Unsigned wrap-around of column 0 - 1 lands past the grid and is rejected.
        const auto neighbour = cellAt(GridIndex{index->column + static_cast<std::uint32_t>(offset.column),
                                                index->row + static_cast<std::uint32_t>(offset.row)});
        if (!neighbour) continue;
        const bool diagonal = offset.column != 0 && offset.row != 0;
        out.push_back({*neighbour, Meters{diagonal ? size * std::numbers::sqrt2 : size}});
    }
}

void OccupancyGridLayout::edgeNeighbours(CellId cell, std::vector<CellId>& out) const
{
    out.clear();
    const auto index = indexOf(cell);
    if (!index) return;
    for (std::size_t i = 0; i < kEdgeNeighbourCount; ++i) {
        const Offset offset = kNeighbourOffsets[i];
        const auto neighbour = cellAt(GridIndex{index->column + static_cast<std::uint32_t>(offset.column),
                                                index->row + static_cast<std::uint32_t>(offset.row)});
        if (neighbour) out.push_back(*neighbour);
    }
}

bool OccupancyGridLayout::coverSegment(WorldPoint2D a, WorldPoint2D b, std::vector<CellId>& out) const
{
    out.clear();
    if (!bounds().contains(a) || !bounds().contains(b)) return false;

    // Work in cell units from the grid origin.
    const double size = cellSize().value;
    const WorldPoint2D minimum = bounds().minimum();
    const double ax = (a.x.value - minimum.x.value) / size;
    const double ay = (a.y.value - minimum.y.value) / size;
    const double bx = (b.x.value - minimum.x.value) / size;
    const double by = (b.y.value - minimum.y.value) / size;
    const double xLow = std::min(ax, bx);
    const double xHigh = std::max(ax, bx);

    // Y on the segment at x, kept within the segment by clamping the parameter.
    const auto yAt = [&](double x) {
        const double t = std::clamp((x - ax) / (bx - ax), 0.0, 1.0);
        return ay + t * (by - ay);
    };

    // For each column slab the segment touches, the segment's y extent inside the
    // closed slab, widened by the tolerance like the rows, gives the touched rows.
    // Outer slabs extend to the segment ends so a sub-tolerance remainder past the
    // last whole cell is still covered.
    const AxisRange columnRange = touchingRange(xLow, xHigh, columns());
    for (std::uint32_t column = columnRange.first; column <= columnRange.last; ++column) {
        double yLow = std::min(ay, by);
        double yHigh = std::max(ay, by);
        if (ax != bx) {
            const double slabLow = column == 0 ? xLow : column - kGridToleranceCells;
            const double slabHigh = column + 1 == columns() ? xHigh : column + 1 + kGridToleranceCells;
            const double y0 = yAt(std::clamp(slabLow, xLow, xHigh));
            const double y1 = yAt(std::clamp(slabHigh, xLow, xHigh));
            yLow = std::min(y0, y1);
            yHigh = std::max(y0, y1);
        }
        const AxisRange rowRange = touchingRange(yLow, yHigh, rows());
        for (std::uint32_t row = rowRange.first; row <= rowRange.last; ++row) {
            out.push_back(CellId{row * columns() + column});
        }
    }
    std::sort(out.begin(), out.end());
    return true;
}

bool OccupancyGridLayout::coverPolygon(const ObstaclePolygon& polygon, std::vector<CellId>& out) const
{
    out.clear();
    const auto& vertices = polygon.vertices();
    if (vertices.empty()) return false;
    for (const WorldPoint2D& vertex : vertices) {
        if (!bounds().contains(vertex)) return false;
    }

    // Polygon in cell units and the cell range its bounding box touches.
    const double size = cellSize().value;
    const WorldPoint2D minimum = bounds().minimum();
    struct Point {
        double x, y;
    };
    std::vector<Point> points;
    points.reserve(vertices.size());
    for (const WorldPoint2D& vertex : vertices) {
        points.push_back({(vertex.x.value - minimum.x.value) / size, (vertex.y.value - minimum.y.value) / size});
    }
    const auto [minX, maxX] = std::minmax_element(points.begin(), points.end(),
                                                  [](Point a, Point b) { return a.x < b.x; });
    const auto [minY, maxY] = std::minmax_element(points.begin(), points.end(),
                                                  [](Point a, Point b) { return a.y < b.y; });
    const AxisRange columnRange = touchingRange(minX->x, maxX->x, columns());
    const AxisRange rowRange = touchingRange(minY->y, maxY->y, rows());
    const std::uint32_t width = columnRange.last - columnRange.first + 1;
    const std::uint32_t height = rowRange.last - rowRange.first + 1;
    std::vector<std::uint8_t> marked(static_cast<std::size_t>(width) * height);
    const auto mark = [&](std::uint32_t column, std::uint32_t row) {
        marked[static_cast<std::size_t>(row - rowRange.first) * width + (column - columnRange.first)] = 1;
    };

    // Every cell an edge touches, including partial cells along the outline.
    std::vector<CellId> edgeCells;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        if (!coverSegment(vertices[i], vertices[(i + 1) % vertices.size()], edgeCells)) return false;
        for (const CellId cell : edgeCells) {
            const GridIndex index = *indexOf(cell);
            mark(index.column, index.row);
        }
    }

    // A cell no edge touches is either wholly inside or wholly outside, so its
    // centre decides. Scan each row at the centre height with the even-odd rule
    // (half-open in y so a vertex on the scan line is counted once).
    std::vector<double> crossings;
    for (std::uint32_t row = rowRange.first; row <= rowRange.last; ++row) {
        const double y = row + kHalfCell;
        crossings.clear();
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Point p = points[i];
            const Point q = points[(i + 1) % points.size()];
            if ((p.y > y) == (q.y > y)) continue;
            crossings.push_back(p.x + (y - p.y) * (q.x - p.x) / (q.y - p.y));
        }
        std::sort(crossings.begin(), crossings.end());
        for (std::size_t k = 0; k + 1 < crossings.size(); k += 2) {
            // Columns whose centre x lies in [enter, exit].
            const double first = std::max(std::ceil(crossings[k] - kHalfCell),
                                          static_cast<double>(columnRange.first));
            const double last = std::min(std::floor(crossings[k + 1] - kHalfCell),
                                         static_cast<double>(columnRange.last));
            for (double column = first; column <= last; ++column) mark(static_cast<std::uint32_t>(column), row);
        }
    }

    for (std::uint32_t row = rowRange.first; row <= rowRange.last; ++row) {
        for (std::uint32_t column = columnRange.first; column <= columnRange.last; ++column) {
            if (marked[static_cast<std::size_t>(row - rowRange.first) * width + (column - columnRange.first)]) {
                out.push_back(CellId{row * columns() + column});
            }
        }
    }
    return true;
}

void OccupancyGridLayout::boundaryCells(std::vector<CellId>& out) const
{
    out.clear();
    const double size = cellSize().value;
    const bool partialColumn = lastCellIsPartial(bounds().width().value, size, columns());
    const bool partialRow = lastCellIsPartial(bounds().height().value, size, rows());
    for (std::uint32_t row = 0; row < rows(); ++row) {
        const bool lastRow = row + 1 == rows();
        if (partialRow && lastRow) {
            for (std::uint32_t column = 0; column < columns(); ++column) out.push_back(CellId{row * columns() + column});
        } else if (partialColumn) {
            out.push_back(CellId{row * columns() + columns() - 1});
        }
    }
}

} // namespace micro_robot
