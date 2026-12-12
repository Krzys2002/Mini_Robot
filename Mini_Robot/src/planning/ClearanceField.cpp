#include "planning/ClearanceField.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {


// Breakpoint between two parabolas of the lower envelope as an exact rational
// numerator / denominator (denominator > 0), or an infinity.
struct Breakpoint {
    std::int64_t numerator{};
    std::int64_t denominator{1};
    int infinity{}; // -1 for -inf, +1 for +inf, 0 for a finite rational.
};

[[nodiscard]] bool atMost(const Breakpoint& a, const Breakpoint& b) noexcept
{
    if (a.infinity != 0 || b.infinity != 0) return a.infinity < 0 || b.infinity > 0;
    return a.numerator * b.denominator <= b.numerator * a.denominator;
}

[[nodiscard]] bool below(const Breakpoint& a, std::int64_t value) noexcept
{
    if (a.infinity != 0) return a.infinity < 0;
    return a.numerator < value * a.denominator;
}

// One axis of the separable transform: out[y] = min over sites q with finite
// f[q] of f[q] + (y - q)^2, or kNoBlockedCell without sites. Felzenszwalb and
// Huttenlocher's lower envelope of parabolas with exact rational breakpoints.
void envelope(const std::vector<std::uint64_t>& f, std::vector<std::uint64_t>& out, std::vector<std::int64_t>& sites,
              std::vector<Breakpoint>& breaks)
{
    const auto n = static_cast<std::int64_t>(f.size());
    out.assign(f.size(), kNoBlockedCell);
    sites.clear();
    breaks.clear();
    for (std::int64_t q = 0; q < n; ++q) {
        if (f[q] == kNoBlockedCell) continue;
        const auto height = static_cast<std::int64_t>(f[q]) + q * q;
        while (!sites.empty()) {
            const std::int64_t v = sites.back();
            const Breakpoint s{height - (static_cast<std::int64_t>(f[v]) + v * v), 2 * (q - v), 0};
            if (!atMost(s, breaks.back())) {
                breaks.push_back(s);
                break;
            }
            sites.pop_back();
            breaks.pop_back();
        }
        if (sites.empty()) breaks.push_back({0, 1, -1});
        sites.push_back(q);
    }
    if (sites.empty()) return;
    std::size_t k = 0;
    for (std::int64_t y = 0; y < n; ++y) {
        while (k + 1 < sites.size() && below(breaks[k + 1], y)) ++k;
        const std::int64_t offset = y - sites[k];
        out[y] = f[sites[k]] + static_cast<std::uint64_t>(offset * offset);
    }
}

// Largest distance a point can lie past the edge of the cell that owns it: a last
// column or row also takes a remainder below kGridToleranceCells cells per cell
// along that axis (see OccupancyGridLayout::create), at most this many metres.
[[nodiscard]] double toleranceRemainder(const OccupancyGridLayout& layout) noexcept
{
    return kGridToleranceCells * std::max(layout.bounds().width().value, layout.bounds().height().value);
}

// value lowered by the absolute and relative guards, never negative.
[[nodiscard]] double guarded(double value) noexcept
{
    if (!std::isfinite(value)) return value;
    return std::max(0.0, value - kClearanceGuardMeters - std::abs(value) * kClearanceGuardRelative);
}

// Axis-aligned box and segment in metres relative to the bounds minimum, so
// coordinates stay small and the same for every cell of a row or column.
struct Box {
    double x0{}, y0{}, x1{}, y1{};
};
struct Segment {
    double ax{}, ay{}, bx{}, by{};
};

[[nodiscard]] Box cellBox(std::uint32_t column, std::uint32_t row, double size) noexcept
{
    return {column * size, row * size, (column + 1.0) * size, (row + 1.0) * size};
}

[[nodiscard]] double pointToBox(double x, double y, const Box& box) noexcept
{
    return std::hypot(std::max({box.x0 - x, 0.0, x - box.x1}), std::max({box.y0 - y, 0.0, y - box.y1}));
}

[[nodiscard]] double pointToSegment(double x, double y, const Segment& s) noexcept
{
    const double dx = s.bx - s.ax;
    const double dy = s.by - s.ay;
    const double lengthSquared = dx * dx + dy * dy;
    double t = 0.0;
    if (lengthSquared > 0.0) t = std::clamp(((x - s.ax) * dx + (y - s.ay) * dy) / lengthSquared, 0.0, 1.0);
    return std::hypot(x - (s.ax + t * dx), y - (s.ay + t * dy));
}

// Liang-Barsky clip: whether the closed segment meets the closed box.
[[nodiscard]] bool touches(const Segment& s, const Box& box) noexcept
{
    const double dx = s.bx - s.ax;
    const double dy = s.by - s.ay;
    const std::array<double, 4> p{-dx, dx, -dy, dy};
    const std::array<double, 4> q{s.ax - box.x0, box.x1 - s.ax, s.ay - box.y0, box.y1 - s.ay};
    double enter = 0.0;
    double leave = 1.0;
    for (std::size_t i = 0; i < p.size(); ++i) {
        if (p[i] == 0.0) {
            if (q[i] < 0.0) return false;
            continue;
        }
        const double t = q[i] / p[i];
        if (p[i] < 0.0) {
            enter = std::max(enter, t);
        } else {
            leave = std::min(leave, t);
        }
        if (enter > leave) return false;
    }
    return true;
}

// Exact distance between a closed box and a closed segment. For disjoint convex
// sets the minimum is attained at a vertex of one of them, so it is the smallest
// of the endpoint-to-box and corner-to-segment distances.
[[nodiscard]] double boxToSegment(const Box& box, const Segment& s) noexcept
{
    if (touches(s, box)) return 0.0;
    return std::min({pointToBox(s.ax, s.ay, box), pointToBox(s.bx, s.by, box), pointToSegment(box.x0, box.y0, s),
                     pointToSegment(box.x1, box.y0, s), pointToSegment(box.x0, box.y1, s),
                     pointToSegment(box.x1, box.y1, s)});
}

// Exact distance from a closed box to the nearest workspace edge: the smallest
// distance of any of its points inside the bounds, 0 for a box on or past an edge.
[[nodiscard]] double boxToEdge(const Box& box, double width, double height) noexcept
{
    return std::max(0.0, std::min({box.x0, width - box.x1, box.y0, height - box.y1}));
}

// Cells set in `cells` plus their 8 neighbours. The squared cell distance to this
// dilated set is the squared gap, in cells, between a cell's box and the nearest
// box of `cells`: sum over axes of max(0, |offset| - 1)^2.
[[nodiscard]] CellLayer<std::uint8_t> dilated(const OccupancyGridLayout& layout, const CellLayer<std::uint8_t>& cells)
{
    CellLayer<std::uint8_t> result{layout, 0};
    const auto columns = static_cast<std::int64_t>(layout.columns());
    const auto rows = static_cast<std::int64_t>(layout.rows());
    for (std::int64_t row = 0; row < rows; ++row) {
        for (std::int64_t column = 0; column < columns; ++column) {
            if (cells.values()[static_cast<std::size_t>(row * columns + column)] == 0) continue;
            for (std::int64_t r = std::max<std::int64_t>(0, row - 1); r <= std::min(rows - 1, row + 1); ++r) {
                for (std::int64_t c = std::max<std::int64_t>(0, column - 1); c <= std::min(columns - 1, column + 1);
                     ++c) {
                    result.at(CellId{static_cast<std::uint32_t>(r * columns + c)}) = 1;
                }
            }
        }
    }
    return result;
}

// Enlargement of crowded-cell sub-boxes: far above double rounding of box
// coordinates, far below anything a field value can resolve.
[[nodiscard]] double subBoxPad(const OccupancyGridLayout& layout) noexcept
{
    return kGridToleranceCells * layout.cellSize().value;
}

// Polygon edges indexed by the cells their supercover touches (compressed rows:
// the edges of cell i are edges[order[first[i]] .. order[first[i + 1]]]). A
// crowded cell, touched by more than kMaxExactEdgesPerCell edges, is searched
// through `subBoxes` instead: bit j * kCrowdedSubCells + i is set when an edge
// touches sub-box (i, j), slightly enlarged so rounding never misses one.
struct EdgeIndex {
    std::vector<Segment> segments;
    std::vector<std::uint32_t> first;
    std::vector<std::uint32_t> order;
    std::vector<std::uint64_t> subBoxes;
    bool anyCrowded{};

    [[nodiscard]] bool empty() const noexcept { return segments.empty(); }
    [[nodiscard]] bool crowded(std::size_t cell) const noexcept
    {
        return first[cell + 1] - first[cell] > kMaxExactEdgesPerCell;
    }
};

static_assert(kCrowdedSubCells * kCrowdedSubCells <= 64, "sub-box mask must fit 64 bits");

// Sub-box (i, j) of the cell box, enlarged on every side by `pad`.
[[nodiscard]] Box subBox(const Box& cell, std::uint32_t i, std::uint32_t j, double pad) noexcept
{
    const double step = (cell.x1 - cell.x0) / kCrowdedSubCells;
    return {cell.x0 + i * step - pad, cell.y0 + j * step - pad, cell.x0 + (i + 1) * step + pad,
            cell.y0 + (j + 1) * step + pad};
}

[[nodiscard]] double boxToBox(const Box& a, const Box& b) noexcept
{
    return std::hypot(std::max({b.x0 - a.x1, 0.0, a.x0 - b.x1}), std::max({b.y0 - a.y1, 0.0, a.y0 - b.y1}));
}

// Non-negative cell offset (dx, dy) and its squared box gap in cells.
struct Offset {
    std::uint64_t gap{};
    std::uint32_t dx{};
    std::uint32_t dy{};
};

[[nodiscard]] std::uint64_t boxGapSquared(std::uint64_t dx, std::uint64_t dy) noexcept
{
    const std::uint64_t gx = dx > 0 ? dx - 1 : 0;
    const std::uint64_t gy = dy > 0 ? dy - 1 : 0;
    return gx * gx + gy * gy;
}

// Every offset that fits the layout, ascending by box gap.
[[nodiscard]] std::vector<Offset> offsetsByGap(const OccupancyGridLayout& layout)
{
    std::vector<Offset> offsets;
    offsets.reserve(layout.cellCount());
    for (std::uint32_t dy = 0; dy < layout.rows(); ++dy) {
        for (std::uint32_t dx = 0; dx < layout.columns(); ++dx) offsets.push_back({boxGapSquared(dx, dy), dx, dy});
    }
    std::sort(offsets.begin(), offsets.end(), [](const Offset& a, const Offset& b) { return a.gap < b.gap; });
    return offsets;
}

// Exact distance from `box` (cell column, row) to the polygon edges, given an
// upper bound `best` already known for the cell (another obstacle or an edge) and
// `lowerGap`, the squared box gap to the nearest edge-touched cell. Edge-touched
// cells are visited in ascending box gap, starting at lowerGap, until the gap
// alone reaches `best`: no edge in a farther cell can be closer. `stamp` marks
// edges already measured for this cell (tag must be new per cell).
[[nodiscard]] double refineToEdges(const OccupancyGridLayout& layout, const EdgeIndex& edges,
                                   const std::vector<Offset>& offsets, std::uint32_t column, std::uint32_t row,
                                   const Box& box, std::uint64_t lowerGap, double best,
                                   std::vector<std::uint32_t>& stamp, std::uint32_t tag)
{
    const double sizeSquared = layout.cellSize().value * layout.cellSize().value;
    const auto columns = static_cast<std::int64_t>(layout.columns());
    const auto rows = static_cast<std::int64_t>(layout.rows());
    auto it = std::lower_bound(offsets.begin(), offsets.end(), lowerGap,
                               [](const Offset& offset, std::uint64_t gap) { return offset.gap < gap; });
    for (; it != offsets.end(); ++it) {
        if (static_cast<double>(it->gap) * sizeSquared >= best * best) break;
        for (const int sx : {1, -1}) {
            if (sx < 0 && it->dx == 0) continue;
            const std::int64_t c = column + sx * static_cast<std::int64_t>(it->dx);
            if (c < 0 || c >= columns) continue;
            for (const int sy : {1, -1}) {
                if (sy < 0 && it->dy == 0) continue;
                const std::int64_t r = row + sy * static_cast<std::int64_t>(it->dy);
                if (r < 0 || r >= rows) continue;
                const auto cell = static_cast<std::size_t>(r * columns + c);
                if (edges.crowded(cell)) {
                    // Each marked sub-box holds every edge point it covers, so
                    // its distance is a lower bound within a sub-box diagonal.
                    const Box whole = cellBox(static_cast<std::uint32_t>(c), static_cast<std::uint32_t>(r),
                                              layout.cellSize().value);
                    for (std::uint64_t bits = edges.subBoxes[cell]; bits != 0; bits &= bits - 1) {
                        const auto bit = static_cast<std::uint32_t>(std::countr_zero(bits));
                        best = std::min(best, boxToBox(box, subBox(whole, bit % kCrowdedSubCells,
                                                                   bit / kCrowdedSubCells, subBoxPad(layout))));
                    }
                    continue;
                }
                for (std::uint32_t k = edges.first[cell]; k < edges.first[cell + 1]; ++k) {
                    const std::uint32_t edge = edges.order[k];
                    if (stamp[edge] == tag) continue;
                    stamp[edge] = tag;
                    best = std::min(best, boxToSegment(box, edges.segments[edge]));
                }
            }
        }
    }
    return best;
}

} // namespace

std::optional<RobotFootprintError> validateRobotFootprint(const RobotFootprint& footprint) noexcept
{
    const double radius = footprint.radius.value;
    if (!std::isfinite(radius) || radius <= 0.0 || radius > kMaxRobotRadiusMeters) {
        return RobotFootprintError::InvalidRadius;
    }
    const double margin = footprint.safetyMargin.value;
    if (!std::isfinite(margin) || margin < 0.0 || margin > kMaxSafetyMarginMeters) {
        return RobotFootprintError::InvalidSafetyMargin;
    }
    return std::nullopt;
}

float floatAtMost(double value) noexcept
{
    auto stored = static_cast<float>(value);
    if (std::isfinite(value) && static_cast<double>(stored) > value) {
        stored = std::nextafter(stored, -std::numeric_limits<float>::infinity());
    }
    return stored;
}

CellLayer<std::uint64_t> squaredCellDistances(const OccupancyGridLayout& layout,
                                              const CellLayer<std::uint8_t>& blocked)
{
    if (!blocked.matches(layout)) throw std::invalid_argument("blocked layer belongs to another layout");
    const std::uint32_t columns = layout.columns();
    const std::uint32_t rows = layout.rows();
    CellLayer<std::uint64_t> result{layout, kNoBlockedCell};
    const auto& cells = blocked.values();

    // Rows: squared distance to the nearest blocked cell in the same row.
    std::vector<std::uint64_t> line(columns);
    std::vector<std::uint64_t> transformed;
    std::vector<std::int64_t> sites;
    std::vector<Breakpoint> breaks;
    std::vector<std::uint64_t> byRow(layout.cellCount(), kNoBlockedCell);
    for (std::uint32_t row = 0; row < rows; ++row) {
        const std::size_t base = static_cast<std::size_t>(row) * columns;
        for (std::uint32_t column = 0; column < columns; ++column) {
            line[column] = cells[base + column] != 0 ? 0 : kNoBlockedCell;
        }
        envelope(line, transformed, sites, breaks);
        std::copy(transformed.begin(), transformed.end(), byRow.begin() + static_cast<std::ptrdiff_t>(base));
    }

    // Columns: combine the row distances along each column.
    line.resize(rows);
    for (std::uint32_t column = 0; column < columns; ++column) {
        for (std::uint32_t row = 0; row < rows; ++row) line[row] = byRow[static_cast<std::size_t>(row) * columns + column];
        envelope(line, transformed, sites, breaks);
        for (std::uint32_t row = 0; row < rows; ++row) {
            result.at(CellId{row * columns + column}) = transformed[row];
        }
    }
    return result;
}

std::optional<ClearanceField> ClearanceField::build(const OccupancyGridLayout& layout,
                                                    const CellLayer<std::uint8_t>& blocked,
                                                    const std::vector<ObstaclePolygon>& polygons)
{
    if (!blocked.matches(layout)) return std::nullopt;
    const WorldPoint2D origin = layout.bounds().minimum();

    // Cells at distance 0: blocking cells and every cell a polygon overlaps.
    CellLayer<std::uint8_t> zero{layout, 0};
    for (std::size_t i = 0; i < blocked.size(); ++i) {
        if (blocked.values()[i] != 0) zero.at(CellId{static_cast<std::uint32_t>(i)}) = 1;
    }
    EdgeIndex edges;
    CellLayer<std::uint8_t> edgeCells{layout, 0};
    std::vector<std::uint32_t> touchedCells; // Cover cells of every edge, edge after edge.
    std::vector<std::uint32_t> touchedEnd;   // One past each edge's last entry.
    std::vector<CellId> cells;
    for (const ObstaclePolygon& polygon : polygons) {
        if (!layout.coverPolygon(polygon, cells)) return std::nullopt;
        for (const CellId cell : cells) zero.at(cell) = 1;
        const auto& vertices = polygon.vertices();
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            const WorldPoint2D a = vertices[i];
            const WorldPoint2D b = vertices[(i + 1) % vertices.size()];
            if (!layout.coverSegment(a, b, cells)) return std::nullopt;
            edges.segments.push_back({a.x.value - origin.x.value, a.y.value - origin.y.value,
                                      b.x.value - origin.x.value, b.y.value - origin.y.value});
            for (const CellId cell : cells) {
                touchedCells.push_back(cell.value());
                edgeCells.at(cell) = 1;
            }
            touchedEnd.push_back(static_cast<std::uint32_t>(touchedCells.size()));
        }
    }
    // Counting sort of (cell, edge) into compressed rows.
    edges.first.assign(layout.cellCount() + 1, 0);
    for (const std::uint32_t cell : touchedCells) ++edges.first[cell + 1];
    for (std::size_t i = 1; i < edges.first.size(); ++i) edges.first[i] += edges.first[i - 1];
    edges.order.resize(touchedCells.size());
    std::vector<std::uint32_t> next(edges.first.begin(), edges.first.end() - 1);
    std::uint32_t begin = 0;
    for (std::uint32_t edge = 0; edge < touchedEnd.size(); ++edge) {
        for (std::uint32_t k = begin; k < touchedEnd[edge]; ++k) edges.order[next[touchedCells[k]]++] = edge;
        begin = touchedEnd[edge];
    }

    edges.subBoxes.assign(layout.cellCount(), 0);
    const double size = layout.cellSize().value;
    for (std::uint32_t cell = 0; cell < layout.cellCount(); ++cell) {
        if (!edges.crowded(cell)) continue;
        edges.anyCrowded = true;
        const Box whole = cellBox(cell % layout.columns(), cell / layout.columns(), size);
        std::uint64_t& bits = edges.subBoxes[cell];
        for (std::uint32_t k = edges.first[cell]; k < edges.first[cell + 1]; ++k) {
            const Segment& segment = edges.segments[edges.order[k]];
            for (std::uint32_t bit = 0; bit < kCrowdedSubCells * kCrowdedSubCells; ++bit) {
                const std::uint64_t flag = std::uint64_t{1} << bit;
                if ((bits & flag) != 0) continue;
                if (touches(segment, subBox(whole, bit % kCrowdedSubCells, bit / kCrowdedSubCells, subBoxPad(layout)))) {
                    bits |= flag;
                }
            }
        }
    }

    // Exact squared box gaps, in cells, to the nearest blocking box and to the
    // nearest edge-touched cell (a lower bound for the polygon edges in it).
    const CellLayer<std::uint64_t> blockedGap = squaredCellDistances(layout, dilated(layout, blocked));
    const CellLayer<std::uint64_t> edgeGap = edges.empty() ? CellLayer<std::uint64_t>{layout, kNoBlockedCell}
                                                           : squaredCellDistances(layout, dilated(layout, edgeCells));
    std::vector<Offset> offsets;
    std::vector<std::uint32_t> stamp(edges.segments.size(), 0);

    const double width = layout.bounds().width().value;
    const double height = layout.bounds().height().value;
    CellLayer<float> field{layout, 0.0F};
    for (std::uint32_t row = 0; row < layout.rows(); ++row) {
        for (std::uint32_t column = 0; column < layout.columns(); ++column) {
            const CellId cell{row * layout.columns() + column};
            if (zero.at(cell) != 0) continue;
            const Box box = cellBox(column, row, size);
            double best = boxToEdge(box, width, height);
            const std::uint64_t toBlocked = blockedGap.at(cell);
            if (toBlocked != kNoBlockedCell) best = std::min(best, size * std::sqrt(static_cast<double>(toBlocked)));
            const std::uint64_t toEdges = edgeGap.at(cell);
            if (toEdges != kNoBlockedCell && size * std::sqrt(static_cast<double>(toEdges)) < best) {
                if (offsets.empty()) offsets = offsetsByGap(layout);
                best = refineToEdges(layout, edges, offsets, column, row, box, toEdges, best, stamp,
                                     cell.value() + 1);
            }
            field.at(cell) = floatAtMost(guarded(best));
        }
    }
    // A crowded cell's sub-boxes may sit up to their diagonal closer than its edges.
    const double slack = edges.anyCrowded ? std::nextafter(size * std::numbers::sqrt2 / kCrowdedSubCells + 2 * subBoxPad(layout),
                                                           std::numeric_limits<double>::infinity())
                                          : 0.0;
    return ClearanceField{layout, std::move(field), Meters{slack}};
}

Meters ClearanceField::quantisationMargin() const noexcept
{
    // Both the point and an obstacle point of a blocking cell may sit a remainder
    // past their box; rounded up so that g = field - margin never overstates
    // clearance.
    return Meters{std::nextafter(2 * toleranceRemainder(layout_), std::numeric_limits<double>::infinity())};
}

Meters ClearanceField::inflationOverreach() const noexcept
{
    // An inflated cell has a box point within required() + margin (+ the
    // crowded-cell slack) of an obstacle or edge, and its centre lies within R of
    // that point.
    return Meters{std::nextafter(layout_.circumradius().value + crowdedSlack_.value + quantisationMargin().value,
                                 std::numeric_limits<double>::infinity())};
}

std::optional<Meters> ClearanceField::cellClearance(CellId cell) const noexcept
{
    if (!field_.contains(cell)) return std::nullopt;
    return Meters{static_cast<double>(field_.values()[cell.value()]) - quantisationMargin().value};
}

std::optional<Meters> ClearanceField::clearanceAt(WorldPoint2D point) const noexcept
{
    const auto cell = layout_.cellAt(point);
    if (!cell) return std::nullopt;
    return cellClearance(*cell);
}

CellLayer<std::uint8_t> ClearanceField::inflate(const RobotFootprint& footprint) const
{
    CellLayer<std::uint8_t> inflated{layout_, 0};
    const double required = footprint.required().value;
    for (std::uint32_t value = 0; value < layout_.cellCount(); ++value) {
        const CellId cell{value};
        inflated.at(cell) = cellClearance(cell)->value < required ? 1 : 0;
    }
    return inflated;
}

} // namespace micro_robot
