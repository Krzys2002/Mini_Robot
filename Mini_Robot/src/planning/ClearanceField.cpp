#include "planning/ClearanceField.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

constexpr double kHalfCell = 0.5;
// Inflation can reach this many circumradii past required(): R from the cell
// centre, R to the blocking cell centre and R from there to the obstacle.
constexpr double kInflationOverreachCircumradii = 3.0;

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
                                                    const CellLayer<std::uint8_t>& blocked)
{
    if (!blocked.matches(layout)) return std::nullopt;
    const CellLayer<std::uint64_t> squared = squaredCellDistances(layout, blocked);

    const double size = layout.cellSize().value;
    const double circumradius = layout.circumradius().value;
    const double width = layout.bounds().width().value;
    const double height = layout.bounds().height().value;
    CellLayer<float> field{layout, 0.0F};
    for (std::uint32_t row = 0; row < layout.rows(); ++row) {
        for (std::uint32_t column = 0; column < layout.columns(); ++column) {
            const CellId cell{row * layout.columns() + column};
            const std::uint64_t cells = squared.at(cell);
            const double toBlocked = cells == kNoBlockedCell
                ? std::numeric_limits<double>::infinity()
                : size * std::sqrt(static_cast<double>(cells));
            // Signed distance from the centre to the nearest of the four edges,
            // measured from the minimum corner so it does not depend on its sign.
            const double x = (column + kHalfCell) * size;
            const double y = (row + kHalfCell) * size;
            const double toEdge = std::min({x, width - x, y, height - y});
            field.at(cell) = floatAtMost(guarded(std::min(toBlocked, std::max(0.0, toEdge) + circumradius)));
        }
    }
    return ClearanceField{layout, std::move(field)};
}

Meters ClearanceField::quantisationMargin() const noexcept
{
    // Both the point and the obstacle point may sit a remainder past their cell;
    // rounded up so that g = field - margin never overstates clearance.
    return Meters{std::nextafter(layout_.cellSize().value * std::numbers::sqrt2 + 2 * toleranceRemainder(layout_),
                                 std::numeric_limits<double>::infinity())};
}

Meters ClearanceField::inflationOverreach() const noexcept
{
    return Meters{kInflationOverreachCircumradii * (layout_.circumradius().value + toleranceRemainder(layout_))};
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
