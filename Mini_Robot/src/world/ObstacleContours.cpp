#include "world/ObstacleContours.hpp"

#include <algorithm>
#include <utility>

namespace micro_robot {
namespace {

// Integer vertex of the padded local grid around one component.
struct Vertex {
    std::int64_t x{};
    std::int64_t y{};
    [[nodiscard]] bool operator==(const Vertex&) const noexcept = default;
};

// Cells of one component in a local grid padded by one free cell on every side,
// with holes filled: every cell not 4-connected to the padding is inside.
class LocalRaster {
public:
    LocalRaster(const std::vector<GridIndex>& cells, std::uint32_t minColumn, std::uint32_t minRow,
                std::uint32_t maxColumn, std::uint32_t maxRow)
        : originColumn_(static_cast<std::int64_t>(minColumn) - 1), originRow_(static_cast<std::int64_t>(minRow) - 1),
          width_(static_cast<std::int64_t>(maxColumn - minColumn) + 3),
          height_(static_cast<std::int64_t>(maxRow - minRow) + 3),
          inside_(static_cast<std::size_t>(width_ * height_), 1)
    {
        std::vector<std::uint8_t> member(inside_.size(), 0);
        for (const auto& cell : cells) member[index(cell.column - originColumn_, cell.row - originRow_)] = 1;
        // Exterior flood fill over non-member cells from the padding corner.
        std::vector<std::int64_t> stack{0};
        inside_[0] = 0;
        while (!stack.empty()) {
            const auto at = stack.back();
            stack.pop_back();
            const auto x = at % width_, y = at / width_;
            const std::int64_t steps[4][2]{{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto& step : steps) {
                const auto nx = x + step[0], ny = y + step[1];
                if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) continue;
                const auto next = index(nx, ny);
                if (member[next] || !inside_[next]) continue;
                inside_[next] = 0;
                stack.push_back(static_cast<std::int64_t>(next));
            }
        }
    }

    [[nodiscard]] bool inside(std::int64_t x, std::int64_t y) const noexcept
    {
        return x >= 0 && y >= 0 && x < width_ && y < height_ && inside_[index(x, y)];
    }
    [[nodiscard]] std::int64_t width() const noexcept { return width_; }
    [[nodiscard]] std::int64_t height() const noexcept { return height_; }
    [[nodiscard]] std::int64_t originColumn() const noexcept { return originColumn_; }
    [[nodiscard]] std::int64_t originRow() const noexcept { return originRow_; }

private:
    [[nodiscard]] std::size_t index(std::int64_t x, std::int64_t y) const noexcept
    {
        return static_cast<std::size_t>(y * width_ + x);
    }

    std::int64_t originColumn_, originRow_, width_, height_;
    std::vector<std::uint8_t> inside_;
};

// Traces the outer outline counterclockwise (+X right, +Y up: inside on the
// left). Filling holes removes every pinch vertex, so each outline vertex has one
// outgoing edge and the trace is one simple loop; anything else returns empty.
[[nodiscard]] std::vector<Vertex> traceOutline(const LocalRaster& raster)
{
    const auto vertexWidth = raster.width() + 1;
    const auto key = [vertexWidth](Vertex v) { return static_cast<std::size_t>(v.y * vertexWidth + v.x); };
    std::vector<std::int64_t> next(static_cast<std::size_t>(vertexWidth * (raster.height() + 1)), -1);
    std::size_t edges = 0;
    std::optional<Vertex> start;
    const auto add = [&](Vertex from, Vertex to) {
        auto& slot = next[key(from)];
        if (slot != -1) return false;
        slot = static_cast<std::int64_t>(key(to));
        ++edges;
        if (!start) start = from;
        return true;
    };
    for (std::int64_t y = 0; y < raster.height(); ++y) {
        for (std::int64_t x = 0; x < raster.width(); ++x) {
            if (!raster.inside(x, y)) continue;
            if (!raster.inside(x, y - 1) && !add({x, y}, {x + 1, y})) return {};
            if (!raster.inside(x + 1, y) && !add({x + 1, y}, {x + 1, y + 1})) return {};
            if (!raster.inside(x, y + 1) && !add({x + 1, y + 1}, {x, y + 1})) return {};
            if (!raster.inside(x - 1, y) && !add({x, y + 1}, {x, y})) return {};
        }
    }
    if (!start) return {};
    std::vector<Vertex> loop;
    auto at = *start;
    do {
        loop.push_back(at);
        const auto to = next[key(at)];
        if (to < 0 || loop.size() > edges) return {};
        at = Vertex{to % vertexWidth, to / vertexWidth};
    } while (!(at == *start));
    if (loop.size() != edges) return {};
    // Merge collinear runs: keep only vertices where the direction turns.
    std::vector<Vertex> corners;
    for (std::size_t i = 0; i < loop.size(); ++i) {
        const auto& previous = loop[(i + loop.size() - 1) % loop.size()];
        const auto& current = loop[i];
        const auto& following = loop[(i + 1) % loop.size()];
        const auto cross = (current.x - previous.x) * (following.y - current.y)
            - (current.y - previous.y) * (following.x - current.x);
        if (cross != 0) corners.push_back(current);
    }
    return corners;
}

[[nodiscard]] double cross(const WorldPoint2D& o, const WorldPoint2D& a, const WorldPoint2D& b) noexcept
{
    return (a.x.value - o.x.value) * (b.y.value - o.y.value) - (a.y.value - o.y.value) * (b.x.value - o.x.value);
}

// Andrew's monotone chain, counterclockwise, without collinear points.
[[nodiscard]] std::vector<WorldPoint2D> convexHull(std::vector<WorldPoint2D> points)
{
    std::sort(points.begin(), points.end(), [](const WorldPoint2D& a, const WorldPoint2D& b) {
        return a.x.value < b.x.value || (a.x.value == b.x.value && a.y.value < b.y.value);
    });
    points.erase(std::unique(points.begin(), points.end(),
                             [](const WorldPoint2D& a, const WorldPoint2D& b) {
                                 return a.x.value == b.x.value && a.y.value == b.y.value;
                             }),
                 points.end());
    if (points.size() < 3) return points;
    std::vector<WorldPoint2D> hull(2 * points.size());
    std::size_t k = 0;
    for (const auto& p : points) {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], p) <= 0) --k;
        hull[k++] = p;
    }
    for (std::size_t i = points.size() - 1, lower = k + 1; i > 0; --i) {
        const auto& p = points[i - 1];
        while (k >= lower && cross(hull[k - 2], hull[k - 1], p) <= 0) --k;
        hull[k++] = p;
    }
    hull.resize(k - 1);
    return hull;
}

} // namespace

std::optional<CellContourSet> deriveCellContours(const OccupancyGridLayout& layout,
                                                 const CellLayer<std::uint8_t>& cells)
{
    if (!cells.matches(layout)) return std::nullopt;
    const auto& values = cells.values();
    const auto minimum = layout.bounds().minimum();
    const auto maximum = layout.bounds().maximum();
    const double size = layout.cellSize().value;
    // Grid line to world coordinate, clipped to the bounds (partial edge cells).
    const auto worldX = [&](std::int64_t column) {
        return std::min(maximum.x.value, minimum.x.value + static_cast<double>(column) * size);
    };
    const auto worldY = [&](std::int64_t row) {
        return std::min(maximum.y.value, minimum.y.value + static_cast<double>(row) * size);
    };

    CellContourSet result;
    std::vector<std::uint8_t> visited(values.size(), 0);
    std::vector<CellId> stack;
    std::vector<CellId> neighbours;
    std::vector<GridIndex> component;
    for (std::uint32_t seed = 0; seed < values.size(); ++seed) {
        if (!values[seed] || visited[seed]) continue;
        component.clear();
        stack.assign(1, CellId{seed});
        visited[seed] = 1;
        auto minColumn = layout.columns(), minRow = layout.rows();
        std::uint32_t maxColumn = 0, maxRow = 0;
        while (!stack.empty()) {
            const auto cell = stack.back();
            stack.pop_back();
            const auto index = *layout.indexOf(cell);
            component.push_back(index);
            minColumn = std::min(minColumn, index.column);
            maxColumn = std::max(maxColumn, index.column);
            minRow = std::min(minRow, index.row);
            maxRow = std::max(maxRow, index.row);
            layout.edgeNeighbours(cell, neighbours);
            for (const auto neighbour : neighbours) {
                if (!values[neighbour.value()] || visited[neighbour.value()]) continue;
                visited[neighbour.value()] = 1;
                stack.push_back(neighbour);
            }
        }

        const WorldPoint2D boxMin{Meters{worldX(minColumn)}, Meters{worldY(minRow)}};
        const WorldPoint2D boxMax{Meters{worldX(static_cast<std::int64_t>(maxColumn) + 1)},
                                  Meters{worldY(static_cast<std::int64_t>(maxRow) + 1)}};
        const LocalRaster raster{component, minColumn, minRow, maxColumn, maxRow};
        std::vector<WorldPoint2D> outline;
        for (const auto& v : traceOutline(raster))
            outline.push_back({Meters{worldX(raster.originColumn() + v.x)}, Meters{worldY(raster.originRow() + v.y)}});

        std::optional<ObstaclePolygon> polygon;
        auto shape = ContourShape::Exact;
        if (!outline.empty() && outline.size() <= kMaxObstacleVertices)
            polygon = ObstaclePolygon::validate(outline, layout.bounds()).polygon;
        if (!polygon && !outline.empty()) {
            shape = ContourShape::ConvexHull;
            auto hull = convexHull(outline);
            if (hull.size() <= kMaxObstacleVertices) polygon = ObstaclePolygon::validate(std::move(hull), layout.bounds()).polygon;
        }
        if (!polygon) {
            shape = ContourShape::BoundingBox;
            polygon = ObstaclePolygon::validate({boxMin, {boxMax.x, boxMin.y}, boxMax, {boxMin.x, boxMax.y}},
                                                layout.bounds()).polygon;
        }
        if (!polygon) {
            ++result.unrepresentable;
            continue;
        }
        result.contours.push_back(CellContour{std::move(*polygon), shape, CellId{seed},
                                              static_cast<std::uint32_t>(component.size()), boxMin, boxMax});
    }
    return result;
}

} // namespace micro_robot
