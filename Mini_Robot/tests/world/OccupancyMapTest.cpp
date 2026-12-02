#include "world/OccupancyMap.hpp"
#include "world/WorldModel.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>
#include <set>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

constexpr double kCell = 0.01;
// Signed 0.1 m square: 10 x 10 whole cells of 1 cm.
const WorkspaceBounds kSquare{Meters{0.1}, Meters{0.1}, {Meters{-0.04}, Meters{-0.03}}};
// Signed table with partial last column and row at 5 mm: 21 x 13 cells.
const WorkspaceBounds kUneven{Meters{0.1013}, Meters{0.0617}, {Meters{-0.0431}, Meters{-0.0217}}};

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

OccupancyGridLayout build(const WorkspaceBounds& bounds, double cellSize)
{
    auto result = OccupancyGridLayout::create(bounds, GridSpec{Meters{cellSize}, GridConnectivity::Eight});
    if (!result) throw std::logic_error("test layout rejected");
    return *result.layout;
}

ObstaclePolygon polygon(std::vector<WorldPoint2D> vertices, const WorkspaceBounds& bounds)
{
    auto result = ObstaclePolygon::validate(std::move(vertices), bounds);
    if (!result) throw std::logic_error("test polygon rejected");
    return *result.polygon;
}

// World point at (column, row) in cell units, computed as a caller would.
WorldPoint2D at(const OccupancyGridLayout& layout, double column, double row)
{
    const double size = layout.cellSize().value;
    return pt(layout.bounds().minimum().x.value + column * size, layout.bounds().minimum().y.value + row * size);
}

std::vector<WorldPoint2D> cellRectangle(const OccupancyGridLayout& layout, double c0, double r0, double c1, double r1)
{
    return {at(layout, c0, r0), at(layout, c1, r0), at(layout, c1, r1), at(layout, c0, r1)};
}

CellId cellOf(const OccupancyGridLayout& layout, std::uint32_t column, std::uint32_t row)
{
    return layout.cellAt(GridIndex{column, row}).value();
}

std::set<CellId> covered(const OccupancyGridLayout& layout, const ObstaclePolygon& shape)
{
    std::vector<CellId> cells;
    EXPECT_TRUE(layout.coverPolygon(shape, cells));
    EXPECT_TRUE(std::is_sorted(cells.begin(), cells.end()));
    EXPECT_TRUE(std::adjacent_find(cells.begin(), cells.end()) == cells.end());
    return {cells.begin(), cells.end()};
}

std::set<CellId> block(const OccupancyGridLayout& layout, std::uint32_t c0, std::uint32_t r0, std::uint32_t c1,
                       std::uint32_t r1)
{
    std::set<CellId> cells;
    for (std::uint32_t row = r0; row <= r1; ++row) {
        for (std::uint32_t column = c0; column <= c1; ++column) cells.insert(cellOf(layout, column, row));
    }
    return cells;
}

struct Vec {
    double x, y;
};

std::vector<Vec> inCells(const OccupancyGridLayout& layout, const ObstaclePolygon& shape)
{
    std::vector<Vec> points;
    for (const WorldPoint2D& v : shape.vertices()) {
        points.push_back({(v.x.value - layout.bounds().minimum().x.value) / layout.cellSize().value,
                          (v.y.value - layout.bounds().minimum().y.value) / layout.cellSize().value});
    }
    return points;
}

bool segmentTouchesBox(Vec a, Vec b, double x0, double x1, double y0, double y1)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    double t0 = 0;
    double t1 = 1;
    const auto clip = [&](double p, double q) {
        if (p == 0) return q >= 0;
        const double r = q / p;
        if (p < 0) {
            if (r > t1) return false;
            t0 = std::max(t0, r);
        } else {
            if (r < t0) return false;
            t1 = std::min(t1, r);
        }
        return true;
    };
    return clip(-dx, a.x - x0) && clip(dx, x1 - a.x) && clip(-dy, a.y - y0) && clip(dy, y1 - a.y);
}

bool insidePolygon(const std::vector<Vec>& points, Vec p)
{
    bool inside = false;
    for (std::size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
        if ((points[i].y > p.y) != (points[j].y > p.y)
            && p.x < points[j].x + (p.y - points[j].y) * (points[i].x - points[j].x) / (points[i].y - points[j].y)) {
            inside = !inside;
        }
    }
    return inside;
}

// Independent reference: a closed cell box (grown by margin cells) overlaps the
// closed polygon iff an edge touches it, a vertex lies in it or its centre lies
// inside the polygon.
bool overlaps(const OccupancyGridLayout& layout, CellId cell, const std::vector<Vec>& points, double margin)
{
    const GridIndex index = layout.indexOf(cell).value();
    const double x0 = index.column - margin;
    const double x1 = index.column + 1 + margin;
    const double y0 = index.row - margin;
    const double y1 = index.row + 1 + margin;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (segmentTouchesBox(points[i], points[(i + 1) % points.size()], x0, x1, y0, y1)) return true;
    }
    return insidePolygon(points, {index.column + 0.5, index.row + 0.5});
}

void expectConservativeCover(const OccupancyGridLayout& layout, const ObstaclePolygon& shape)
{
    constexpr double kReferenceMarginCells = 1e-6;
    const std::set<CellId> cells = covered(layout, shape);
    const std::vector<Vec> points = inCells(layout, shape);
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
        const CellId cell{value};
        if (overlaps(layout, cell, points, 0.0)) {
            EXPECT_TRUE(cells.contains(cell)) << "missing cell " << value;
        }
        if (cells.contains(cell)) {
            EXPECT_TRUE(overlaps(layout, cell, points, kReferenceMarginCells)) << "spurious cell " << value;
        }
    }
}

// std::mt19937 output is standardized; distributions are not.
class PortableRandom {
public:
    explicit PortableRandom(std::uint32_t seed) : engine_(seed) {}
    double unit() { return static_cast<double>(engine_()) / 4294967296.0; }

private:
    std::mt19937 engine_;
};

TEST(OccupancyGridCoverTest, TouchingEdgesOccupyCellsOnBothSides)
{
    const auto layout = build(kSquare, kCell);
    // Rectangle exactly on grid lines x 2..5, y 2..4: every closed box it touches.
    const auto shape = polygon(cellRectangle(layout, 2, 2, 5, 4), kSquare);
    EXPECT_EQ(covered(layout, shape), block(layout, 1, 1, 5, 4));
    expectConservativeCover(layout, shape);
}

TEST(OccupancyGridCoverTest, SubCellSliversOccupyEveryCellTheyCross)
{
    const auto layout = build(kSquare, kCell);
    // 0.5 mm-wide sliver inside one 1 cm cell (4 mm², above the 1 mm² minimum).
    const auto inside = polygon(cellRectangle(layout, 4.2, 6.1, 4.25, 6.9), kSquare);
    EXPECT_EQ(covered(layout, inside), (std::set<CellId>{cellOf(layout, 4, 6)}));

    // Long thin diagonal sliver across many cells, thinner than any cell.
    const auto across = polygon({at(layout, 0.5, 0.5), at(layout, 9.5, 8.3), at(layout, 9.5, 8.31)}, kSquare);
    const std::set<CellId> cells = covered(layout, across);
    for (int i = 0; i <= 64; ++i) {
        const double t = i / 64.0;
        EXPECT_TRUE(cells.contains(layout.cellAt(at(layout, 0.5 + 9.0 * t, 0.5 + 7.8 * t)).value()));
    }
    expectConservativeCover(layout, inside);
    expectConservativeCover(layout, across);
}

TEST(OccupancyGridCoverTest, ConcaveNotchesStayFreeWhereNoEdgeTouches)
{
    const auto layout = build(kSquare, kCell);
    // U shape: outer x 1..7, y 1..6 with a notch x 3..6 from y 3 open at the top.
    const auto shape = polygon({at(layout, 1, 1), at(layout, 7, 1), at(layout, 7, 6), at(layout, 6, 6),
                                at(layout, 6, 3), at(layout, 3, 3), at(layout, 3, 6), at(layout, 1, 6)},
                               kSquare);
    const std::set<CellId> cells = covered(layout, shape);
    EXPECT_FALSE(cells.contains(cellOf(layout, 4, 4)));
    EXPECT_FALSE(cells.contains(cellOf(layout, 4, 5)));
    EXPECT_FALSE(cells.contains(cellOf(layout, 4, 6)));
    EXPECT_TRUE(cells.contains(cellOf(layout, 4, 3)));  // Touches the notch floor.
    EXPECT_TRUE(cells.contains(cellOf(layout, 3, 5)));  // Touches the notch wall.
    EXPECT_TRUE(cells.contains(cellOf(layout, 1, 2)));  // Interior of an arm.
    EXPECT_TRUE(cells.contains(cellOf(layout, 0, 0)));  // Touches the outer corner.
    expectConservativeCover(layout, shape);
}

TEST(OccupancyGridCoverTest, MatchesAReferenceOnRandomConvexAndConcavePolygons)
{
    for (const WorkspaceBounds& bounds : {kUneven, kSquare}) {
        const auto layout = build(bounds, 0.005);
        PortableRandom random{90};
        int checked = 0;
        for (int sample = 0; sample < 300; ++sample) {
            // Star-shaped polygons (simple, often concave) of every size from
            // sub-cell slivers to most of the table, kept inside the bounds.
            const double cx = 0.1 + 0.8 * random.unit();
            const double cy = 0.1 + 0.8 * random.unit();
            const double scale = sample % 3 == 0 ? 0.02 : 0.25;
            const int count = 3 + static_cast<int>(random.unit() * 9);
            std::vector<WorldPoint2D> vertices;
            for (int i = 0; i < count; ++i) {
                const double angle = 2 * std::numbers::pi * (i + 0.8 * random.unit()) / count;
                const double radius = scale * (0.05 + random.unit());
                const double u = std::clamp(cx + radius * std::cos(angle), 0.0, 1.0);
                const double v = std::clamp(cy + radius * std::sin(angle), 0.0, 1.0);
                vertices.push_back(pt(bounds.minimum().x.value + u * bounds.width().value,
                                      bounds.minimum().y.value + v * bounds.height().value));
            }
            const auto shape = ObstaclePolygon::validate(vertices, bounds);
            if (!shape) continue;
            ++checked;
            expectConservativeCover(layout, *shape.polygon);
        }
        EXPECT_GT(checked, 100) << "too few valid random polygons";
    }
}

TEST(OccupancyGridCoverTest, RejectsPolygonsOutsideTheLayoutBounds)
{
    const WorkspaceBounds larger{Meters{1.0}, Meters{1.0}, {Meters{-0.5}, Meters{-0.5}}};
    const auto layout = build(kSquare, kCell);
    const auto shape = polygon({pt(0.0, 0.0), pt(0.3, 0.0), pt(0.3, 0.3)}, larger);
    std::vector<CellId> cells{CellId{1}};
    EXPECT_FALSE(layout.coverPolygon(shape, cells));
    EXPECT_TRUE(cells.empty());
}

TEST(OccupancyGridBoundaryTest, IdentifiesOnlyPartialCellsPastTheMaximumEdges)
{
    std::vector<CellId> cells{CellId{3}};
    // Whole multiples, including IEEE-754 inexact ones, have no partial cells.
    for (const WorkspaceBounds& bounds :
         {kSquare, WorkspaceBounds{Meters{0.14}, Meters{0.7}, {Meters{-0.37}, Meters{-0.21}}},
          WorkspaceBounds{Meters{0.3}, Meters{0.6}}}) {
        build(bounds, bounds == kSquare ? kCell : 0.005).boundaryCells(cells);
        EXPECT_TRUE(cells.empty());
    }

    // Both axes partial: last column and last row, each cell once.
    const auto uneven = build(kUneven, 0.005);
    uneven.boundaryCells(cells);
    EXPECT_TRUE(std::is_sorted(cells.begin(), cells.end()));
    EXPECT_EQ(cells.size(), uneven.columns() + uneven.rows() - 1);
    for (const CellId cell : cells) {
        const GridIndex index = uneven.indexOf(cell).value();
        EXPECT_TRUE(index.column == uneven.columns() - 1 || index.row == uneven.rows() - 1);
    }

    // Only X partial: the last column.
    const auto wide = build(WorkspaceBounds{Meters{0.105}, Meters{0.1}}, kCell);
    wide.boundaryCells(cells);
    ASSERT_EQ(cells.size(), wide.rows());
    for (const CellId cell : cells) EXPECT_EQ(wide.indexOf(cell)->column, wide.columns() - 1);

    // A cell larger than the workspace is itself partial.
    build(WorkspaceBounds{Meters{0.01}, Meters{0.02}}, 0.5).boundaryCells(cells);
    EXPECT_EQ(cells, (std::vector<CellId>{CellId{0}}));
}

TEST(OccupancyMapTest, ManualMapsClassifyBoundaryAndObstacleCellsWithoutUnknown)
{
    WorldModel world;
    world.setWorkspaceFrame(kUneven, "occupancy-frame");
    const auto layout = build(kUneven, 0.005);
    // Rectangle from cell (2, 2) to (6, 5) on grid lines, and a triangle reaching
    // the partial last column.
    ASSERT_TRUE(world.addObstacle(cellRectangle(layout, 2, 2, 6, 5)));
    ASSERT_TRUE(world.addObstacle({at(layout, 15.2, 8.2), pt(kUneven.maximum().x.value, at(layout, 0, 8.2).y.value),
                                   pt(kUneven.maximum().x.value, at(layout, 0, 11.2).y.value)}));
    const WorldSnapshot snapshot = world.snapshot();

    const auto built = OccupancyMap::build(snapshot.obstacles, GridSpec{Meters{0.005}, GridConnectivity::Eight});
    ASSERT_TRUE(built);
    const OccupancyMap& map = *built.map;
    EXPECT_EQ(map.frameId(), "occupancy-frame");
    EXPECT_EQ(map.obstacleRevision(), snapshot.obstacles.revision);
    EXPECT_EQ(map.layout().key(), layout.key());
    EXPECT_TRUE(map.classes().matches(layout));
    EXPECT_TRUE(map.provenance().matches(layout));

    std::vector<CellId> boundary;
    layout.boundaryCells(boundary);
    EXPECT_EQ(map.boundaryCells(), boundary.size());
    EXPECT_EQ(map.unknownCells(), 0U);
    std::size_t occupied = 0;
    std::size_t both = 0;
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
        const CellId cell{value};
        const std::uint8_t mask = map.provenance().at(cell);
        const CellClass cellClass = map.classes().at(cell);
        EXPECT_NE(cellClass, CellClass::Unknown);
        EXPECT_EQ(cellClass == CellClass::Occupied, mask != provenanceBit(CellProvenance::None));
        occupied += cellClass == CellClass::Occupied;
        both += hasProvenance(mask, CellProvenance::Boundary) && hasProvenance(mask, CellProvenance::Manual);
    }
    EXPECT_EQ(map.occupiedCells(), occupied);
    EXPECT_GT(both, 0U); // The triangle reaches into the partial last column.

    for (std::uint32_t row = 1; row <= 5; ++row) {
        for (std::uint32_t column = 1; column <= 6; ++column) {
            EXPECT_EQ(map.provenance().at(cellOf(layout, column, row)), provenanceBit(CellProvenance::Manual));
        }
    }
    EXPECT_EQ(map.classAt(at(layout, 4, 4)), CellClass::Occupied);
    EXPECT_EQ(map.classAt(at(layout, 10.5, 2.5)), CellClass::Free);
    EXPECT_EQ(map.classAt(kUneven.maximum()), CellClass::Occupied); // Partial boundary cell.
    EXPECT_FALSE(map.classAt(pt(kUneven.maximum().x.value + 0.001, 0.0)));
}

TEST(OccupancyMapTest, EmptyMapsOnWholeCellTablesAreAllFree)
{
    const ObstacleFrame frame{"empty", kSquare};
    const auto built = OccupancyMap::build(frame, {}, 7, GridSpec{Meters{kCell}, GridConnectivity::Four});
    ASSERT_TRUE(built);
    EXPECT_EQ(built.map->occupiedCells(), 0U);
    EXPECT_EQ(built.map->boundaryCells(), 0U);
    EXPECT_EQ(built.map->unknownCells(), 0U);
    EXPECT_EQ(built.map->obstacleRevision(), 7U);
    EXPECT_TRUE(std::all_of(built.map->classes().values().begin(), built.map->classes().values().end(),
                            [](CellClass c) { return c == CellClass::Free; }));
}

TEST(OccupancyMapTest, RejectsMissingFramesInvalidSpecsAndForeignPolygons)
{
    const ObstacleSet unbound{};
    const auto noFrame = OccupancyMap::build(unbound, GridSpec{});
    EXPECT_FALSE(noFrame);
    EXPECT_EQ(noFrame.error, OccupancyMapError::NoObstacleFrame);

    const ObstacleFrame frame{"frame", kSquare};
    const auto badSpec = OccupancyMap::build(frame, {}, 1, GridSpec{Meters{0.0}, GridConnectivity::Eight});
    EXPECT_EQ(badSpec.error, OccupancyMapError::InvalidLayout);
    EXPECT_EQ(badSpec.layoutError, GridLayoutError::CellSizeOutOfRange);

    const WorkspaceBounds larger{Meters{1.0}, Meters{1.0}, {Meters{-0.5}, Meters{-0.5}}};
    const std::map<ObstacleId, Obstacle> foreign{
        {ObstacleId{1}, Obstacle{ObstacleId{1}, polygon({pt(0.0, 0.0), pt(0.3, 0.0), pt(0.3, 0.3)}, larger)}}};
    const auto outside = OccupancyMap::build(frame, foreign, 1, GridSpec{});
    EXPECT_EQ(outside.error, OccupancyMapError::ObstacleOutsideBounds);
}

} // namespace
} // namespace micro_robot
