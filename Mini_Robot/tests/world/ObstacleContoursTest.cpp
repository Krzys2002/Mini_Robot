#include "world/ObstacleContours.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <utility>

namespace micro_robot {
namespace {

constexpr double kCell = 0.01;

OccupancyGridLayout layoutOf(double width, double height, double cell = kCell)
{
    return *OccupancyGridLayout::create(WorkspaceBounds{Meters{width}, Meters{height}}, GridSpec{Meters{cell}}).layout;
}

CellLayer<std::uint8_t> cellsOf(const OccupancyGridLayout& layout,
                                std::initializer_list<std::pair<std::uint32_t, std::uint32_t>> indices)
{
    CellLayer<std::uint8_t> cells{layout};
    for (const auto& [column, row] : indices) cells.at(*layout.cellAt(GridIndex{column, row})) = 1;
    return cells;
}

// Crossing-number test; the probe points used here never lie on an edge.
bool strictlyInside(const ObstaclePolygon& polygon, WorldPoint2D p)
{
    const auto& v = polygon.vertices();
    bool inside = false;
    for (std::size_t i = 0, j = v.size() - 1; i < v.size(); j = i++) {
        const double xi = v[i].x.value, yi = v[i].y.value, xj = v[j].x.value, yj = v[j].y.value;
        if ((yi > p.y.value) != (yj > p.y.value)
            && p.x.value < (xj - xi) * (p.y.value - yi) / (yj - yi) + xi)
            inside = !inside;
    }
    return inside;
}

void expectEncloses(const OccupancyGridLayout& layout, const CellLayer<std::uint8_t>& cells,
                    const CellContourSet& set)
{
    const auto& bounds = layout.bounds();
    for (const auto& contour : set.contours) {
        for (const auto& vertex : contour.polygon.vertices()) EXPECT_TRUE(bounds.contains(vertex));
        EXPECT_GT(contour.polygon.areaSquareMeters(), 0.0);
    }
    // Every set cell lies in exactly one contour: its in-bounds centre region is inside.
    for (std::uint32_t id = 0; id < layout.cellCount(); ++id) {
        if (!cells.values()[id]) continue;
        const auto index = *layout.indexOf(CellId{id});
        const double x0 = bounds.minimum().x.value + index.column * kCell;
        const double y0 = bounds.minimum().y.value + index.row * kCell;
        const double x1 = std::min(bounds.maximum().x.value, x0 + kCell);
        const double y1 = std::min(bounds.maximum().y.value, y0 + kCell);
        const WorldPoint2D probe{Meters{(x0 + x1) / 2}, Meters{(y0 + y1) / 2}};
        std::size_t containing = 0;
        for (const auto& contour : set.contours) {
            if (strictlyInside(contour.polygon, probe)) {
                ++containing;
                EXPECT_LE(contour.boxMin.x.value, x0 + 1e-12);
                EXPECT_LE(contour.boxMin.y.value, y0 + 1e-12);
                EXPECT_GE(contour.boxMax.x.value, x1 - 1e-12);
                EXPECT_GE(contour.boxMax.y.value, y1 - 1e-12);
            }
        }
        EXPECT_GE(containing, 1U) << "cell " << id << " is not enclosed";
    }
}

TEST(ObstacleContoursTest, SingleCellIsACounterclockwiseSquare)
{
    const auto layout = layoutOf(0.1, 0.1);
    const auto cells = cellsOf(layout, {{3, 2}});
    const auto set = deriveCellContours(layout, cells);
    ASSERT_TRUE(set);
    ASSERT_EQ(set->contours.size(), 1U);
    const auto& contour = set->contours.front();
    EXPECT_EQ(contour.shape, ContourShape::Exact);
    EXPECT_EQ(contour.cellCount, 1U);
    EXPECT_EQ(contour.firstCell, *layout.cellAt(GridIndex{3, 2}));
    ASSERT_EQ(contour.polygon.vertices().size(), 4U);
    EXPECT_NEAR(contour.polygon.areaSquareMeters(), kCell * kCell, 1e-15);
    // The trace starts at the lower-left corner and runs counterclockwise.
    EXPECT_NEAR(contour.polygon.vertices()[0].x.value, 0.03, 1e-12);
    EXPECT_NEAR(contour.polygon.vertices()[0].y.value, 0.02, 1e-12);
    EXPECT_NEAR(contour.polygon.vertices()[1].x.value, 0.04, 1e-12);
    EXPECT_NEAR(contour.polygon.vertices()[1].y.value, 0.02, 1e-12);
    EXPECT_NEAR(contour.boxMax.x.value, 0.04, 1e-12);
    EXPECT_NEAR(contour.boxMax.y.value, 0.03, 1e-12);
}

TEST(ObstacleContoursTest, MergesCollinearEdgesOfAnLShape)
{
    const auto layout = layoutOf(0.1, 0.1);
    const auto cells = cellsOf(layout, {{1, 1}, {2, 1}, {3, 1}, {1, 2}, {1, 3}});
    const auto set = deriveCellContours(layout, cells);
    ASSERT_EQ(set->contours.size(), 1U);
    EXPECT_EQ(set->contours[0].polygon.vertices().size(), 6U);
    EXPECT_NEAR(set->contours[0].polygon.areaSquareMeters(), 5 * kCell * kCell, 1e-15);
    expectEncloses(layout, cells, *set);
}

TEST(ObstacleContoursTest, FillsHolesAndSeparatesDiagonalNeighbours)
{
    const auto layout = layoutOf(0.1, 0.1);
    // A 3 x 3 ring and, separately, two cells touching only at a corner.
    const auto cells = cellsOf(layout, {{0, 0}, {1, 0}, {2, 0}, {0, 1}, {2, 1}, {0, 2}, {1, 2}, {2, 2},
                                        {6, 6}, {7, 7}});
    const auto set = deriveCellContours(layout, cells);
    ASSERT_EQ(set->contours.size(), 3U);
    EXPECT_EQ(set->contours[0].cellCount, 8U);
    EXPECT_EQ(set->contours[0].polygon.vertices().size(), 4U);
    EXPECT_NEAR(set->contours[0].polygon.areaSquareMeters(), 9 * kCell * kCell, 1e-15);
    EXPECT_EQ(set->contours[1].cellCount, 1U);
    EXPECT_EQ(set->contours[2].cellCount, 1U);
    EXPECT_LT(set->contours[1].firstCell, set->contours[2].firstCell);
    expectEncloses(layout, cells, *set);
}

TEST(ObstacleContoursTest, DiagonalPinchStaysASimplePolygon)
{
    const auto layout = layoutOf(0.1, 0.1);
    // Cells (1,1) and (2,2) touch diagonally and are also joined around the
    // left and top; the enclosed cell (1,2) would make the outline pinch.
    const auto cells = cellsOf(layout, {{1, 1}, {0, 1}, {0, 2}, {0, 3}, {1, 3}, {2, 3}, {2, 2}});
    const auto set = deriveCellContours(layout, cells);
    ASSERT_EQ(set->contours.size(), 1U);
    EXPECT_EQ(set->contours[0].shape, ContourShape::Exact);
    EXPECT_EQ(set->contours[0].cellCount, 7U);
    EXPECT_NEAR(set->contours[0].polygon.areaSquareMeters(), 8 * kCell * kCell, 1e-15);
    expectEncloses(layout, cells, *set);
}

TEST(ObstacleContoursTest, ClipsPartialBoundaryCellsToTheWorkspace)
{
    // 0.095 m wide: the tenth column is a partial cell ending at the bounds.
    const auto layout = layoutOf(0.095, 0.1);
    ASSERT_EQ(layout.columns(), 10U);
    const auto cells = cellsOf(layout, {{8, 9}, {9, 9}});
    const auto set = deriveCellContours(layout, cells);
    ASSERT_EQ(set->contours.size(), 1U);
    const auto& contour = set->contours[0];
    EXPECT_DOUBLE_EQ(contour.boxMax.x.value, 0.095);
    EXPECT_DOUBLE_EQ(contour.boxMax.y.value, 0.1);
    EXPECT_NEAR(contour.polygon.areaSquareMeters(), 0.015 * 0.01, 1e-12);
    expectEncloses(layout, cells, *set);
}

TEST(ObstacleContoursTest, FallsBackToAConvexHullBeyondTheVertexLimit)
{
    // A comb: a full base row with a tooth on every other column needs about
    // 4 vertices per tooth, beyond kMaxObstacleVertices.
    const auto layout = layoutOf(2.0, 0.03);
    CellLayer<std::uint8_t> cells{layout};
    for (std::uint32_t column = 0; column < layout.columns(); ++column) {
        cells.at(*layout.cellAt(GridIndex{column, 0})) = 1;
        if (column % 2 == 0) cells.at(*layout.cellAt(GridIndex{column, 1})) = 1;
    }
    const auto set = deriveCellContours(layout, cells);
    ASSERT_EQ(set->contours.size(), 1U);
    EXPECT_EQ(set->contours[0].shape, ContourShape::ConvexHull);
    EXPECT_LE(set->contours[0].polygon.vertices().size(), kMaxObstacleVertices);
    expectEncloses(layout, cells, *set);
}

TEST(ObstacleContoursTest, RandomFixturesAreEnclosedByValidPolygons)
{
    const auto layout = layoutOf(0.3, 0.25);
    std::mt19937 random{94};
    std::bernoulli_distribution occupied{0.45};
    for (int trial = 0; trial < 20; ++trial) {
        CellLayer<std::uint8_t> cells{layout};
        for (std::uint32_t id = 0; id < layout.cellCount(); ++id) cells.at(CellId{id}) = occupied(random) ? 1 : 0;
        const auto set = deriveCellContours(layout, cells);
        ASSERT_TRUE(set);
        EXPECT_EQ(set->unrepresentable, 0U);
        std::size_t total = 0;
        for (const auto& contour : set->contours) total += contour.cellCount;
        EXPECT_EQ(total, static_cast<std::size_t>(std::count(cells.values().begin(), cells.values().end(), 1)));
        expectEncloses(layout, cells, *set);
    }
}

TEST(ObstacleContoursTest, RejectsLayersOfAnotherLayoutAndHandlesEmptyLayers)
{
    const auto layout = layoutOf(0.1, 0.1);
    const auto other = layoutOf(0.2, 0.1);
    EXPECT_FALSE(deriveCellContours(layout, CellLayer<std::uint8_t>{other}));
    const auto empty = deriveCellContours(layout, CellLayer<std::uint8_t>{layout});
    ASSERT_TRUE(empty);
    EXPECT_TRUE(empty->contours.empty());
}

} // namespace
} // namespace micro_robot
