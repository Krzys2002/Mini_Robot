#include "planning/ClearanceField.hpp"

#include "PlanningTestGeometry.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

using namespace planning_test;

// Signed table with a partial last column and row at 5 mm (boundary cells).
const WorkspaceBounds kUneven{Meters{0.1013}, Meters{0.0617}, {Meters{-0.0431}, Meters{-0.0217}}};
// Signed table that is a whole number of 5 mm cells: no boundary cells at all.
const WorkspaceBounds kWhole{Meters{0.14}, Meters{0.07}, {Meters{-0.035}, Meters{-0.02}}};

constexpr double kFive = 0.005;

std::uint64_t bruteSquared(const OccupancyGridLayout& layout, const CellLayer<std::uint8_t>& blocked, CellId cell)
{
    const GridIndex from = *layout.indexOf(cell);
    std::uint64_t best = kNoBlockedCell;
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
        if (blocked.at(CellId{value}) == 0) continue;
        const GridIndex to = *layout.indexOf(CellId{value});
        const auto dc = static_cast<std::int64_t>(from.column) - to.column;
        const auto dr = static_cast<std::int64_t>(from.row) - to.row;
        best = std::min(best, static_cast<std::uint64_t>(dc * dc + dr * dr));
    }
    return best;
}

CellLayer<std::uint8_t> randomBlocked(std::mt19937& rng, const OccupancyGridLayout& layout, double density)
{
    std::bernoulli_distribution blocked(density);
    CellLayer<std::uint8_t> layer{layout, 0};
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) layer.at(CellId{value}) = blocked(rng) ? 1 : 0;
    return layer;
}

// Exact field(c) from its definition, in long double.
long double exactField(const OccupancyGridLayout& layout, const CellLayer<std::uint8_t>& blocked, CellId cell)
{
    const std::uint64_t squared = bruteSquared(layout, blocked, cell);
    const long double size = layout.cellSize().value;
    const long double toBlocked = squared == kNoBlockedCell ? std::numeric_limits<long double>::infinity()
                                                            : size * std::sqrt(static_cast<long double>(squared));
    const GridIndex index = *layout.indexOf(cell);
    const long double x = (index.column + 0.5L) * size;
    const long double y = (index.row + 0.5L) * size;
    const long double width = layout.bounds().width().value;
    const long double height = layout.bounds().height().value;
    const long double edge = std::min({x, width - x, y, height - y});
    const long double radius = size * std::sqrt(2.0L) / 2;
    return std::min(toBlocked, std::max(0.0L, edge) + radius);
}

// 4-connected reachability over non-inflated cells.
bool reachable(const OccupancyGridLayout& layout, const CellLayer<std::uint8_t>& inflated, WorldPoint2D from,
               WorldPoint2D to)
{
    const CellId start = *layout.cellAt(from);
    const CellId goal = *layout.cellAt(to);
    if (inflated.at(start) != 0 || inflated.at(goal) != 0) return false;
    std::vector<std::uint8_t> seen(layout.cellCount(), 0);
    std::deque<CellId> open{start};
    seen[start.value()] = 1;
    std::vector<CellId> next;
    while (!open.empty()) {
        const CellId cell = open.front();
        open.pop_front();
        if (cell == goal) return true;
        layout.edgeNeighbours(cell, next);
        for (const CellId n : next) {
            if (seen[n.value()] != 0 || inflated.at(n) != 0) continue;
            seen[n.value()] = 1;
            open.push_back(n);
        }
    }
    return false;
}

TEST(ClearanceFieldTest, FootprintValidationRejectsInvalidValuesInOrder)
{
    EXPECT_FALSE(validateRobotFootprint({Meters{0.036}, Meters{0.01}}));
    EXPECT_FALSE(validateRobotFootprint({Meters{0.036}, Meters{0.0}}));
    EXPECT_EQ(validateRobotFootprint({Meters{0.0}, Meters{0.01}}), RobotFootprintError::InvalidRadius);
    EXPECT_EQ(validateRobotFootprint({Meters{-0.01}, Meters{-1.0}}), RobotFootprintError::InvalidRadius);
    EXPECT_EQ(validateRobotFootprint({Meters{std::nan("")}, Meters{0.01}}), RobotFootprintError::InvalidRadius);
    EXPECT_EQ(validateRobotFootprint({Meters{kMaxRobotRadiusMeters * 2}, Meters{0.01}}),
              RobotFootprintError::InvalidRadius);
    EXPECT_EQ(validateRobotFootprint({Meters{0.036}, Meters{-0.001}}), RobotFootprintError::InvalidSafetyMargin);
    EXPECT_EQ(validateRobotFootprint({Meters{0.036}, Meters{std::numeric_limits<double>::infinity()}}),
              RobotFootprintError::InvalidSafetyMargin);
    EXPECT_EQ(validateRobotFootprint({Meters{0.036}, Meters{kMaxSafetyMarginMeters * 2}}),
              RobotFootprintError::InvalidSafetyMargin);
    EXPECT_DOUBLE_EQ(RobotFootprint({Meters{0.036}, Meters{0.01}}).required().value, 0.046);
}

TEST(ClearanceFieldTest, SquaredDistancesMatchBruteForceExactly)
{
    std::mt19937 rng{91};
    const std::vector<WorkspaceBounds> tables{
        kUneven, kWhole,
        WorkspaceBounds{Meters{0.2}, Meters{0.004}},  // 1 row.
        WorkspaceBounds{Meters{0.004}, Meters{0.2}},  // 1 column.
        WorkspaceBounds{Meters{0.004}, Meters{0.004}}, // 1 cell.
    };
    for (const WorkspaceBounds& bounds : tables) {
        const OccupancyGridLayout layout = layoutFor(bounds, kFive);
        for (const double density : {0.0, 0.002, 0.02, 0.2, 0.7, 1.0}) {
            const CellLayer<std::uint8_t> blocked = randomBlocked(rng, layout, density);
            const CellLayer<std::uint64_t> squared = squaredCellDistances(layout, blocked);
            ASSERT_TRUE(squared.matches(layout));
            for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                ASSERT_EQ(squared.at(CellId{value}), bruteSquared(layout, blocked, CellId{value}))
                    << "cell " << value << " density " << density;
            }
        }
    }
}

TEST(ClearanceFieldTest, FieldIsRoundedDownAndWithinFloatPrecisionOfExact)
{
    std::mt19937 rng{57};
    for (const WorkspaceBounds& bounds : {kUneven, kWhole}) {
        const OccupancyGridLayout layout = layoutFor(bounds, kFive);
        for (const double density : {0.0, 0.01, 0.1}) {
            const CellLayer<std::uint8_t> blocked = randomBlocked(rng, layout, density);
            const auto field = ClearanceField::build(layout, blocked);
            ASSERT_TRUE(field);
            for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                const CellId cell{value};
                const long double exact = exactField(layout, blocked, cell);
                const long double stored = field->field().at(cell);
                ASSERT_TRUE(std::isfinite(static_cast<double>(stored)));
                ASSERT_GE(stored, 0.0L);
                ASSERT_LE(stored, exact) << "cell " << value;
                // Float keeps about 7 significant digits; the guards add 1 pm.
                ASSERT_LE(exact - stored, 1e-6L * exact + 1e-9L) << "cell " << value;
                if (blocked.at(cell) != 0) {
                    ASSERT_EQ(stored, 0.0L);
                }
            }
        }
    }
}

TEST(ClearanceFieldTest, FloatStorageNeverRoundsUp)
{
    for (const double value : {0.1, 0.3, 1.0 / 3.0, 0.0070710678118654757, 123.456}) {
        EXPECT_LE(static_cast<double>(floatAtMost(value)), value);
        EXPECT_GT(static_cast<double>(std::nextafter(floatAtMost(value), std::numeric_limits<float>::infinity())),
                  value);
    }
    EXPECT_EQ(floatAtMost(0.0), 0.0F);
    EXPECT_TRUE(std::isinf(floatAtMost(std::numeric_limits<double>::infinity())));
}

TEST(ClearanceFieldTest, WholeMultipleTableUsesAnalyticEdgesOnAllFourSides)
{
    // No boundary cells and no obstacles: the transform alone would give +inf.
    const OccupancyGridLayout layout = layoutFor(kWhole, kFive);
    std::vector<CellId> boundary;
    layout.boundaryCells(boundary);
    ASSERT_TRUE(boundary.empty());
    const ClearanceField field = fieldFor(kWhole, kFive, {});
    for (const float value : field.field().values()) ASSERT_TRUE(std::isfinite(value));

    // Dense points along and just inside each edge: g never exceeds the edge distance.
    const WorldPoint2D low = kWhole.minimum();
    const WorldPoint2D high = kWhole.maximum();
    constexpr int kSteps = 400;
    for (int i = 0; i <= kSteps; ++i) {
        const double fx = low.x.value + (high.x.value - low.x.value) * i / kSteps;
        const double fy = low.y.value + (high.y.value - low.y.value) * i / kSteps;
        for (const double inset : {0.0, 0.0004, 0.0021, 0.0049, 0.011}) {
            for (const WorldPoint2D p : {pt(low.x.value + inset, fy), pt(high.x.value - inset, fy),
                                         pt(fx, low.y.value + inset), pt(fx, high.y.value - inset)}) {
                const auto g = field.clearanceAt(p);
                ASSERT_TRUE(g);
                ASSERT_LE(g->value, edgeDistance(p, kWhole) + 1e-15);
            }
        }
    }
    // The centre of the 14 x 7 cell table stays well clear of every edge.
    EXPECT_GT(field.clearanceAt(pt(0.035, 0.015))->value, 0.02);
}

TEST(ClearanceFieldTest, ConservativeAgainstTrueObstacleAndEdgeDistance)
{
    std::mt19937 rng{2026};
    for (const WorkspaceBounds& bounds : {kUneven, kWhole}) {
        for (int trial = 0; trial < 20; ++trial) {
            std::vector<ObstaclePolygon> shapes;
            std::uniform_int_distribution<int> count(0, 3);
            const int n = count(rng);
            for (int i = 0; i < n; ++i) {
                // Keep stars inside the bounds: centres away from the edges.
                const WorldPoint2D low = bounds.minimum();
                std::uniform_real_distribution<double> x(low.x.value + 0.02, bounds.maximum().x.value - 0.02);
                std::uniform_real_distribution<double> y(low.y.value + 0.02, bounds.maximum().y.value - 0.02);
                shapes.push_back(randomStar(rng, pt(x(rng), y(rng)), 0.018, bounds));
            }
            const ClearanceField field = fieldFor(bounds, kFive, shapes);
            for (int sample = 0; sample < 400; ++sample) {
                const WorldPoint2D p = randomPoint(rng, bounds);
                const auto g = field.clearanceAt(p);
                ASSERT_TRUE(g);
                ASSERT_LE(g->value, trueClearance(p, shapes, bounds) + 1e-15);
            }
        }
    }
}

TEST(ClearanceFieldTest, OutOfBoundsAndNonFiniteQueriesAreRefusedNotClamped)
{
    const ClearanceField field = fieldFor(kUneven, kFive, {});
    const WorldPoint2D low = kUneven.minimum();
    const WorldPoint2D high = kUneven.maximum();
    EXPECT_FALSE(field.clearanceAt(pt(low.x.value - 1e-9, 0.0)));
    EXPECT_FALSE(field.clearanceAt(pt(high.x.value + 1e-9, 0.0)));
    EXPECT_FALSE(field.clearanceAt(pt(0.0, high.y.value + 1e-9)));
    EXPECT_FALSE(field.clearanceAt(pt(std::nan(""), 0.0)));
    EXPECT_FALSE(field.clearanceAt(pt(0.0, std::numeric_limits<double>::infinity())));
    EXPECT_FALSE(field.cellClearance(CellId{static_cast<std::uint32_t>(field.layout().cellCount())}));
    // The closed maximum corner still belongs to the grid.
    EXPECT_TRUE(field.clearanceAt(high));
}

TEST(ClearanceFieldTest, LayerFromAnotherLayoutIsRejected)
{
    const OccupancyGridLayout layout = layoutFor(kUneven, kFive);
    const OccupancyGridLayout other = layoutFor(kUneven, 0.01);
    const CellLayer<std::uint8_t> foreign{other, 0};
    EXPECT_FALSE(ClearanceField::build(layout, foreign));
    EXPECT_THROW(static_cast<void>(squaredCellDistances(layout, foreign)), std::invalid_argument);
}

TEST(ClearanceFieldTest, InflationMatchesConfigurationWithinTheStatedBound)
{
    std::mt19937 rng{404};
    const std::vector<RobotFootprint> footprints{
        {Meters{0.004}, Meters{0.0}}, {Meters{0.01}, Meters{0.002}}, {Meters{0.018}, Meters{0.005}}};
    for (const WorkspaceBounds& bounds : {kUneven, kWhole}) {
        for (int trial = 0; trial < 8; ++trial) {
            std::vector<ObstaclePolygon> shapes;
            const WorldPoint2D low = bounds.minimum();
            std::uniform_real_distribution<double> x(low.x.value + 0.02, bounds.maximum().x.value - 0.02);
            std::uniform_real_distribution<double> y(low.y.value + 0.02, bounds.maximum().y.value - 0.02);
            shapes.push_back(randomStar(rng, pt(x(rng), y(rng)), 0.015, bounds));
            const ClearanceField field = fieldFor(bounds, kFive, shapes);
            const OccupancyGridLayout& layout = field.layout();
            for (const RobotFootprint& footprint : footprints) {
                const CellLayer<std::uint8_t> inflated = field.inflate(footprint);
                ASSERT_TRUE(inflated.matches(layout));
                const double required = footprint.required().value;
                const double overreach = field.inflationOverreach().value;
                for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                    const CellId cell{value};
                    const WorldPoint2D centre = *layout.centre(cell);
                    const double distance = trueClearance(centre, shapes, bounds);
                    // Never under-inflated: a centre closer than required is blocked.
                    if (distance < required) {
                        ASSERT_EQ(inflated.at(cell), 1) << "cell " << value;
                    }
                    // Over-inflation stays within the named overreach (3R), up to
                    // the float storage of the field (well below 1e-7 m here).
                    if (distance > required + overreach + 1e-7) {
                        ASSERT_EQ(inflated.at(cell), 0) << "cell " << value;
                    }
                }
            }
        }
    }
}

TEST(ClearanceFieldTest, RectangleCornerUsesEuclideanNotChessboardDistance)
{
    // A 5 mm-aligned square obstacle; cells diagonal to its corner are farther
    // than cells beside its faces at the same column/row offset.
    const WorkspaceBounds bounds{Meters{0.2}, Meters{0.2}};
    const std::vector<ObstaclePolygon> shapes{rectangle(0.08, 0.08, 0.12, 0.12, bounds)};
    const ClearanceField field = fieldFor(bounds, kFive, shapes);
    const RobotFootprint footprint{Meters{0.02}, Meters{0.0}};
    const CellLayer<std::uint8_t> inflated = field.inflate(footprint);
    const OccupancyGridLayout& layout = field.layout();
    // Face: centre 17.5 mm right of the right face is inflated.
    EXPECT_EQ(inflated.at(*layout.cellAt(pt(0.1375, 0.1025))), 1);
    // Corner: centre (32.5, 32.5) mm diagonally off the corner is 46 mm away;
    // that is beyond 20 mm + 3R (30.6 mm), so it must be free.
    EXPECT_EQ(inflated.at(*layout.cellAt(pt(0.1525, 0.1525))), 0);
    // Face at the same 32.5 mm offset is also free, and 12.5 mm is inflated.
    EXPECT_EQ(inflated.at(*layout.cellAt(pt(0.1525, 0.1025))), 0);
    EXPECT_EQ(inflated.at(*layout.cellAt(pt(0.1325, 0.1325))), 1);
}

TEST(ClearanceFieldTest, NarrowPassageClosesAndOpensPredictablyAsRadiusGrows)
{
    // A 20 mm thick wall across a 0.4 x 0.2 m table with one 60 mm gap at mid height.
    const WorkspaceBounds bounds{Meters{0.4}, Meters{0.2}};
    constexpr double kGap = 0.06;
    const std::vector<ObstaclePolygon> shapes{rectangle(0.19, 0.0, 0.21, 0.1 - kGap / 2, bounds),
                                              rectangle(0.19, 0.1 + kGap / 2, 0.21, 0.2, bounds)};
    for (const double cellSize : {kFive, 0.01}) {
        const ClearanceField field = fieldFor(bounds, cellSize, shapes);
        // A corridor of cells whose centres lie within half a cell of the gap's
        // midline stays free once the gap exceeds 2 * required by the bound below.
        const double openingBound = 2 * field.inflationOverreach().value + cellSize;
        const WorldPoint2D left = pt(0.095, 0.1025);
        const WorldPoint2D right = pt(0.305, 0.1025);
        bool closed = false;
        for (double required = 0.002; required <= 0.05; required += 0.0005) {
            const RobotFootprint footprint{Meters{required}, Meters{0.0}};
            const bool open = reachable(field.layout(), field.inflate(footprint), left, right);
            if (2 * required > kGap) {
                EXPECT_FALSE(open) << "gap must close at required " << required;
            }
            if (2 * required + openingBound <= kGap) {
                EXPECT_TRUE(open) << "gap must open at required " << required << " cell " << cellSize;
            }
            // Monotonic: a larger footprint never reopens a closed passage.
            if (closed) {
                EXPECT_FALSE(open) << "reopened at required " << required;
            }
            closed = closed || !open;
        }
        EXPECT_TRUE(closed);
    }
}

TEST(ClearanceFieldTest, SafetyMarginAndRadiusInflateIdentically)
{
    // Only required() = radius + margin matters for the inflated grid.
    const WorkspaceBounds bounds{Meters{0.2}, Meters{0.2}};
    const ClearanceField field = fieldFor(bounds, kFive, {rectangle(0.09, 0.09, 0.11, 0.11, bounds)});
    const auto a = field.inflate({Meters{0.03}, Meters{0.0}});
    const auto b = field.inflate({Meters{0.02}, Meters{0.01}});
    EXPECT_EQ(a.values(), b.values());
    const auto smaller = field.inflate({Meters{0.02}, Meters{0.0}});
    std::size_t larger = 0;
    std::size_t fewer = 0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        larger += a.values()[i];
        fewer += smaller.values()[i];
        ASSERT_GE(a.values()[i], smaller.values()[i]); // Monotonic in required().
    }
    EXPECT_GT(larger, fewer);
}

} // namespace
} // namespace micro_robot
