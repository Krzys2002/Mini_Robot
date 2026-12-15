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

// Closed box of a cell relative to the bounds minimum, in long double.
struct RefBox {
    long double x0, y0, x1, y1;
};

RefBox refBox(const OccupancyGridLayout& layout, CellId cell)
{
    const GridIndex index = *layout.indexOf(cell);
    const long double size = layout.cellSize().value;
    return {index.column * size, index.row * size, (index.column + 1.0L) * size, (index.row + 1.0L) * size};
}

long double refEdge(const OccupancyGridLayout& layout, const RefBox& box)
{
    const long double width = layout.bounds().width().value;
    const long double height = layout.bounds().height().value;
    return std::max(0.0L, std::min({box.x0, width - box.x1, box.y0, height - box.y1}));
}

// Exact field(c) for solid blocking cells, by brute force over every blocking
// box, in long double.
long double exactField(const OccupancyGridLayout& layout, const CellLayer<std::uint8_t>& blocked, CellId cell)
{
    if (blocked.at(cell) != 0) return 0.0L;
    const GridIndex from = *layout.indexOf(cell);
    long double best = refEdge(layout, refBox(layout, cell));
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
        if (blocked.at(CellId{value}) == 0) continue;
        const GridIndex to = *layout.indexOf(CellId{value});
        const long double gx = std::max(0.0L, std::abs(static_cast<long double>(from.column) - to.column) - 1);
        const long double gy = std::max(0.0L, std::abs(static_cast<long double>(from.row) - to.row) - 1);
        best = std::min(best, layout.cellSize().value * std::sqrt(gx * gx + gy * gy));
    }
    return best;
}

long double refPointToBox(long double x, long double y, const RefBox& box)
{
    const long double dx = std::max({box.x0 - x, 0.0L, x - box.x1});
    const long double dy = std::max({box.y0 - y, 0.0L, y - box.y1});
    return std::sqrt(dx * dx + dy * dy);
}

long double refPointToSegment(long double x, long double y, long double ax, long double ay, long double bx,
                              long double by)
{
    const long double dx = bx - ax;
    const long double dy = by - ay;
    const long double lengthSquared = dx * dx + dy * dy;
    long double t = 0.0L;
    if (lengthSquared > 0.0L) t = std::clamp(((x - ax) * dx + (y - ay) * dy) / lengthSquared, 0.0L, 1.0L);
    const long double ex = x - (ax + t * dx);
    const long double ey = y - (ay + t * dy);
    return std::sqrt(ex * ex + ey * ey);
}

// Exact distance from a box to a polygon it does not overlap: the smallest
// vertex-to-box or corner-to-edge distance, brute force over every vertex and edge.
long double refBoxToPolygon(const OccupancyGridLayout& layout, const RefBox& box, const ObstaclePolygon& shape)
{
    const WorldPoint2D origin = layout.bounds().minimum();
    const auto& v = shape.vertices();
    long double best = std::numeric_limits<long double>::infinity();
    for (std::size_t i = 0; i < v.size(); ++i) {
        const long double ax = static_cast<long double>(v[i].x.value) - origin.x.value;
        const long double ay = static_cast<long double>(v[i].y.value) - origin.y.value;
        const long double bx = static_cast<long double>(v[(i + 1) % v.size()].x.value) - origin.x.value;
        const long double by = static_cast<long double>(v[(i + 1) % v.size()].y.value) - origin.y.value;
        best = std::min(best, refPointToBox(ax, ay, box));
        for (const long double x : {box.x0, box.x1}) {
            for (const long double y : {box.y0, box.y1}) best = std::min(best, refPointToSegment(x, y, ax, ay, bx, by));
        }
    }
    return best;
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
            const ClearanceField exact = fieldFor(bounds, kFive, shapes);
            const ClearanceField solid = solidFieldFor(bounds, kFive, shapes);
            for (int sample = 0; sample < 400; ++sample) {
                const WorldPoint2D p = randomPoint(rng, bounds);
                const double truth = trueClearance(p, shapes, bounds);
                for (const ClearanceField* field : {&exact, &solid}) {
                    const auto g = field->clearanceAt(p);
                    ASSERT_TRUE(g);
                    ASSERT_LE(g->value, truth + 1e-15);
                }
                // The raster is a superset of the polygons, so it is never less conservative.
                ASSERT_LE(solid.clearanceAt(p)->value, exact.clearanceAt(p)->value);
            }
        }
    }
}

TEST(ClearanceFieldTest, PolygonFieldIsTheExactBoxDistanceRoundedDown)
{
    std::mt19937 rng{331};
    for (const WorkspaceBounds& bounds : {kUneven, kWhole}) {
        for (const double cellSize : {kFive, 0.0021}) {
            for (int trial = 0; trial < 6; ++trial) {
                std::vector<ObstaclePolygon> shapes;
                std::uniform_int_distribution<int> count(1, 4);
                const int n = count(rng);
                const WorldPoint2D low = bounds.minimum();
                std::uniform_real_distribution<double> x(low.x.value + 0.012, bounds.maximum().x.value - 0.012);
                std::uniform_real_distribution<double> y(low.y.value + 0.012, bounds.maximum().y.value - 0.012);
                for (int i = 0; i < n; ++i) shapes.push_back(randomStar(rng, pt(x(rng), y(rng)), 0.011, bounds));
                const ClearanceField field = fieldFor(bounds, cellSize, shapes);
                ASSERT_EQ(field.crowdedSlack().value, 0.0); // At most 9 edges per star: always exact.
                const OccupancyGridLayout& layout = field.layout();
                std::vector<std::uint8_t> zero(layout.cellCount(), 0);
                std::vector<CellId> cells;
                for (const ObstaclePolygon& shape : shapes) {
                    ASSERT_TRUE(layout.coverPolygon(shape, cells));
                    for (const CellId cell : cells) zero[cell.value()] = 1;
                }
                for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                    const CellId cell{value};
                    const long double stored = field.field().at(cell);
                    if (zero[value] != 0) {
                        ASSERT_EQ(stored, 0.0L) << "cell " << value;
                        continue;
                    }
                    const RefBox box = refBox(layout, cell);
                    long double exact = refEdge(layout, box);
                    for (const ObstaclePolygon& shape : shapes) exact = std::min(exact, refBoxToPolygon(layout, box, shape));
                    ASSERT_LE(stored, exact) << "cell " << value;
                    ASSERT_LE(exact - stored, 1e-6L * exact + 1e-9L) << "cell " << value;
                }
            }
        }
    }
}

TEST(ClearanceFieldTest, CrowdedCellsStayConservativeAndWithinOneCell)
{
    // 40 jittered copies of two shapes put far more than kMaxExactEdgesPerCell
    // edges through the same cells, so those cells use sub-boxes.
    const WorkspaceBounds bounds{Meters{0.2}, Meters{0.12}};
    std::mt19937 rng{2048};
    std::uniform_real_distribution<double> jitter(-0.0004, 0.0004);
    std::vector<ObstaclePolygon> shapes;
    for (int copy = 0; copy < 20; ++copy) {
        const double j = jitter(rng);
        shapes.push_back(rectangle(0.05 + j, 0.04 - j, 0.083 + j, 0.071 + j, bounds));
        shapes.push_back(polygon({pt(0.12 + j, 0.03), pt(0.17, 0.05 + j), pt(0.13 - j, 0.09)}, bounds));
    }
    for (const double cellSize : {kFive, 0.01}) {
        const ClearanceField field = fieldFor(bounds, cellSize, shapes);
        const OccupancyGridLayout& layout = field.layout();
        const double slack = field.crowdedSlack().value;
        ASSERT_GT(slack, 0.0);
        ASSERT_LT(slack, 0.25 * cellSize);
        ASSERT_LT(field.inflationOverreach().value, cellSize);
        std::vector<std::uint8_t> zero(layout.cellCount(), 0);
        std::vector<CellId> cells;
        for (const ObstaclePolygon& shape : shapes) {
            ASSERT_TRUE(layout.coverPolygon(shape, cells));
            for (const CellId cell : cells) zero[cell.value()] = 1;
        }
        for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
            if (zero[value] != 0) continue;
            const CellId cell{value};
            const RefBox box = refBox(layout, cell);
            long double exact = refEdge(layout, box);
            for (const ObstaclePolygon& shape : shapes) exact = std::min(exact, refBoxToPolygon(layout, box, shape));
            const long double stored = field.field().at(cell);
            ASSERT_LE(stored, exact) << "cell " << value;
            ASSERT_LE(exact - stored, slack + 1e-6L * exact + 1e-9L) << "cell " << value;
        }
        for (const double required : {0.004, 0.011, 0.023}) {
            const CellLayer<std::uint8_t> inflated = field.inflate({Meters{required}, Meters{0.0}});
            for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                const double distance = trueClearance(*layout.centre(CellId{value}), shapes, bounds);
                if (distance < required) {
                    ASSERT_EQ(inflated.at(CellId{value}), 1) << "cell " << value;
                }
                if (distance > required + field.inflationOverreach().value + 1e-7) {
                    ASSERT_EQ(inflated.at(CellId{value}), 0) << "cell " << value;
                }
            }
        }
    }
}

TEST(ClearanceFieldTest, ReviewWallFixtureInflatesWithinOneCell)
{
    // The #331 review fixture: a wall whose face sits 1 mm into a cell, a 15 mm
    // requirement. A 5 mm cell centre 21.5 mm from the wall used to be inflated
    // (6.5 mm over); inflation must now stay within one cell of required().
    const WorkspaceBounds bounds{Meters{0.2}, Meters{0.1}};
    const std::vector<ObstaclePolygon> shapes{rectangle(0.05, 0.0, 0.101, 0.1, bounds)};
    const RobotFootprint footprint{Meters{0.012}, Meters{0.003}};
    for (const double cellSize : {kFive, 0.01}) {
        const ClearanceField field = fieldFor(bounds, cellSize, shapes);
        const CellLayer<std::uint8_t> inflated = field.inflate(footprint);
        const OccupancyGridLayout& layout = field.layout();
        for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
            const WorldPoint2D centre = *layout.centre(CellId{value});
            if (centre.x.value <= 0.101 || centre.x.value >= 0.17) continue; // Right of the wall, off the edge.
            if (centre.y.value <= 0.02 || centre.y.value >= 0.08) continue;
            const double distance = centre.x.value - 0.101;
            if (distance < 0.015) {
                ASSERT_EQ(inflated.at(CellId{value}), 1) << "centre " << distance << " cell " << cellSize;
            }
            if (distance >= 0.015 + cellSize) {
                ASSERT_EQ(inflated.at(CellId{value}), 0) << "centre " << distance << " cell " << cellSize;
            }
        }
    }
    // Literal cells at 5 mm: centres 16.5 mm (inflated) and 21.5 mm (free).
    const ClearanceField five = fieldFor(bounds, kFive, shapes);
    const CellLayer<std::uint8_t> atFive = five.inflate(footprint);
    EXPECT_EQ(atFive.at(*five.layout().cellAt(pt(0.1175, 0.0525))), 1);
    EXPECT_EQ(atFive.at(*five.layout().cellAt(pt(0.1225, 0.0525))), 0);
    // At 10 mm: centres 14 mm (inflated) and 24 mm (free).
    const ClearanceField ten = fieldFor(bounds, 0.01, shapes);
    const CellLayer<std::uint8_t> atTen = ten.inflate(footprint);
    EXPECT_EQ(atTen.at(*ten.layout().cellAt(pt(0.115, 0.055))), 1);
    EXPECT_EQ(atTen.at(*ten.layout().cellAt(pt(0.125, 0.055))), 0);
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
            for (const double cellSize : {kFive, 0.01}) {
                const ClearanceField field = fieldFor(bounds, cellSize, shapes);
                const OccupancyGridLayout& layout = field.layout();
                const double overreach = field.inflationOverreach().value;
                // The stated overreach is R, below one cell.
                ASSERT_LT(overreach, 0.71 * cellSize);
                for (const RobotFootprint& footprint : footprints) {
                    const CellLayer<std::uint8_t> inflated = field.inflate(footprint);
                    ASSERT_TRUE(inflated.matches(layout));
                    const double required = footprint.required().value;
                    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                        const CellId cell{value};
                        const WorldPoint2D centre = *layout.centre(cell);
                        const double distance = trueClearance(centre, shapes, bounds);
                        // Never under-inflated: a centre closer than required is blocked.
                        if (distance < required) {
                            ASSERT_EQ(inflated.at(cell), 1) << "cell " << value;
                        }
                        // Over-inflation stays within the named overreach (R), up to
                        // the float storage of the field (well below 1e-7 m here),
                        // and so within one cell of required.
                        if (distance > required + overreach + 1e-7) {
                            ASSERT_EQ(inflated.at(cell), 0) << "cell " << value;
                        }
                        if (distance >= required + cellSize) {
                            ASSERT_EQ(inflated.at(cell), 0) << "cell " << value;
                        }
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
    // that is beyond 20 mm + R (23.6 mm), so it must be free.
    EXPECT_EQ(inflated.at(*layout.cellAt(pt(0.1525, 0.1525))), 0);
    // Face at the same 32.5 mm offset is also free, and (12.5, 12.5) mm off the
    // corner (17.7 mm) is inflated.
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
        // Some row of whole cells fits between the walls with required() to spare
        // once the gap exceeds 2 * required by two cells, wherever it sits.
        const double openingBound = 2 * cellSize;
        const WorldPoint2D left = pt(0.095, 0.1025);
        const WorldPoint2D right = pt(0.305, 0.1025);
        bool closed = false;
        for (double required = 0.002; required <= 0.05; required += 0.0005) {
            const RobotFootprint footprint{Meters{required}, Meters{0.0}};
            const bool open = reachable(field.layout(), field.inflate(footprint), left, right);
            if (2 * required > kGap) {
                EXPECT_FALSE(open) << "gap must close at required " << required;
            }
            if (2 * required + openingBound < kGap - 1e-9) {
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
    // Concrete thresholds for this 60 mm gap (geometry alone allows 30 mm): open
    // below 25 mm at 5 mm cells and below 20 mm at 10 mm cells.
    const auto openAt = [&](double cellSize, double required) {
        const ClearanceField field = fieldFor(bounds, cellSize, shapes);
        return reachable(field.layout(), field.inflate({Meters{required}, Meters{0.0}}), pt(0.095, 0.1025),
                         pt(0.305, 0.1025));
    };
    EXPECT_TRUE(openAt(kFive, 0.0249));
    EXPECT_FALSE(openAt(kFive, 0.0251));
    EXPECT_TRUE(openAt(0.01, 0.0199));
    EXPECT_FALSE(openAt(0.01, 0.0201));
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
