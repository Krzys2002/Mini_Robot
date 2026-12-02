#include "world/OccupancyGrid.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

constexpr double kFiveMillimetres = 0.005;
// Signed table whose extents are not whole multiples of 5 mm: 21 x 13 cells with
// a partial last column and row.
const WorkspaceBounds kUnevenTable{Meters{0.1013}, Meters{0.0617}, {Meters{-0.0431}, Meters{-0.0217}}};
// Signed 1.0 m x 0.7 m table: exactly 200 x 140 cells at 5 mm.
const WorkspaceBounds kTable{Meters{1.0}, Meters{0.7}, {Meters{-0.5}, Meters{-0.35}}};

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

GridSpec spec(double cellSize, GridConnectivity connectivity = GridConnectivity::Eight)
{
    return GridSpec{Meters{cellSize}, connectivity};
}

OccupancyGridLayout build(const WorkspaceBounds& bounds, const GridSpec& gridSpec)
{
    auto result = OccupancyGridLayout::create(bounds, gridSpec);
    if (!result) throw std::logic_error("test layout rejected");
    return *result.layout;
}

std::optional<GridLayoutError> errorOf(const WorkspaceBounds& bounds, const GridSpec& gridSpec)
{
    return OccupancyGridLayout::create(bounds, gridSpec).error;
}

CellId cellOf(const OccupancyGridLayout& layout, std::uint32_t column, std::uint32_t row)
{
    return layout.cellAt(GridIndex{column, row}).value();
}

double distance(WorldPoint2D a, WorldPoint2D b)
{
    return std::hypot(a.x.value - b.x.value, a.y.value - b.y.value);
}

// std::mt19937 output is fixed by the standard; distributions are not, so map raw
// words to [0, 1) here to keep the cases identical on every standard library.
class PortableRandom {
public:
    explicit PortableRandom(std::uint32_t seed) : engine_(seed) {}
    double unit() { return static_cast<double>(engine_()) / 4294967296.0; }
    std::uint32_t below(std::uint32_t count) { return engine_() % count; }
    WorldPoint2D pointIn(const WorkspaceBounds& bounds)
    {
        return pt(bounds.minimum().x.value + unit() * bounds.width().value,
                  bounds.minimum().y.value + unit() * bounds.height().value);
    }

private:
    std::mt19937 engine_;
};

// Grid vertex (column, row) computed in world metres, as a caller would, so it
// carries the usual floating-point error rather than being exact.
WorldPoint2D vertex(const OccupancyGridLayout& layout, std::uint32_t column, std::uint32_t row)
{
    const double size = layout.cellSize().value;
    return pt(layout.bounds().minimum().x.value + column * size, layout.bounds().minimum().y.value + row * size);
}

// Independent reference: Liang-Barsky clipping of [a, b] against the closed box
// of a cell, grown by margin cells on every side.
bool segmentTouchesCell(const OccupancyGridLayout& layout, CellId cell, WorldPoint2D a, WorldPoint2D b,
                        double margin)
{
    const double size = layout.cellSize().value;
    const WorldPoint2D minimum = layout.bounds().minimum();
    const double ax = (a.x.value - minimum.x.value) / size;
    const double ay = (a.y.value - minimum.y.value) / size;
    const double dx = (b.x.value - minimum.x.value) / size - ax;
    const double dy = (b.y.value - minimum.y.value) / size - ay;
    const GridIndex index = layout.indexOf(cell).value();
    const double x0 = index.column - margin;
    const double x1 = index.column + 1 + margin;
    const double y0 = index.row - margin;
    const double y1 = index.row + 1 + margin;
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
    return clip(-dx, ax - x0) && clip(dx, x1 - ax) && clip(-dy, ay - y0) && clip(dy, y1 - ay);
}

std::set<CellId> covered(const OccupancyGridLayout& layout, WorldPoint2D a, WorldPoint2D b)
{
    std::vector<CellId> cells;
    EXPECT_TRUE(layout.coverSegment(a, b, cells));
    EXPECT_TRUE(std::is_sorted(cells.begin(), cells.end()));
    return {cells.begin(), cells.end()};
}

// Every cell the exact reference touches is covered, and nothing is covered that
// is not within a small margin of the segment.
void expectSupercover(const OccupancyGridLayout& layout, WorldPoint2D a, WorldPoint2D b)
{
    constexpr double kReferenceMarginCells = 1e-6;
    const std::set<CellId> cells = covered(layout, a, b);
    ASSERT_EQ(cells.size(), std::set<CellId>(cells).size());
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
        const CellId cell{value};
        if (segmentTouchesCell(layout, cell, a, b, 0.0)) {
            EXPECT_TRUE(cells.contains(cell)) << "missing cell " << value;
        }
        if (cells.contains(cell)) {
            EXPECT_TRUE(segmentTouchesCell(layout, cell, a, b, kReferenceMarginCells))
                << "cell " << value << " does not touch the segment";
        }
    }
}

TEST(OccupancyGridLayoutTest, DerivesOriginResolutionAndDimensionsFromWorkspaceBounds)
{
    const auto layout = build(kUnevenTable, spec(kFiveMillimetres, GridConnectivity::Four));

    EXPECT_EQ(layout.columns(), 21U); // 0.1013 / 0.005 = 20.26
    EXPECT_EQ(layout.rows(), 13U);    // 0.0617 / 0.005 = 12.34
    EXPECT_EQ(layout.cellCount(), 21U * 13U);
    EXPECT_DOUBLE_EQ(layout.cellSize().value, kFiveMillimetres);
    EXPECT_EQ(layout.spec(), spec(kFiveMillimetres, GridConnectivity::Four));
    EXPECT_EQ(layout.bounds(), kUnevenTable);
    EXPECT_DOUBLE_EQ(layout.circumradius().value, kFiveMillimetres * std::numbers::sqrt2 / 2);

    const auto first = layout.centre(CellId{0}).value();
    EXPECT_DOUBLE_EQ(first.x.value, -0.0431 + kFiveMillimetres / 2);
    EXPECT_DOUBLE_EQ(first.y.value, -0.0217 + kFiveMillimetres / 2);

    // A cell larger than the workspace still yields one cell.
    const auto single = build(WorkspaceBounds{Meters{0.01}, Meters{0.02}}, spec(0.5));
    EXPECT_EQ(single.columns(), 1U);
    EXPECT_EQ(single.rows(), 1U);
}

TEST(OccupancyGridLayoutTest, ExactFloatingPointMultiplesDoNotAddPhantomCells)
{
    struct Case {
        double width, height, cellSize;
        std::uint32_t columns, rows;
    };
    // 0.14 / 0.005 = 28.000000000000004 and 0.3 / 0.1 = 2.9999999999999996 in IEEE-754.
    for (const Case c : {Case{0.14, 0.7, 0.005, 28, 140}, Case{1.0, 0.7, 0.005, 200, 140},
                         Case{0.3, 0.6, 0.1, 3, 6}, Case{0.8, 0.6, 0.2, 4, 3},
                         Case{0.35, 0.21, 0.007, 50, 30}, Case{0.123, 0.456, 0.001, 123, 456}}) {
        for (const WorldPoint2D minimum : {pt(0, 0), pt(-0.37, -0.21), pt(0.13, -1.7)}) {
            const WorkspaceBounds bounds{Meters{c.width}, Meters{c.height}, minimum};
            const auto layout = build(bounds, spec(c.cellSize));
            EXPECT_EQ(layout.columns(), c.columns) << c.width << " / " << c.cellSize;
            EXPECT_EQ(layout.rows(), c.rows) << c.height << " / " << c.cellSize;
            // The last cell's far edge is the workspace maximum.
            const auto last = layout.centre(CellId{static_cast<std::uint32_t>(layout.cellCount() - 1)}).value();
            EXPECT_NEAR(last.x.value + c.cellSize / 2, bounds.maximum().x.value, 1e-12);
            EXPECT_NEAR(last.y.value + c.cellSize / 2, bounds.maximum().y.value, 1e-12);
        }
    }
}

TEST(OccupancyGridLayoutTest, RejectsUnboundedSpecsInOrder)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    for (const double size : {nan, infinity, -infinity, 0.0, -kFiveMillimetres,
                              std::nextafter(kMinGridCellSizeMeters, 0.0),
                              std::nextafter(kMaxGridCellSizeMeters, 1.0)}) {
        EXPECT_EQ(errorOf(kTable, spec(size)), GridLayoutError::CellSizeOutOfRange) << size;
    }
    const auto invalid = static_cast<GridConnectivity>(6);
    EXPECT_EQ(errorOf(kTable, spec(kFiveMillimetres, invalid)), GridLayoutError::InvalidConnectivity);
    EXPECT_EQ(errorOf(kTable, spec(nan, invalid)), GridLayoutError::CellSizeOutOfRange);

    EXPECT_FALSE(errorOf(WorkspaceBounds{Meters{0.1}, Meters{0.1}}, spec(kMinGridCellSizeMeters)));
    EXPECT_FALSE(errorOf(kTable, spec(kMaxGridCellSizeMeters)));
}

TEST(OccupancyGridLayoutTest, BoundsTheCellCountWithoutOverflow)
{
    // 500 x 500 = kMaxGridCells exactly.
    const auto largest = OccupancyGridLayout::create(WorkspaceBounds{Meters{2.5}, Meters{2.5}}, spec(0.005));
    ASSERT_TRUE(largest);
    EXPECT_EQ(largest.layout->cellCount(), kMaxGridCells);

    EXPECT_EQ(errorOf(WorkspaceBounds{Meters{2.505}, Meters{2.5}}, spec(0.005)), GridLayoutError::TooManyCells);
    EXPECT_EQ(errorOf(WorkspaceBounds{Meters{1e300}, Meters{1e300}}, spec(0.005)), GridLayoutError::TooManyCells);
    EXPECT_EQ(errorOf(WorkspaceBounds{Meters{1e300}, Meters{0.001}}, spec(0.5)), GridLayoutError::TooManyCells);
    // 250 001 cells in a single row.
    EXPECT_EQ(errorOf(WorkspaceBounds{Meters{250.001}, Meters{0.001}}, spec(0.001)), GridLayoutError::TooManyCells);
}

TEST(OccupancyGridLayoutTest, MapsKnownSignedWorldPointsToCells)
{
    const WorkspaceBounds bounds{Meters{1.0}, Meters{0.6}, {Meters{-0.5}, Meters{-0.3}}};
    const auto layout = build(bounds, spec(0.1)); // 10 x 6
    ASSERT_EQ(layout.columns(), 10U);
    ASSERT_EQ(layout.rows(), 6U);

    EXPECT_EQ(layout.cellAt(pt(-0.45, -0.25)), CellId{0});
    EXPECT_EQ(layout.cellAt(pt(0.04, -0.21)), CellId{5});
    EXPECT_EQ(layout.cellAt(pt(0.37, 0.12)), CellId{48});
    EXPECT_EQ(layout.cellAt(pt(-0.01, 0.29)), CellId{54});
    EXPECT_EQ(layout.indexOf(CellId{48}), (GridIndex{8, 4}));
    EXPECT_EQ(layout.cellAt(GridIndex{8, 4}), CellId{48});

    const auto centre = layout.centre(CellId{48}).value();
    EXPECT_NEAR(centre.x.value, 0.35, 1e-12);
    EXPECT_NEAR(centre.y.value, 0.15, 1e-12);
}

TEST(OccupancyGridLayoutTest, ClosedMaximumEdgeBelongsToTheLastColumnAndRow)
{
    for (const WorkspaceBounds& bounds : {kTable, kUnevenTable}) {
        const auto layout = build(bounds, spec(kFiveMillimetres));
        const double minX = bounds.minimum().x.value;
        const double minY = bounds.minimum().y.value;
        const double maxX = bounds.maximum().x.value;
        const double maxY = bounds.maximum().y.value;
        const std::uint32_t lastColumn = layout.columns() - 1;
        const std::uint32_t lastRow = layout.rows() - 1;

        EXPECT_EQ(layout.cellAt(pt(minX, minY)), cellOf(layout, 0, 0));
        EXPECT_EQ(layout.cellAt(pt(maxX, maxY)), cellOf(layout, lastColumn, lastRow));
        EXPECT_EQ(layout.cellAt(pt(maxX, minY)), cellOf(layout, lastColumn, 0));
        EXPECT_EQ(layout.cellAt(pt(minX, maxY)), cellOf(layout, 0, lastRow));
        EXPECT_EQ(layout.cellAt(pt(std::nextafter(maxX, minX), std::nextafter(maxY, minY))),
                  cellOf(layout, lastColumn, lastRow));
    }
}

TEST(OccupancyGridLayoutTest, RejectsOutsideAndNonFinitePointsWithoutClamping)
{
    const auto layout = build(kTable, spec(kFiveMillimetres));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    const double minX = kTable.minimum().x.value;
    const double minY = kTable.minimum().y.value;
    const double maxX = kTable.maximum().x.value;
    const double maxY = kTable.maximum().y.value;

    for (const WorldPoint2D point : {pt(std::nextafter(minX, -1.0), 0.0), pt(std::nextafter(maxX, 1.0), 0.0),
                                     pt(0.0, std::nextafter(minY, -1.0)), pt(0.0, std::nextafter(maxY, 1.0)),
                                     pt(nan, 0.0), pt(0.0, nan), pt(infinity, 0.0), pt(0.0, -infinity)}) {
        EXPECT_FALSE(layout.cellAt(point)) << point.x.value << ", " << point.y.value;
    }

    const auto outside = static_cast<std::uint32_t>(layout.cellCount());
    EXPECT_FALSE(layout.contains(CellId{outside}));
    EXPECT_FALSE(layout.centre(CellId{outside}));
    EXPECT_FALSE(layout.indexOf(CellId{outside}));
    EXPECT_FALSE(layout.cellAt(GridIndex{layout.columns(), 0}));
    EXPECT_FALSE(layout.cellAt(GridIndex{0, layout.rows()}));
    EXPECT_FALSE(layout.cellAt(GridIndex{std::numeric_limits<std::uint32_t>::max(), 0}));
}

TEST(OccupancyGridLayoutTest, SignedWorldPointsRoundTripWithinTheCellCircumradius)
{
    for (const WorkspaceBounds& bounds : {kTable, kUnevenTable}) {
        const auto layout = build(bounds, spec(kFiveMillimetres));
        // Allow only floating-point noise beyond the geometric bound.
        const double limit = layout.circumradius().value * (1 + 1e-9);
        PortableRandom random{90};
        for (int sample = 0; sample < 5000; ++sample) {
            const WorldPoint2D point = random.pointIn(bounds);
            const auto cell = layout.cellAt(point);
            ASSERT_TRUE(cell);
            EXPECT_LE(distance(point, layout.centre(*cell).value()), limit);
        }
        for (const WorldPoint2D corner : {bounds.minimum(), bounds.maximum()}) {
            EXPECT_LE(distance(corner, layout.centre(layout.cellAt(corner).value()).value()), limit);
        }
    }
}

TEST(OccupancyGridLayoutTest, CellIdsAndCentresRoundTripAndPartialCentresStayOutside)
{
    const auto layout = build(kUnevenTable, spec(kFiveMillimetres));
    for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
        const CellId cell{value};
        const GridIndex index = layout.indexOf(cell).value();
        EXPECT_EQ(layout.cellAt(index), cell);
        const WorldPoint2D centre = layout.centre(cell).value();
        const bool partial = index.column == layout.columns() - 1 || index.row == layout.rows() - 1;
        if (partial) {
            // 0.1013 and 0.0617 leave last cells less than half full, so their
            // centres lie past the workspace maximum and are not clamped back.
            EXPECT_FALSE(kUnevenTable.contains(centre));
            EXPECT_FALSE(layout.cellAt(centre));
        } else {
            EXPECT_EQ(layout.cellAt(centre), cell);
        }
    }
}

TEST(OccupancyGridLayoutTest, NeighboursAreSymmetricWithCentreToCentreCosts)
{
    struct Size {
        double width, height;
    };
    for (const Size size : {Size{0.1, 0.1}, Size{0.5, 0.1}, Size{0.1, 0.5}, Size{0.4, 0.3}, Size{0.43, 0.27}}) {
        for (const GridConnectivity connectivity : {GridConnectivity::Four, GridConnectivity::Eight}) {
            const WorkspaceBounds bounds{Meters{size.width}, Meters{size.height}, {Meters{-0.2}, Meters{-0.1}}};
            const auto layout = build(bounds, spec(0.1, connectivity));
            std::vector<CellStep> steps;
            std::vector<CellStep> back;
            for (std::uint32_t value = 0; value < layout.cellCount(); ++value) {
                const CellId cell{value};
                layout.neighbours(cell, steps);
                const GridIndex index = layout.indexOf(cell).value();
                const bool interior = index.column > 0 && index.row > 0
                    && index.column + 1 < layout.columns() && index.row + 1 < layout.rows();
                if (interior) {
                    EXPECT_EQ(steps.size(), static_cast<std::size_t>(connectivity));
                }
                EXPECT_LE(steps.size(), static_cast<std::size_t>(connectivity));
                std::set<CellId> seen;
                for (const CellStep& step : steps) {
                    EXPECT_TRUE(seen.insert(step.to).second);
                    EXPECT_NE(step.to, cell);
                    const double between = distance(layout.centre(cell).value(), layout.centre(step.to).value());
                    EXPECT_NEAR(step.cost.value, between, 1e-12);
                    const GridIndex other = layout.indexOf(step.to).value();
                    const bool diagonal = other.column != index.column && other.row != index.row;
                    EXPECT_FALSE(diagonal && connectivity == GridConnectivity::Four);
                    EXPECT_DOUBLE_EQ(step.cost.value, diagonal ? 0.1 * std::numbers::sqrt2 : 0.1);

                    layout.neighbours(step.to, back);
                    const auto reverse = std::find_if(back.begin(), back.end(),
                                                      [&](const CellStep& s) { return s.to == cell; });
                    ASSERT_NE(reverse, back.end());
                    EXPECT_EQ(reverse->cost.value, step.cost.value);
                }
            }
        }
    }
}

TEST(OccupancyGridLayoutTest, NeighbourOrderEdgeNeighboursAndUnknownCells)
{
    const auto layout = build(WorkspaceBounds{Meters{0.3}, Meters{0.3}}, spec(0.1)); // 3 x 3, centre 4
    std::vector<CellStep> steps;
    layout.neighbours(CellId{4}, steps);
    std::vector<std::uint32_t> order;
    for (const CellStep& step : steps) order.push_back(step.to.value());
    EXPECT_EQ(order, (std::vector<std::uint32_t>{5, 7, 3, 1, 8, 6, 0, 2}));

    std::vector<CellId> edges;
    layout.edgeNeighbours(CellId{4}, edges);
    EXPECT_EQ(edges, (std::vector<CellId>{CellId{5}, CellId{7}, CellId{3}, CellId{1}}));
    layout.edgeNeighbours(CellId{0}, edges);
    EXPECT_EQ(edges, (std::vector<CellId>{CellId{1}, CellId{3}}));

    const auto single = build(WorkspaceBounds{Meters{0.1}, Meters{0.1}}, spec(0.1));
    single.neighbours(CellId{0}, steps);
    EXPECT_TRUE(steps.empty());

    steps.push_back({CellId{1}, Meters{1.0}});
    edges.push_back(CellId{1});
    layout.neighbours(CellId{9}, steps);
    layout.edgeNeighbours(CellId{9}, edges);
    EXPECT_TRUE(steps.empty());
    EXPECT_TRUE(edges.empty());
}

TEST(OccupancyGridLayoutTest, LayersAreDenseAndKeyedToOneLayout)
{
    const auto layout = build(kUnevenTable, spec(kFiveMillimetres));
    CellLayer<std::uint8_t> layer{layout, 7};
    EXPECT_EQ(layer.size(), layout.cellCount());
    EXPECT_EQ(layer.key(), layout.key());
    EXPECT_TRUE(layer.matches(layout));
    EXPECT_TRUE(std::all_of(layer.values().begin(), layer.values().end(), [](auto v) { return v == 7; }));

    const CellId last{static_cast<std::uint32_t>(layout.cellCount() - 1)};
    layer.at(last) = 3;
    EXPECT_EQ(layer.at(last), 3);
    EXPECT_EQ(layer.values().back(), 3);
    EXPECT_THROW((void)layer.at(CellId{last.value() + 1}), std::out_of_range);
    const auto& constLayer = layer;
    EXPECT_THROW((void)constLayer.at(CellId{last.value() + 1}), std::out_of_range);
    layer.fill(0);
    EXPECT_EQ(layer.at(last), 0);

    // Same bounds and spec give the same key; any other bounds or spec do not,
    // even when the dimensions happen to agree.
    EXPECT_EQ(build(kUnevenTable, spec(kFiveMillimetres)).key(), layout.key());
    EXPECT_FALSE(layer.matches(build(kUnevenTable, spec(kFiveMillimetres, GridConnectivity::Four))));
    const WorkspaceBounds shifted{kUnevenTable.width(), kUnevenTable.height(), {Meters{0.0}, Meters{0.0}}};
    const auto moved = build(shifted, spec(kFiveMillimetres));
    EXPECT_EQ(moved.columns(), layout.columns());
    EXPECT_FALSE(layer.matches(moved));
    EXPECT_FALSE(layer.matches(build(kUnevenTable, spec(0.006))));
}

TEST(OccupancyGridSupercoverTest, RejectsOutsideOrNonFiniteEndpointsAndClearsOutput)
{
    const auto layout = build(kTable, spec(kFiveMillimetres));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const WorldPoint2D inside = pt(0.0, 0.0);
    const WorldPoint2D beyond = pt(std::nextafter(kTable.maximum().x.value, 1.0), 0.0);
    std::vector<CellId> cells{CellId{1}};
    EXPECT_FALSE(layout.coverSegment(inside, beyond, cells));
    EXPECT_TRUE(cells.empty());
    cells.push_back(CellId{1});
    EXPECT_FALSE(layout.coverSegment(pt(nan, 0.0), inside, cells));
    EXPECT_TRUE(cells.empty());
    EXPECT_FALSE(layout.coverSegment(inside, pt(0.0, std::numeric_limits<double>::infinity()), cells));
    EXPECT_TRUE(cells.empty());
}

TEST(OccupancyGridSupercoverTest, PointsCoverEveryCellTheirClosedBoxesShare)
{
    const auto layout = build(kTable, spec(kFiveMillimetres));
    const WorldPoint2D centre = layout.centre(cellOf(layout, 7, 9)).value();
    EXPECT_EQ(covered(layout, centre, centre), (std::set<CellId>{cellOf(layout, 7, 9)}));

    // An interior grid vertex touches four cells, a vertical grid line two.
    const WorldPoint2D corner = vertex(layout, 7, 9);
    EXPECT_EQ(covered(layout, corner, corner),
              (std::set<CellId>{cellOf(layout, 6, 8), cellOf(layout, 7, 8), cellOf(layout, 6, 9),
                                cellOf(layout, 7, 9)}));
    const WorldPoint2D onLine = pt(vertex(layout, 7, 0).x.value, centre.y.value);
    EXPECT_EQ(covered(layout, onLine, onLine), (std::set<CellId>{cellOf(layout, 6, 9), cellOf(layout, 7, 9)}));

    // Workspace corners touch only the cells that exist.
    EXPECT_EQ(covered(layout, kTable.minimum(), kTable.minimum()), (std::set<CellId>{CellId{0}}));
    const CellId last{static_cast<std::uint32_t>(layout.cellCount() - 1)};
    EXPECT_EQ(covered(layout, kTable.maximum(), kTable.maximum()), (std::set<CellId>{last}));
}

TEST(OccupancyGridSupercoverTest, DiagonalStepsBetweenCentresIncludeBothFlankCells)
{
    const auto layout = build(kTable, spec(kFiveMillimetres, GridConnectivity::Eight));
    for (const GridIndex from : {GridIndex{1, 1}, GridIndex{57, 33}, GridIndex{120, 98}, GridIndex{198, 138}}) {
        for (const int dc : {-1, 1}) {
            for (const int dr : {-1, 1}) {
                const GridIndex to{from.column + static_cast<std::uint32_t>(dc),
                                   from.row + static_cast<std::uint32_t>(dr)};
                const CellId a = layout.cellAt(from).value();
                const CellId b = layout.cellAt(to).value();
                const std::set<CellId> expected{a, b, cellOf(layout, to.column, from.row),
                                                cellOf(layout, from.column, to.row)};
                EXPECT_EQ(covered(layout, layout.centre(a).value(), layout.centre(b).value()), expected)
                    << from.column << "," << from.row << " -> " << dc << "," << dr;
            }
        }
    }

    // A three-step 45-degree run covers four diagonal cells and six flanks.
    const CellId start = cellOf(layout, 10, 20);
    const CellId end = cellOf(layout, 13, 23);
    std::set<CellId> expected;
    for (std::uint32_t k = 0; k <= 3; ++k) expected.insert(cellOf(layout, 10 + k, 20 + k));
    for (std::uint32_t k = 0; k < 3; ++k) {
        expected.insert(cellOf(layout, 11 + k, 20 + k));
        expected.insert(cellOf(layout, 10 + k, 21 + k));
    }
    EXPECT_EQ(covered(layout, layout.centre(start).value(), layout.centre(end).value()), expected);
}

TEST(OccupancyGridSupercoverTest, SegmentsAlongGridLinesAndWorkspaceEdgesCoverTouchingCells)
{
    const auto layout = build(kTable, spec(kFiveMillimetres));
    // Along the horizontal line between rows 2 and 3 from column 1 to column 4 centres.
    const double lineY = vertex(layout, 0, 3).y.value;
    const WorldPoint2D a = pt(layout.centre(cellOf(layout, 1, 0)).value().x.value, lineY);
    const WorldPoint2D b = pt(layout.centre(cellOf(layout, 4, 0)).value().x.value, lineY);
    std::set<CellId> expected;
    for (std::uint32_t column = 1; column <= 4; ++column) {
        expected.insert(cellOf(layout, column, 2));
        expected.insert(cellOf(layout, column, 3));
    }
    EXPECT_EQ(covered(layout, a, b), expected);

    // The closed maximum edge only touches the last row.
    const double maxY = kTable.maximum().y.value;
    const std::set<CellId> edge = covered(layout, pt(kTable.minimum().x.value, maxY), kTable.maximum());
    EXPECT_EQ(edge.size(), layout.columns());
    for (const CellId cell : edge) EXPECT_EQ(layout.indexOf(cell)->row, layout.rows() - 1);
}

TEST(OccupancyGridSupercoverTest, ToleranceAppliesAlikeToColumnsAndRows)
{
    // Square, symmetric grid, so swapping x and y must transpose the cover.
    const WorkspaceBounds square{Meters{0.1}, Meters{0.1}, {Meters{-0.05}, Meters{-0.05}}};
    const auto layout = build(square, spec(kFiveMillimetres));
    ASSERT_EQ(layout.columns(), layout.rows());
    const auto transposed = [&](const std::set<CellId>& cells) {
        std::set<CellId> result;
        for (const CellId cell : cells) {
            const GridIndex index = layout.indexOf(cell).value();
            result.insert(cellOf(layout, index.row, index.column));
        }
        return result;
    };
    const auto swap = [](WorldPoint2D p) { return pt(p.y.value, p.x.value); };

    // A near-vertical segment a sub-tolerance distance right of the line between
    // columns 6 and 7 touches both columns along its whole length, exactly like
    // its near-horizontal mirror touches rows 6 and 7.
    constexpr double kSubToleranceMetres = 1e-12;
    const double line = vertex(layout, 7, 0).x.value;
    const double low = layout.centre(cellOf(layout, 0, 3)).value().y.value;
    const double high = layout.centre(cellOf(layout, 0, 12)).value().y.value;
    const WorldPoint2D a = pt(line + kSubToleranceMetres, low);
    const WorldPoint2D b = pt(line + 2 * kSubToleranceMetres, high);
    std::set<CellId> expected;
    for (std::uint32_t row = 3; row <= 12; ++row) {
        expected.insert(cellOf(layout, 6, row));
        expected.insert(cellOf(layout, 7, row));
    }
    EXPECT_EQ(covered(layout, a, b), expected);
    EXPECT_EQ(covered(layout, swap(a), swap(b)), transposed(expected));

    PortableRandom random{7};
    for (int sample = 0; sample < 300; ++sample) {
        const WorldPoint2D p = random.pointIn(square);
        const WorldPoint2D q = random.pointIn(square);
        EXPECT_EQ(covered(layout, swap(p), swap(q)), transposed(covered(layout, p, q)));
    }
}

TEST(OccupancyGridSupercoverTest, MatchesAnExactReferenceOnRandomAndVertexAlignedSegments)
{
    for (const WorkspaceBounds& bounds : {kUnevenTable, WorkspaceBounds{Meters{0.1}, Meters{0.065},
                                                                        {Meters{-0.05}, Meters{0.02}}}}) {
        for (const double size : {kFiveMillimetres, 0.0125}) {
            const auto layout = build(bounds, spec(size));
            PortableRandom random{9001};
            for (int sample = 0; sample < 400; ++sample) {
                expectSupercover(layout, random.pointIn(bounds), random.pointIn(bounds));
            }
            // Endpoints on grid vertices and cell centres exercise exact ties.
            const std::uint32_t fullColumns = layout.columns() - 1;
            const std::uint32_t fullRows = layout.rows() - 1;
            for (int sample = 0; sample < 400; ++sample) {
                const auto pick = [&]() {
                    const std::uint32_t column = random.below(fullColumns + 1);
                    const std::uint32_t row = random.below(fullRows + 1);
                    if (random.below(2) == 0) return vertex(layout, column, row);
                    return layout.centre(cellOf(layout, std::min(column, fullColumns - 1),
                                                std::min(row, fullRows - 1))).value();
                };
                const WorldPoint2D a = pick();
                const WorldPoint2D b = pick();
                if (bounds.contains(a) && bounds.contains(b)) expectSupercover(layout, a, b);
            }
        }
    }
}

TEST(OccupancyGridSupercoverTest, EveryPointAlongASegmentLiesInACoveredCell)
{
    const auto layout = build(kTable, spec(kFiveMillimetres));
    PortableRandom random{4242};
    constexpr int kSamplesPerSegment = 257;
    for (int segment = 0; segment < 200; ++segment) {
        const WorldPoint2D a = random.pointIn(kTable);
        const WorldPoint2D b = random.pointIn(kTable);
        const std::set<CellId> cells = covered(layout, a, b);
        for (int i = 0; i < kSamplesPerSegment; ++i) {
            const double t = static_cast<double>(i) / (kSamplesPerSegment - 1);
            const WorldPoint2D p = pt(a.x.value + t * (b.x.value - a.x.value), a.y.value + t * (b.y.value - a.y.value));
            const auto cell = layout.cellAt(p);
            if (!cell) continue; // Interpolation may round a hair outside the bounds.
            EXPECT_TRUE(cells.contains(*cell));
        }
    }
}

} // namespace
} // namespace micro_robot
