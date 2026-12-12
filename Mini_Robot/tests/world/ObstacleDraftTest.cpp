#include "world/ObstacleDraft.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

const WorkspaceBounds kBounds{Meters{1.0}, Meters{0.6}, {Meters{-0.5}, Meters{-0.3}}};

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

ObstacleDraft draft() { return ObstacleDraft{"draft-frame", kBounds}; }

void expectVertices(const ObstacleDraft& d, ObstacleId id, const std::vector<WorldPoint2D>& expected)
{
    const auto& actual = d.map().obstacles.at(id).polygon.vertices();
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual[i].x.value, expected[i].x.value) << i;
        EXPECT_DOUBLE_EQ(actual[i].y.value, expected[i].y.value) << i;
    }
}

TEST(ObstacleDraftTest, NewDraftIsAnEmptyMapForItsKeyWithNoTool)
{
    const auto d = draft();
    EXPECT_EQ(d.map().frameId, "draft-frame");
    EXPECT_TRUE(d.map().bounds == kBounds);
    EXPECT_EQ(d.map().nextObstacleId, 1U);
    EXPECT_TRUE(d.map().obstacles.empty());
    EXPECT_EQ(d.tool(), ObstacleTool::None);
    EXPECT_TRUE(d.matches("draft-frame", kBounds));
    EXPECT_FALSE(d.matches("other", kBounds));
    EXPECT_FALSE(d.matches("draft-frame", WorkspaceBounds{Meters{1}, Meters{1}}));
}

TEST(ObstacleDraftTest, ConstructingFromAnInvalidMapThrows)
{
    EXPECT_THROW(ObstacleDraft(ObstacleMap{"", kBounds, 1, {}}), std::invalid_argument);
    EXPECT_THROW(ObstacleDraft(ObstacleMap{"f", kBounds, 0, {}}), std::invalid_argument);
}

TEST(ObstacleDraftTest, WithoutAToolClicksAreIgnored)
{
    auto d = draft();
    EXPECT_EQ(d.click(pt(0, 0)), ObstacleClickResult::Ignored);
    EXPECT_TRUE(d.pendingPoints().empty());
    EXPECT_EQ(d.mapRevision(), 0U);
}

TEST(ObstacleDraftTest, RectangleFromTwoOppositeCornersIsAxisAlignedAndCounterclockwise)
{
    auto d = draft();
    d.setTool(ObstacleTool::Rectangle);
    EXPECT_EQ(d.click(pt(0.2, 0.1)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(d.pendingPoints().size(), 1U);
    EXPECT_EQ(d.mapRevision(), 0U);
    EXPECT_EQ(d.click(pt(-0.1, -0.2)), ObstacleClickResult::ObstacleAdded);
    EXPECT_TRUE(d.pendingPoints().empty());
    EXPECT_EQ(d.mapRevision(), 1U);
    EXPECT_EQ(d.selected(), ObstacleId{1});
    EXPECT_EQ(d.map().nextObstacleId, 2U);
    expectVertices(d, ObstacleId{1}, {pt(-0.1, -0.2), pt(0.2, -0.2), pt(0.2, 0.1), pt(-0.1, 0.1)});
    // The tool stays active for the next rectangle.
    EXPECT_EQ(d.tool(), ObstacleTool::Rectangle);
}

TEST(ObstacleDraftTest, DegenerateRectangleKeepsTheFirstCornerAndReportsTheReason)
{
    auto d = draft();
    d.setTool(ObstacleTool::Rectangle);
    ASSERT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::PointAdded);
    EXPECT_EQ(d.click(pt(0.1, 0.25)), ObstacleClickResult::InvalidShape);
    EXPECT_TRUE(d.geometryError());
    ASSERT_EQ(d.pendingPoints().size(), 1U);
    EXPECT_TRUE(d.map().obstacles.empty());
    EXPECT_EQ(d.mapRevision(), 0U);
    EXPECT_EQ(d.click(pt(0.2, 0.25)), ObstacleClickResult::ObstacleAdded);
    EXPECT_FALSE(d.geometryError());
}

TEST(ObstacleDraftTest, PolygonCollectsVerticesUndoesAndFinishes)
{
    auto d = draft();
    d.setTool(ObstacleTool::Polygon);
    EXPECT_EQ(d.finishPolygon(), ObstacleClickResult::InvalidShape);
    EXPECT_EQ(d.geometryError(), ObstacleGeometryError::TooFewVertices);
    for (const auto p : {pt(0, 0), pt(0.2, 0), pt(0.3, 0.2), pt(0.1, 0.25)})
        EXPECT_EQ(d.click(p), ObstacleClickResult::PointAdded);
    EXPECT_TRUE(d.undoPoint());
    ASSERT_EQ(d.pendingPoints().size(), 3U);
    EXPECT_EQ(d.finishPolygon(), ObstacleClickResult::ObstacleAdded);
    expectVertices(d, ObstacleId{1}, {pt(0, 0), pt(0.2, 0), pt(0.3, 0.2)});
    EXPECT_FALSE(d.undoPoint());
}

TEST(ObstacleDraftTest, SelfIntersectingPolygonIsRejectedWithoutChangingTheMap)
{
    auto d = draft();
    d.setTool(ObstacleTool::Polygon);
    for (const auto p : {pt(0, 0), pt(0.2, 0.2), pt(0.2, 0), pt(0, 0.2)}) ASSERT_EQ(d.click(p), ObstacleClickResult::PointAdded);
    EXPECT_EQ(d.finishPolygon(), ObstacleClickResult::InvalidShape);
    EXPECT_EQ(d.geometryError(), ObstacleGeometryError::SelfIntersecting);
    EXPECT_EQ(d.pendingPoints().size(), 4U);
    EXPECT_TRUE(d.map().obstacles.empty());
    d.cancelShape();
    EXPECT_TRUE(d.pendingPoints().empty());
}

TEST(ObstacleDraftTest, OutOfBoundsAndNonFiniteClicksAreRejectedNotClamped)
{
    auto d = draft();
    d.setTool(ObstacleTool::Polygon);
    EXPECT_EQ(d.click(pt(0.6, 0)), ObstacleClickResult::OutOfBounds);
    EXPECT_EQ(d.click(pt(0, -0.31)), ObstacleClickResult::OutOfBounds);
    EXPECT_EQ(d.click(pt(std::numeric_limits<double>::quiet_NaN(), 0)), ObstacleClickResult::OutOfBounds);
    EXPECT_TRUE(d.pendingPoints().empty());
    // The closed boundary is inside.
    EXPECT_EQ(d.click(pt(0.5, 0.3)), ObstacleClickResult::PointAdded);
}

TEST(ObstacleDraftTest, SwitchingToolDiscardsPendingPoints)
{
    auto d = draft();
    d.setTool(ObstacleTool::Polygon);
    ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
    d.setTool(ObstacleTool::Rectangle);
    EXPECT_TRUE(d.pendingPoints().empty());
    EXPECT_EQ(d.finishPolygon(), ObstacleClickResult::Ignored);
}

TEST(ObstacleDraftTest, SelectPicksTopmostObstacleIncludingItsBoundary)
{
    auto d = draft();
    d.setTool(ObstacleTool::Rectangle);
    ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(d.click(pt(0.2, 0.2)), ObstacleClickResult::ObstacleAdded);
    ASSERT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(d.click(pt(0.3, 0.25)), ObstacleClickResult::ObstacleAdded);
    d.setTool(ObstacleTool::Select);
    EXPECT_EQ(d.click(pt(0.15, 0.15)), ObstacleClickResult::Selected);
    EXPECT_EQ(d.selected(), ObstacleId{2}); // Overlap: highest ID wins.
    EXPECT_EQ(d.click(pt(0.05, 0.05)), ObstacleClickResult::Selected);
    EXPECT_EQ(d.selected(), ObstacleId{1});
    EXPECT_EQ(d.click(pt(0, 0.1)), ObstacleClickResult::Selected); // On the left edge.
    EXPECT_EQ(d.selected(), ObstacleId{1});
    EXPECT_EQ(d.click(pt(-0.4, -0.2)), ObstacleClickResult::Deselected);
    EXPECT_FALSE(d.selected());
    EXPECT_EQ(d.mapRevision(), 2U); // Selection never changes the map.
}

TEST(ObstacleDraftTest, RedrawSelectedKeepsTheIdOnceThenAddsAgain)
{
    auto d = draft();
    d.setTool(ObstacleTool::Rectangle);
    ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::ObstacleAdded);
    d.setTool(ObstacleTool::Polygon, true);
    EXPECT_EQ(d.replacing(), ObstacleId{1});
    for (const auto p : {pt(-0.2, -0.2), pt(0, -0.2), pt(-0.1, 0)}) ASSERT_EQ(d.click(p), ObstacleClickResult::PointAdded);
    EXPECT_EQ(d.finishPolygon(), ObstacleClickResult::ObstacleChanged);
    EXPECT_EQ(d.map().obstacles.size(), 1U);
    EXPECT_EQ(d.map().nextObstacleId, 2U);
    expectVertices(d, ObstacleId{1}, {pt(-0.2, -0.2), pt(0, -0.2), pt(-0.1, 0)});
    EXPECT_FALSE(d.replacing());
    for (const auto p : {pt(0.2, 0.2), pt(0.3, 0.2), pt(0.3, 0.25)}) ASSERT_EQ(d.click(p), ObstacleClickResult::PointAdded);
    EXPECT_EQ(d.finishPolygon(), ObstacleClickResult::ObstacleAdded);
    EXPECT_EQ(d.map().obstacles.size(), 2U);
}

TEST(ObstacleDraftTest, RedrawWithoutSelectionAddsAndRemovedIdsAreNotReused)
{
    auto d = draft();
    d.setTool(ObstacleTool::Rectangle, true);
    EXPECT_FALSE(d.replacing());
    ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::ObstacleAdded);
    EXPECT_TRUE(d.removeSelected());
    EXPECT_FALSE(d.removeSelected());
    EXPECT_TRUE(d.map().obstacles.empty());
    EXPECT_EQ(d.mapRevision(), 2U);
    ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::ObstacleAdded);
    EXPECT_EQ(d.selected(), ObstacleId{2});
}

TEST(ObstacleDraftTest, CapacityAndVertexLimitsAreEnforced)
{
    auto d = draft();
    d.setTool(ObstacleTool::Rectangle);
    for (std::size_t i = 0; i < kMaxObstacles; ++i) {
        ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
        ASSERT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::ObstacleAdded) << i;
    }
    ASSERT_EQ(d.click(pt(0, 0)), ObstacleClickResult::PointAdded);
    EXPECT_EQ(d.click(pt(0.1, 0.1)), ObstacleClickResult::CapacityExceeded);
    EXPECT_EQ(d.map().obstacles.size(), kMaxObstacles);

    auto p = draft();
    p.setTool(ObstacleTool::Polygon);
    for (std::size_t i = 0; i < kMaxObstacleVertices; ++i)
        ASSERT_EQ(p.click(pt(-0.4 + 0.003 * static_cast<double>(i), 0)), ObstacleClickResult::PointAdded);
    EXPECT_EQ(p.click(pt(0.45, 0.1)), ObstacleClickResult::TooManyVertices);
    EXPECT_EQ(p.pendingPoints().size(), kMaxObstacleVertices);
}

TEST(ObstacleDraftTest, RectangleFromCornersOrdersCounterclockwiseFromMinimum)
{
    const auto r = rectangleFromCorners(pt(0.3, -0.1), pt(-0.2, 0.4));
    ASSERT_EQ(r.size(), 4U);
    EXPECT_DOUBLE_EQ(r[0].x.value, -0.2);
    EXPECT_DOUBLE_EQ(r[0].y.value, -0.1);
    EXPECT_DOUBLE_EQ(r[2].x.value, 0.3);
    EXPECT_DOUBLE_EQ(r[2].y.value, 0.4);
}

} // namespace
} // namespace micro_robot
