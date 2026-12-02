#include "world/WorldModel.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;

const WorkspaceBounds kTable{Meters{1.0}, Meters{0.6}, {Meters{-0.5}, Meters{-0.3}}};
constexpr const char* kFrame = "obstacle-test-frame";

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

std::vector<WorldPoint2D> ccwSquare(double x, double y, double side)
{
    return {pt(x, y), pt(x + side, y), pt(x + side, y + side), pt(x, y + side)};
}

std::vector<WorldPoint2D> cwSquare(double x, double y, double side)
{
    return {pt(x, y), pt(x, y + side), pt(x + side, y + side), pt(x + side, y)};
}

std::optional<ObstacleGeometryError> errorOf(std::vector<WorldPoint2D> vertices,
                                             const WorkspaceBounds& bounds = kTable)
{
    return ObstaclePolygon::validate(std::move(vertices), bounds).error;
}

void expectSameVertices(const std::vector<WorldPoint2D>& actual, const std::vector<WorldPoint2D>& expected)
{
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual[i].x.value, expected[i].x.value) << "vertex " << i;
        EXPECT_DOUBLE_EQ(actual[i].y.value, expected[i].y.value) << "vertex " << i;
    }
}

struct FramedWorld {
    WorldModel world;
    FramedWorld() { world.setWorkspaceFrame(kTable, kFrame); }
};

// ----------------------------------------------------------------- geometry

TEST(ObstaclePolygonTest, CounterclockwiseInputIsKeptAsSuppliedWithPositiveArea)
{
    const auto input = ccwSquare(0.0, 0.0, 0.1);
    const auto result = ObstaclePolygon::validate(input, kTable);
    ASSERT_TRUE(result);
    EXPECT_FALSE(result.error);
    expectSameVertices(result.polygon->vertices(), input);
    EXPECT_NEAR(result.polygon->areaSquareMeters(), 0.01, 1e-15);
}

TEST(ObstaclePolygonTest, ClockwiseInputIsNormalizedToCounterclockwise)
{
    const auto result = ObstaclePolygon::validate(cwSquare(0.0, 0.0, 0.1), kTable);
    ASSERT_TRUE(result);
    const std::vector<WorldPoint2D> reversed{pt(0.1, 0.0), pt(0.1, 0.1), pt(0.0, 0.1), pt(0.0, 0.0)};
    expectSameVertices(result.polygon->vertices(), reversed);
    EXPECT_NEAR(result.polygon->areaSquareMeters(), 0.01, 1e-15);
}

TEST(ObstaclePolygonTest, ConcaveSimplePolygonAndCollinearForwardVertexAreValid)
{
    // L-shape with an extra collinear vertex on the bottom edge.
    const std::vector<WorldPoint2D> lShape{pt(0, 0), pt(0.1, 0), pt(0.2, 0), pt(0.2, 0.1),
                                           pt(0.1, 0.1), pt(0.1, 0.2), pt(0, 0.2)};
    const auto result = ObstaclePolygon::validate(lShape, kTable);
    ASSERT_TRUE(result) << static_cast<int>(*result.error);
    EXPECT_NEAR(result.polygon->areaSquareMeters(), 0.03, 1e-15);
}

TEST(ObstaclePolygonTest, VertexCountIsBounded)
{
    EXPECT_EQ(errorOf({}), ObstacleGeometryError::TooFewVertices);
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0)}), ObstacleGeometryError::TooFewVertices);

    // Regular polygons with the maximum and one more vertex.
    const auto regular = [](std::size_t n) {
        std::vector<WorldPoint2D> vertices;
        for (std::size_t i = 0; i < n; ++i) {
            const double angle = 2 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(n);
            vertices.push_back(pt(0.2 * std::cos(angle), 0.2 * std::sin(angle)));
        }
        return vertices;
    };
    EXPECT_TRUE(ObstaclePolygon::validate(regular(kMaxObstacleVertices), kTable));
    EXPECT_EQ(errorOf(regular(kMaxObstacleVertices + 1)), ObstacleGeometryError::TooManyVertices);
}

TEST(ObstaclePolygonTest, NonFiniteCoordinatesAreRejected)
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ(errorOf({pt(0, 0), pt(nan, 0), pt(0, 0.1)}), ObstacleGeometryError::NonFiniteVertex);
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0), pt(0, inf)}), ObstacleGeometryError::NonFiniteVertex);
    EXPECT_EQ(errorOf({pt(0, 0), pt(-inf, 0), pt(0, 0.1)}), ObstacleGeometryError::NonFiniteVertex);
}

TEST(ObstaclePolygonTest, VerticesMustLieInsideClosedSignedWorkspaceBounds)
{
    // The table spans X [-0.5, 0.5] and Y [-0.3, 0.3]; the closed boundary is allowed.
    const std::vector<WorldPoint2D> fullTable{pt(-0.5, -0.3), pt(0.5, -0.3), pt(0.5, 0.3), pt(-0.5, 0.3)};
    EXPECT_TRUE(ObstaclePolygon::validate(fullTable, kTable));
    EXPECT_EQ(errorOf(ccwSquare(0.45, 0.0, 0.1)), ObstacleGeometryError::OutOfBounds);
    EXPECT_EQ(errorOf(ccwSquare(-0.6, -0.2, 0.2)), ObstacleGeometryError::OutOfBounds);
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0), pt(0.1, 0.300001)}), ObstacleGeometryError::OutOfBounds);
    // The legacy zero-minimum frame rejects negative coordinates.
    EXPECT_EQ(errorOf(ccwSquare(-0.05, 0.0, 0.1), WorkspaceBounds{Meters{1}, Meters{1}}),
              ObstacleGeometryError::OutOfBounds);
}

TEST(ObstaclePolygonTest, RepeatedVerticesIncludingClosingDuplicateAreRejected)
{
    EXPECT_EQ(errorOf({pt(0, 0), pt(0, 0), pt(0.1, 0), pt(0, 0.1)}), ObstacleGeometryError::DuplicateVertex);
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0), pt(0, 0.1), pt(0, 0)}), ObstacleGeometryError::DuplicateVertex);
    // Two lobes pinched at one shared, non-consecutive vertex.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0), pt(0.1, 0.1), pt(0, 0), pt(-0.1, 0), pt(-0.1, -0.1)}),
              ObstacleGeometryError::DuplicateVertex);
}

TEST(ObstaclePolygonTest, CrossingTouchingAndOverlappingEdgesAreSelfIntersecting)
{
    // Bow-tie: edges 0-1 and 2-3 cross.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0.1), pt(0.1, 0), pt(0, 0.1)}), ObstacleGeometryError::SelfIntersecting);
    // A vertex lies on a non-adjacent edge.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.2, 0), pt(0.2, 0.2), pt(0.1, 0), pt(0, 0.2)}),
              ObstacleGeometryError::SelfIntersecting);
    // Collinear overlap of two non-adjacent edges along y = 0.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.2, 0), pt(0.2, 0.1), pt(0.15, 0.1), pt(0.15, 0), pt(0.05, 0),
                       pt(0.05, 0.1), pt(0, 0.1)}),
              ObstacleGeometryError::SelfIntersecting);
    // A spike folding back along its incoming edge.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.2, 0), pt(0.1, 0), pt(0.1, 0.1)}), ObstacleGeometryError::SelfIntersecting);
    // All vertices on one line: the closing edge folds back over the others.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.1, 0), pt(0.2, 0)}), ObstacleGeometryError::SelfIntersecting);
}

TEST(ObstaclePolygonTest, NegligibleAreaIsDegenerate)
{
    // About 0.5 mm × 1 mm triangle, below the 1 mm² limit.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.001, 0), pt(0, 0.0005)}), ObstacleGeometryError::Degenerate);
    // A sliver: long and nearly flat, but not exactly collinear.
    EXPECT_EQ(errorOf({pt(0, 0), pt(0.2, 0), pt(0.1, 1e-6)}), ObstacleGeometryError::Degenerate);
    // Just above the limit is accepted.
    EXPECT_TRUE(ObstaclePolygon::validate({pt(0, 0), pt(0.002, 0), pt(0, 0.0011)}, kTable));
}

// ------------------------------------------------------------- world model

TEST(WorldObstacleTest, EditingRequiresAnInstalledWorkspaceFrame)
{
    WorldModel world;
    const auto expectNoFrame = [&world] {
        EXPECT_EQ(world.addObstacle(ccwSquare(0, 0, 0.1)).status, ObstacleEditStatus::NoWorkspaceFrame);
        EXPECT_EQ(world.changeObstacle(ObstacleId{1}, ccwSquare(0, 0, 0.1)).status,
                  ObstacleEditStatus::NoWorkspaceFrame);
        EXPECT_EQ(world.removeObstacle(ObstacleId{1}).status, ObstacleEditStatus::NoWorkspaceFrame);
        EXPECT_FALSE(world.obstacles().frame);
        EXPECT_EQ(world.obstacleCount(), 0U);
    };
    expectNoFrame();
    // Dimensions-only bounds carry no frame identity.
    world.setWorkspaceBounds(kTable);
    expectNoFrame();
    EXPECT_EQ(world.obstacleRevision(), 0U);
}

TEST(WorldObstacleTest, AddAssignsIncreasingIdsAndStoresNormalizedPolygon)
{
    FramedWorld f;
    // Binding the first frame is itself a revision of the (empty) obstacle set.
    EXPECT_EQ(f.world.obstacleRevision(), 1U);
    const auto first = f.world.addObstacle(cwSquare(0, 0, 0.1));
    const auto second = f.world.addObstacle(ccwSquare(-0.3, -0.2, 0.05));
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    EXPECT_FALSE(first.geometryError);
    EXPECT_EQ(first.id, ObstacleId{1});
    EXPECT_EQ(second.id, ObstacleId{2});
    EXPECT_EQ(f.world.obstacleCount(), 2U);
    EXPECT_EQ(f.world.obstacleRevision(), 3U);

    const auto stored = f.world.obstacle(*first.id);
    ASSERT_TRUE(stored);
    EXPECT_EQ(stored->id, *first.id);
    EXPECT_GT(stored->polygon.areaSquareMeters(), 0);
    expectSameVertices(stored->polygon.vertices(),
                       {pt(0.1, 0.0), pt(0.1, 0.1), pt(0.0, 0.1), pt(0.0, 0.0)});
    EXPECT_FALSE(f.world.obstacle(ObstacleId{3}));
}

TEST(WorldObstacleTest, RejectedAddReportsGeometryAndLeavesModelUnchanged)
{
    FramedWorld f;
    ASSERT_TRUE(f.world.addObstacle(ccwSquare(0, 0, 0.1)));
    const auto before = f.world.obstacles();

    const auto bowTie = f.world.addObstacle({pt(0, 0), pt(0.1, 0.1), pt(0.1, 0), pt(0, 0.1)});
    EXPECT_EQ(bowTie.status, ObstacleEditStatus::InvalidGeometry);
    EXPECT_EQ(bowTie.geometryError, ObstacleGeometryError::SelfIntersecting);
    EXPECT_FALSE(bowTie.id);
    EXPECT_EQ(f.world.addObstacle(ccwSquare(0.45, 0, 0.1)).geometryError, ObstacleGeometryError::OutOfBounds);

    EXPECT_EQ(f.world.obstacleRevision(), before.revision);
    EXPECT_EQ(f.world.obstacleCount(), 1U);
    // The allocator did not advance for rejected adds.
    EXPECT_EQ(f.world.addObstacle(ccwSquare(-0.2, 0, 0.1)).id, ObstacleId{2});
}

TEST(WorldObstacleTest, ObstacleCountIsBoundedWithoutMutation)
{
    FramedWorld f;
    for (std::size_t i = 0; i < kMaxObstacles; ++i) {
        // Capacity is a count limit; overlapping obstacles are allowed.
        ASSERT_TRUE(f.world.addObstacle(ccwSquare(0, 0, 0.1))) << i;
    }
    const auto revision = f.world.obstacleRevision();
    const auto full = f.world.addObstacle(ccwSquare(0, 0, 0.1));
    EXPECT_EQ(full.status, ObstacleEditStatus::CapacityExceeded);
    EXPECT_EQ(f.world.obstacleCount(), kMaxObstacles);
    EXPECT_EQ(f.world.obstacleRevision(), revision);
    // Removing one frees capacity but its ID is not reused.
    ASSERT_TRUE(f.world.removeObstacle(ObstacleId{1}));
    EXPECT_EQ(f.world.addObstacle(ccwSquare(0, 0, 0.1)).id, ObstacleId{kMaxObstacles + 1});
}

TEST(WorldObstacleTest, ChangeKeepsIdentityAndOnlyRealChangesAdvanceRevision)
{
    FramedWorld f;
    const auto id = *f.world.addObstacle(ccwSquare(0, 0, 0.1)).id;
    const auto revision = f.world.obstacleRevision();

    const auto moved = f.world.changeObstacle(id, cwSquare(0.2, 0.1, 0.05));
    ASSERT_TRUE(moved);
    EXPECT_EQ(moved.id, id);
    EXPECT_EQ(f.world.obstacleRevision(), revision + 1);
    EXPECT_EQ(f.world.obstacleCount(), 1U);
    expectSameVertices(f.world.obstacle(id)->polygon.vertices(),
                       {pt(0.25, 0.1), pt(0.25, 0.15), pt(0.2, 0.15), pt(0.2, 0.1)});

    // Re-submitting the same input is accepted as a no-op.
    EXPECT_TRUE(f.world.changeObstacle(id, cwSquare(0.2, 0.1, 0.05)));
    EXPECT_EQ(f.world.obstacleRevision(), revision + 1);
}

TEST(WorldObstacleTest, RejectedChangeAndUnknownIdsLeaveModelUnchanged)
{
    FramedWorld f;
    const auto id = *f.world.addObstacle(ccwSquare(0, 0, 0.1)).id;
    const auto before = f.world.obstacles();

    const auto invalid = f.world.changeObstacle(id, {pt(0, 0), pt(0.1, 0)});
    EXPECT_EQ(invalid.status, ObstacleEditStatus::InvalidGeometry);
    EXPECT_EQ(invalid.geometryError, ObstacleGeometryError::TooFewVertices);
    EXPECT_EQ(f.world.changeObstacle(ObstacleId{99}, ccwSquare(0, 0, 0.05)).status,
              ObstacleEditStatus::UnknownObstacle);
    EXPECT_EQ(f.world.removeObstacle(ObstacleId{99}).status, ObstacleEditStatus::UnknownObstacle);

    const auto after = f.world.obstacles();
    EXPECT_EQ(after.revision, before.revision);
    ASSERT_EQ(after.obstacles.size(), 1U);
    EXPECT_TRUE(after.obstacles.at(id).polygon == before.obstacles.at(id).polygon);
}

TEST(WorldObstacleTest, RemovedIdsAreNeverReusedOrChangeable)
{
    FramedWorld f;
    const auto first = *f.world.addObstacle(ccwSquare(0, 0, 0.1)).id;
    const auto second = *f.world.addObstacle(ccwSquare(-0.3, 0, 0.1)).id;
    const auto removed = f.world.removeObstacle(first);
    ASSERT_TRUE(removed);
    EXPECT_EQ(removed.id, first);
    EXPECT_EQ(f.world.removeObstacle(first).status, ObstacleEditStatus::UnknownObstacle);
    EXPECT_EQ(f.world.changeObstacle(first, ccwSquare(0, 0, 0.1)).status, ObstacleEditStatus::UnknownObstacle);
    const auto third = f.world.addObstacle(ccwSquare(0, 0, 0.1));
    EXPECT_EQ(third.id, ObstacleId{second.value() + 1});
    EXPECT_EQ(f.world.obstacleCount(), 2U);
}

TEST(WorldObstacleTest, SnapshotsAreDetachedFrameBoundValuesOrderedById)
{
    FramedWorld f;
    const auto a = *f.world.addObstacle(ccwSquare(0, 0, 0.1)).id;
    const auto b = *f.world.addObstacle(ccwSquare(-0.3, 0, 0.1)).id;
    auto snapshot = f.world.snapshot();

    ASSERT_TRUE(snapshot.obstacles.frame);
    EXPECT_EQ(snapshot.obstacles.frame->frameId, kFrame);
    EXPECT_TRUE(snapshot.obstacles.frame->bounds == kTable);
    EXPECT_EQ(snapshot.obstacles.revision, f.world.obstacleRevision());
    ASSERT_EQ(snapshot.obstacles.obstacles.size(), 2U);
    EXPECT_EQ(snapshot.obstacles.obstacles.begin()->first, a);
    EXPECT_EQ(std::next(snapshot.obstacles.obstacles.begin())->first, b);

    ASSERT_TRUE(f.world.removeObstacle(a));
    ASSERT_TRUE(f.world.changeObstacle(b, ccwSquare(0.2, 0.1, 0.05)));
    EXPECT_EQ(snapshot.obstacles.obstacles.size(), 2U);
    expectSameVertices(snapshot.obstacles.obstacles.at(b).polygon.vertices(), ccwSquare(-0.3, 0, 0.1));

    snapshot.obstacles.obstacles.clear();
    EXPECT_EQ(f.world.obstacleCount(), 1U);
}

TEST(WorldObstacleTest, IdenticalFrameReinstallAndMeasurementClearingKeepObstacles)
{
    FramedWorld f;
    const auto id = *f.world.addObstacle(ccwSquare(0, 0, 0.1)).id;
    const auto revision = f.world.obstacleRevision();
    ASSERT_TRUE(f.world.registerRobot(RobotId{1}, Timestamp{1s}));
    ASSERT_EQ(f.world.updatePose(RobotId{1}, {Meters{0.1}, Meters{0.1}, Radians{0}}, Timestamp{2s}),
              PoseUpdateResult::Applied);

    f.world.clearMeasurements();
    f.world.setWorkspaceFrame(kTable, kFrame);
    EXPECT_TRUE(f.world.obstacle(id));
    EXPECT_EQ(f.world.obstacleRevision(), revision);
    // Robot measurements are still cleared by the frame installation itself.
    EXPECT_FALSE(f.world.robot(RobotId{1})->pose);
}

TEST(WorldObstacleTest, AnyOtherFrameOrBoundsChangeDropsObstaclesAndAdvancesRevision)
{
    const auto expectDropped = [](auto&& change) {
        FramedWorld f;
        ASSERT_TRUE(f.world.addObstacle(ccwSquare(0, 0, 0.1)));
        const auto revision = f.world.obstacleRevision();
        change(f.world);
        EXPECT_EQ(f.world.obstacleCount(), 0U);
        EXPECT_GT(f.world.obstacleRevision(), revision);
        EXPECT_TRUE(f.world.snapshot().obstacles.obstacles.empty());
        // IDs stay unique across the frame change.
        if (f.world.obstacles().frame) EXPECT_EQ(f.world.addObstacle(ccwSquare(0, 0, 0.1)).id, ObstacleId{2});
    };
    expectDropped([](WorldModel& w) { w.setWorkspaceFrame(kTable, "another-frame"); });
    expectDropped([](WorldModel& w) {
        w.setWorkspaceFrame(WorkspaceBounds{Meters{1.0}, Meters{0.6}, {Meters{-0.4}, Meters{-0.3}}}, kFrame);
    });
    expectDropped([](WorldModel& w) { w.setWorkspaceBounds(kTable); });
    expectDropped([](WorldModel& w) { w.setWorkspaceBounds(std::nullopt); });
}

} // namespace
} // namespace micro_robot
