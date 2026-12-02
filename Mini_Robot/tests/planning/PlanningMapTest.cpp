#include "planning/PlanningMap.hpp"
#include "world/WorldModel.hpp"

#include "PlanningTestGeometry.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

using namespace planning_test;

// Signed table with partial last column and row at 5 mm.
const WorkspaceBounds kUneven{Meters{0.1013}, Meters{0.0617}, {Meters{-0.0431}, Meters{-0.0217}}};
const GridSpec kSpec{Meters{0.005}, GridConnectivity::Eight};
const RobotFootprint kFootprint{Meters{0.008}, Meters{0.002}};

ObstacleSet frameWith(const std::vector<std::vector<WorldPoint2D>>& shapes)
{
    WorldModel world;
    world.setWorkspaceFrame(kUneven, "frame-A");
    for (const auto& shape : shapes) {
        if (!world.addObstacle(shape)) throw std::logic_error("test obstacle rejected");
    }
    return world.obstacles();
}

TEST(PlanningMapTest, ComposesRasterBlockedCellsAndClearanceForTheFrame)
{
    const ObstacleSet obstacles = frameWith({{pt(-0.02, -0.01), pt(0.01, -0.01), pt(0.01, 0.015), pt(-0.02, 0.015)}});
    const auto built = PlanningMap::build(obstacles, kSpec);
    ASSERT_TRUE(built);
    const PlanningMap& map = *built.map;

    EXPECT_EQ(map.key(), *planningMapKey(obstacles, kSpec));
    EXPECT_EQ(map.key().frameId, "frame-A");
    EXPECT_EQ(map.key().obstacleRevision, obstacles.revision);

    // The original grid is exactly the 90b raster, boundary and manual provenance included.
    const auto raster = OccupancyMap::build(obstacles, kSpec);
    ASSERT_TRUE(raster);
    EXPECT_EQ(map.occupancy().classes().values(), raster.map->classes().values());
    EXPECT_EQ(map.occupancy().provenance().values(), raster.map->provenance().values());
    EXPECT_GT(map.occupancy().boundaryCells(), 0U);
    EXPECT_GT(map.occupancy().manualCells(), 0U);

    // Every non-Free cell blocks, and the field is built from exactly those cells.
    for (std::uint32_t value = 0; value < map.layout().cellCount(); ++value) {
        const CellId cell{value};
        ASSERT_EQ(map.blocked().at(cell) != 0, map.occupancy().classes().at(cell) != CellClass::Free);
    }
    const auto field = ClearanceField::build(map.layout(), map.blocked());
    ASSERT_TRUE(field);
    EXPECT_EQ(map.clearance()->field().values(), field->field().values());
    EXPECT_EQ(map.inflated(kFootprint).values(), field->inflate(kFootprint).values());

    // The inflated diagnostic is never smaller than the raw blocked grid.
    const auto inflated = map.inflated(kFootprint);
    std::size_t raw = 0;
    std::size_t grown = 0;
    for (std::size_t i = 0; i < inflated.size(); ++i) {
        raw += map.blocked().values()[i];
        grown += inflated.values()[i];
        ASSERT_GE(inflated.values()[i], map.blocked().values()[i]);
    }
    EXPECT_GT(grown, raw);
}

TEST(PlanningMapTest, CheckerSharesTheMapFieldAndRule)
{
    const auto built = PlanningMap::build(frameWith({}), kSpec);
    ASSERT_TRUE(built);
    const auto checker = built.map->checker(kFootprint, {{pt(0.0, 0.0), Meters{0.005}}});
    ASSERT_TRUE(checker);
    EXPECT_EQ(&checker.checker->field(), built.map->clearance().get());
    EXPECT_EQ(checker.checker->discs().size(), 1U);
    EXPECT_EQ(built.map->checker({Meters{-1.0}, Meters{0.0}}).error, CollisionCheckerError::InvalidFootprint);
    // The checker keeps the field alive after the map is gone.
    auto map = built.map;
    const auto standalone = map->checker(kFootprint);
    const auto* field = map->clearance().get();
    map.reset();
    EXPECT_EQ(&standalone.checker->field(), field);
}

TEST(PlanningMapTest, BuildFailuresAreExplicit)
{
    const auto noFrame = PlanningMap::build(ObstacleSet{}, kSpec);
    EXPECT_FALSE(noFrame);
    EXPECT_EQ(noFrame.error, OccupancyMapError::NoObstacleFrame);
    EXPECT_FALSE(planningMapKey(ObstacleSet{}, kSpec));

    const auto invalid = PlanningMap::build(frameWith({}), GridSpec{Meters{0.0001}, GridConnectivity::Eight});
    EXPECT_FALSE(invalid);
    EXPECT_EQ(invalid.error, OccupancyMapError::InvalidLayout);
    EXPECT_EQ(invalid.layoutError, GridLayoutError::CellSizeOutOfRange);

    // A polygon validated for larger bounds than the frame it claims.
    ObstacleSet foreign = frameWith({});
    const WorkspaceBounds larger{Meters{1.0}, Meters{1.0}, {Meters{-0.5}, Meters{-0.5}}};
    foreign.obstacles.emplace(ObstacleId{9}, Obstacle{ObstacleId{9}, rectangle(0.2, 0.2, 0.3, 0.3, larger)});
    const auto outside = PlanningMap::build(foreign, kSpec);
    EXPECT_FALSE(outside);
    EXPECT_EQ(outside.error, OccupancyMapError::ObstacleOutsideBounds);
}

TEST(PlanningMapTest, KeyIgnoresRobotStateAndFollowsGeometryInputs)
{
    using namespace std::chrono_literals;
    WorldModel world;
    world.setWorkspaceFrame(kUneven, "frame-A");
    ASSERT_TRUE(world.addObstacle({pt(-0.02, -0.01), pt(0.01, -0.01), pt(0.01, 0.015)}));
    const auto before = planningMapKey(world.obstacles(), kSpec);

    // Robot registration and pose updates are metadata for the map.
    ASSERT_TRUE(world.registerRobot(RobotId{1}, Timestamp{1s}));
    ASSERT_EQ(world.updatePose(RobotId{1}, Pose2D{Meters{0.0}, Meters{0.0}, Radians{0.0}}, Timestamp{2s}),
              PoseUpdateResult::Applied);
    EXPECT_EQ(planningMapKey(world.obstacles(), kSpec), before);

    // An identical change is applied without advancing the revision.
    ASSERT_TRUE(world.changeObstacle(ObstacleId{1}, world.obstacle(ObstacleId{1})->polygon.vertices()));
    EXPECT_EQ(planningMapKey(world.obstacles(), kSpec), before);

    // Geometry, frame and grid spec changes all change the key.
    ASSERT_TRUE(world.addObstacle({pt(0.03, 0.02), pt(0.05, 0.02), pt(0.05, 0.03)}));
    EXPECT_NE(planningMapKey(world.obstacles(), kSpec), before);
    EXPECT_NE(planningMapKey(world.obstacles(), GridSpec{Meters{0.01}, GridConnectivity::Eight}),
              planningMapKey(world.obstacles(), kSpec));
    world.setWorkspaceFrame(kUneven, "frame-B");
    EXPECT_NE(planningMapKey(world.obstacles(), kSpec)->frameId, before->frameId);
}

} // namespace
} // namespace micro_robot
