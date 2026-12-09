#include "world/ObstacleMapFile.hpp"
#include "world/WorldModel.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace micro_robot {
namespace {

const WorkspaceBounds kBounds{Meters{1.0}, Meters{0.6}, {Meters{-0.5}, Meters{-0.3}}};
const std::string kFrame = "frame \"A\" żółć";

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

Obstacle makeObstacle(std::uint64_t id, std::vector<WorldPoint2D> vertices, const WorkspaceBounds& bounds = kBounds)
{
    auto validation = ObstaclePolygon::validate(std::move(vertices), bounds);
    if (!validation) throw std::logic_error("invalid fixture polygon");
    return {ObstacleId{id}, std::move(*validation.polygon)};
}

ObstacleMap sampleMap()
{
    ObstacleMap map{kFrame, kBounds, 9, {}};
    // Coordinates that need all 17 significant digits to round-trip.
    map.obstacles.emplace(ObstacleId{2}, makeObstacle(2, {pt(0.1, 0.2), pt(1.0 / 3.0, 0.2),
                                                          pt(1.0 / 3.0, 0.29999999999999999), pt(0.1, 0.25)}));
    map.obstacles.emplace(ObstacleId{7}, makeObstacle(7, {pt(-0.5, -0.3), pt(-0.4, -0.3),
                                                          pt(-0.45, -std::numbers::pi / 20)}));
    return map;
}

void expectSameMap(const ObstacleMap& actual, const ObstacleMap& expected)
{
    EXPECT_EQ(actual.frameId, expected.frameId);
    EXPECT_TRUE(actual.bounds == expected.bounds);
    EXPECT_EQ(actual.nextObstacleId, expected.nextObstacleId);
    ASSERT_EQ(actual.obstacles.size(), expected.obstacles.size());
    for (const auto& [id, obstacle] : expected.obstacles) {
        ASSERT_TRUE(actual.obstacles.contains(id)) << id.value();
        EXPECT_EQ(actual.obstacles.at(id).id, id);
        // Exact equality: bitwise-identical coordinates and area.
        EXPECT_TRUE(actual.obstacles.at(id).polygon == obstacle.polygon) << id.value();
    }
}

std::string header(std::uint64_t nextId, std::uint64_t count)
{
    return "micro_robot_obstacles 1\nframe \"f\"\ndimensions 1 1\nminimum 0 0\nnext_id " + std::to_string(nextId)
        + "\ncount " + std::to_string(count) + "\n";
}

std::string rejectionOf(const std::string& text)
{
    const auto result = parseObstacleMap(text);
    EXPECT_FALSE(result.map) << text;
    return result.error;
}

// ------------------------------------------------------------------- codec

TEST(ObstacleMapFileTest, RoundTripPreservesFrameSignedBoundsAllocatorAndExactCoordinates)
{
    const auto map = sampleMap();
    const auto text = serializeObstacleMap(map);
    EXPECT_EQ(text.rfind("micro_robot_obstacles 1\n", 0), 0U);
    const auto parsed = parseObstacleMap(text);
    ASSERT_TRUE(parsed.map) << parsed.error;
    EXPECT_TRUE(parsed.error.empty());
    expectSameMap(*parsed.map, map);
    // Serialization is canonical: a second round trip produces identical bytes.
    EXPECT_EQ(serializeObstacleMap(*parsed.map), text);
}

TEST(ObstacleMapFileTest, EmptyMapRoundTrips)
{
    const ObstacleMap empty{"empty-frame", kBounds, 1, {}};
    const auto parsed = parseObstacleMap(serializeObstacleMap(empty));
    ASSERT_TRUE(parsed.map) << parsed.error;
    expectSameMap(*parsed.map, empty);
}

TEST(ObstacleMapFileTest, ClockwiseFilePolygonIsNormalizedOnLoad)
{
    const auto parsed = parseObstacleMap(header(2, 1) + "obstacle 1 4 0 0 0 0.5 0.5 0.5 0.5 0\n");
    ASSERT_TRUE(parsed.map) << parsed.error;
    const auto& vertices = parsed.map->obstacles.at(ObstacleId{1}).polygon.vertices();
    ASSERT_EQ(vertices.size(), 4U);
    EXPECT_DOUBLE_EQ(vertices[0].x.value, 0.5);
    EXPECT_DOUBLE_EQ(vertices[0].y.value, 0.0);
}

TEST(ObstacleMapFileTest, LargestAllowedMapFitsTheByteLimit)
{
    const WorkspaceBounds bounds{Meters{1.0}, Meters{1.0}, {Meters{-0.5}, Meters{-0.5}}};
    ObstacleMap map{"max", bounds, kMaxObstacles + 1, {}};
    for (std::uint64_t id = 1; id <= kMaxObstacles; ++id) {
        std::vector<WorldPoint2D> vertices;
        // Irrational radii and angles force maximum-length decimal output.
        const double radius = 0.4 - static_cast<double>(id) * 1e-3 / std::numbers::sqrt2;
        for (std::size_t i = 0; i < kMaxObstacleVertices; ++i) {
            const double angle = -std::numbers::pi + 2 * std::numbers::pi * static_cast<double>(i)
                / static_cast<double>(kMaxObstacleVertices) + 1e-7 * std::numbers::e;
            vertices.push_back(pt(radius * std::cos(angle) - 1e-9, radius * std::sin(angle) - 1e-9));
        }
        map.obstacles.emplace(ObstacleId{id}, makeObstacle(id, std::move(vertices), bounds));
    }
    const auto text = serializeObstacleMap(map);
    EXPECT_LE(text.size(), MaximumObstacleMapBytes);
    const auto parsed = parseObstacleMap(text);
    ASSERT_TRUE(parsed.map) << parsed.error;
    EXPECT_EQ(parsed.map->obstacles.size(), kMaxObstacles);
}

TEST(ObstacleMapFileTest, SerializingAnInvalidMapThrows)
{
    auto map = sampleMap();
    map.frameId.clear();
    EXPECT_THROW((void)serializeObstacleMap(map), std::invalid_argument);
    map = sampleMap();
    map.nextObstacleId = 7; // Not above the largest stored ID.
    EXPECT_THROW((void)serializeObstacleMap(map), std::invalid_argument);
    map = sampleMap();
    map.bounds = WorkspaceBounds{Meters{1}, Meters{1}}; // Obstacle 7 lies at negative X.
    EXPECT_THROW((void)serializeObstacleMap(map), std::invalid_argument);
    map = sampleMap();
    map.obstacles.emplace(ObstacleId{3}, makeObstacle(4, {pt(0, 0), pt(0.1, 0), pt(0, 0.1)}));
    EXPECT_THROW((void)serializeObstacleMap(map), std::invalid_argument);
}

TEST(ObstacleMapFileTest, MalformedHeadersAndBoundsAreRejected)
{
    EXPECT_FALSE(rejectionOf("").empty());
    EXPECT_FALSE(rejectionOf(std::string(MaximumObstacleMapBytes + 1, ' ')).empty());
    EXPECT_FALSE(rejectionOf("micro_robot_workspace 1\n").empty());
    EXPECT_FALSE(rejectionOf("micro_robot_obstacles 2\nframe \"f\"\ndimensions 1 1\nminimum 0 0\nnext_id 1\ncount 0\n").empty());
    EXPECT_FALSE(rejectionOf("micro_robot_obstacles 1\nframe f\ndimensions 1 1\nminimum 0 0\nnext_id 1\ncount 0\n").empty());
    EXPECT_FALSE(rejectionOf("micro_robot_obstacles 1\nframe \"\"\ndimensions 1 1\nminimum 0 0\nnext_id 1\ncount 0\n").empty());
    for (const char* bounds : {"dimensions 0 1\nminimum 0 0", "dimensions -1 1\nminimum 0 0", "dimensions nan 1\nminimum 0 0",
                               "dimensions inf 1\nminimum 0 0", "dimensions 1e999 1\nminimum 0 0", "dimensions 1 1\nminimum 0",
                               "dimensions 1 1\nminimum x 0"}) {
        EXPECT_FALSE(rejectionOf(std::string("micro_robot_obstacles 1\nframe \"f\"\n") + bounds + "\nnext_id 1\ncount 0\n").empty())
            << bounds;
    }
}

TEST(ObstacleMapFileTest, IntegersMustBePlainUnsignedDecimals)
{
    EXPECT_FALSE(rejectionOf(header(1, 0).replace(header(1, 0).find("next_id 1"), 9, "next_id -1")).empty());
    EXPECT_FALSE(rejectionOf(header(1, 0).replace(header(1, 0).find("next_id 1"), 9, "next_id +1")).empty());
    EXPECT_FALSE(rejectionOf(header(1, 0).replace(header(1, 0).find("next_id 1"), 9, "next_id 0")).empty());
    EXPECT_FALSE(rejectionOf(header(1, 0).replace(header(1, 0).find("next_id 1"), 9, "next_id 99999999999999999999")).empty());
    EXPECT_FALSE(rejectionOf(header(1, 0).replace(header(1, 0).find("count 0"), 7, "count 0x0")).empty());
    EXPECT_FALSE(rejectionOf(header(3, 1) + "obstacle 1.0 3 0 0 0.5 0 0 0.5\n").empty());
}

TEST(ObstacleMapFileTest, OversizedCountsAreRejectedBeforeReadingRecords)
{
    EXPECT_FALSE(rejectionOf(header(1, kMaxObstacles + 1)).empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 " + std::to_string(kMaxObstacleVertices + 1) + "\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 18446744073709551615\n").empty());
}

TEST(ObstacleMapFileTest, EachCoordinateTokenMustParseInFull)
{
    // Control: the same triangle with separated coordinates is accepted, signs included.
    EXPECT_TRUE(parseObstacleMap(header(2, 1) + "obstacle 1 3 0 0 0.5 0 0.2 +0.5\n").map);
    // A stream read would split these into two valid coordinates.
    for (const char* vertices : {"0 0 0.5 0 0.2+0.5", "0 0 0.5 0 0.1-0.1 0.5", "0 0 0.5 0 0.2 0.5x"}) {
        const auto record = std::string("obstacle 1 3 ") + vertices + "\n";
        EXPECT_FALSE(rejectionOf(header(2, 1) + record).empty()) << vertices;
    }
    for (const char* bounds : {"dimensions 1+1\nminimum 0 0", "dimensions 1 1\nminimum 0-0", "dimensions 1 1e0e0\nminimum 0 0"}) {
        EXPECT_FALSE(rejectionOf(std::string("micro_robot_obstacles 1\nframe \"f\"\n") + bounds + "\nnext_id 1\ncount 0\n").empty())
            << bounds;
    }
}

TEST(ObstacleMapFileTest, InvalidRecordsRejectTheWholeFile)
{
    const std::string good = "obstacle 1 3 0 0 0.5 0 0 0.5\n";
    EXPECT_TRUE(parseObstacleMap(header(2, 1) + good).map);
    // Count says two records, one present (truncated file).
    EXPECT_FALSE(rejectionOf(header(3, 2) + good).empty());
    // Extra record beyond the count.
    EXPECT_FALSE(rejectionOf(header(3, 1) + good + "obstacle 2 3 0 0 0.5 0 0 0.5\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + good + "junk\n").empty());
    // Duplicate and reserved IDs, allocator not above the stored IDs.
    EXPECT_FALSE(rejectionOf(header(3, 2) + good + good).empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 0 3 0 0 0.5 0 0 0.5\n").empty());
    EXPECT_FALSE(rejectionOf(header(1, 1) + good).empty());
    // Geometry: missing coordinate, non-finite, outside bounds, self-intersecting, degenerate.
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 3 0 0 0.5 0 0\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 3 0 0 nan 0 0 0.5\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 3 0 0 1.5 0 0 0.5\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 4 0 0 0.5 0.5 0.5 0 0 0.5\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 3 0 0 0.5 0 1 0\n").empty());
    EXPECT_FALSE(rejectionOf(header(2, 1) + "obstacle 1 0\n").empty());
}

// --------------------------------------------------------------- world load

struct FramedWorld {
    WorldModel world;
    FramedWorld() { world.setWorkspaceFrame(kBounds, kFrame); }
};

TEST(ObstacleMapLoadTest, ModelMapRoundTripsThroughTextIntoAnotherModel)
{
    FramedWorld source;
    ASSERT_TRUE(source.world.addObstacle({pt(0, 0), pt(0.1, 0), pt(0, 0.1)}));
    const auto removed = *source.world.addObstacle({pt(0.2, 0), pt(0.3, 0), pt(0.2, 0.1)}).id;
    ASSERT_TRUE(source.world.addObstacle({pt(-0.2, 0), pt(-0.1, 0), pt(-0.2, 0.1)}));
    ASSERT_TRUE(source.world.removeObstacle(removed));
    const auto saved = source.world.obstacleMap();
    ASSERT_TRUE(saved);
    EXPECT_EQ(saved->nextObstacleId, 4U);

    FramedWorld target;
    const auto parsed = parseObstacleMap(serializeObstacleMap(*saved));
    ASSERT_TRUE(parsed.map) << parsed.error;
    const auto revision = target.world.obstacleRevision();
    const auto loaded = target.world.loadObstacles(*parsed.map);
    ASSERT_TRUE(loaded) << loaded.error;
    EXPECT_GT(target.world.obstacleRevision(), revision);
    expectSameMap(*target.world.obstacleMap(), *saved);
    // The allocator advanced past every saved ID, including the removed one.
    EXPECT_EQ(target.world.addObstacle({pt(0, 0.2), pt(0.1, 0.2), pt(0, 0.25)}).id, ObstacleId{4});
}

TEST(ObstacleMapLoadTest, LoadReplacesObstaclesAndNeverMovesTheAllocatorBackwards)
{
    FramedWorld f;
    for (int i = 0; i < 5; ++i) ASSERT_TRUE(f.world.addObstacle({pt(0, 0), pt(0.1, 0), pt(0, 0.1)}));
    ObstacleMap map{kFrame, kBounds, 3, {}};
    map.obstacles.emplace(ObstacleId{2}, makeObstacle(2, {pt(0.2, 0), pt(0.3, 0), pt(0.2, 0.1)}));
    ASSERT_TRUE(f.world.loadObstacles(map));
    EXPECT_EQ(f.world.obstacleCount(), 1U);
    EXPECT_TRUE(f.world.obstacle(ObstacleId{2}));
    EXPECT_FALSE(f.world.obstacle(ObstacleId{1}));
    EXPECT_EQ(f.world.obstacleMap()->nextObstacleId, 6U);
    EXPECT_EQ(f.world.addObstacle({pt(0, 0), pt(0.1, 0), pt(0, 0.1)}).id, ObstacleId{6});
}

TEST(ObstacleMapLoadTest, RejectedLoadsLeaveObstaclesRevisionAndAllocatorUnchanged)
{
    FramedWorld f;
    const auto kept = *f.world.addObstacle({pt(0, 0), pt(0.1, 0), pt(0, 0.1)}).id;
    const auto before = f.world.obstacleMap();
    const auto revision = f.world.obstacleRevision();
    const auto expectUnchanged = [&] {
        EXPECT_EQ(f.world.obstacleRevision(), revision);
        expectSameMap(*f.world.obstacleMap(), *before);
        EXPECT_TRUE(f.world.obstacle(kept));
    };

    auto otherFrame = sampleMap();
    otherFrame.frameId = "another-frame";
    EXPECT_EQ(f.world.loadObstacles(otherFrame).status, ObstacleLoadStatus::WrongFrame);
    expectUnchanged();

    auto otherBounds = sampleMap();
    otherBounds.bounds = WorkspaceBounds{Meters{1.0}, Meters{0.6}, {Meters{-0.5}, Meters{-0.29}}};
    otherBounds.obstacles.erase(ObstacleId{7});
    EXPECT_EQ(f.world.loadObstacles(otherBounds).status, ObstacleLoadStatus::WrongFrame);
    expectUnchanged();

    auto invalid = sampleMap();
    invalid.nextObstacleId = 2;
    const auto result = f.world.loadObstacles(invalid);
    EXPECT_EQ(result.status, ObstacleLoadStatus::InvalidMap);
    EXPECT_FALSE(result.error.empty());
    expectUnchanged();

    WorldModel unframed;
    EXPECT_EQ(unframed.loadObstacles(sampleMap()).status, ObstacleLoadStatus::NoWorkspaceFrame);
    EXPECT_FALSE(unframed.obstacleMap());
    unframed.setWorkspaceBounds(kBounds);
    EXPECT_EQ(unframed.loadObstacles(sampleMap()).status, ObstacleLoadStatus::NoWorkspaceFrame);
    EXPECT_EQ(unframed.obstacleCount(), 0U);
}

} // namespace
} // namespace micro_robot
