#include "app/PlanningMapController.hpp"
#include "world/WorldModel.hpp"

#include <QSignalSpy>
#include <QTest>

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;

const WorkspaceBounds kTable{Meters{0.3}, Meters{0.2}, {Meters{-0.1}, Meters{-0.05}}};
const GridSpec kSpec{Meters{0.005}, GridConnectivity::Eight};
const RobotFootprint kFootprint{Meters{0.012}, Meters{0.004}};
constexpr int kWaitMs = 5000;

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

// Builder that holds every build until the test releases it, so supersede,
// coalesce and shutdown cases are deterministic without sleeps.
class Gate {
public:
    PlanningMapController::Builder builder()
    {
        return [this](const ObstacleSet& obstacles, const GridSpec& spec) {
            std::unique_lock lock{mutex_};
            revisions_.push_back(obstacles.revision);
            entered_.notify_all();
            released_.wait(lock, [this] { return permits_ > 0; });
            --permits_;
            lock.unlock();
            return PlanningMap::build(obstacles, spec);
        };
    }
    void release(int count = 1)
    {
        {
            std::lock_guard lock{mutex_};
            permits_ += count;
        }
        released_.notify_all();
    }
    // Waits until `count` builds have entered the builder.
    bool entered(std::size_t count)
    {
        std::unique_lock lock{mutex_};
        return entered_.wait_for(lock, std::chrono::milliseconds{kWaitMs},
                                 [&] { return revisions_.size() >= count; });
    }
    std::vector<std::uint64_t> revisions()
    {
        std::lock_guard lock{mutex_};
        return revisions_;
    }

private:
    std::mutex mutex_;
    std::condition_variable entered_;
    std::condition_variable released_;
    std::vector<std::uint64_t> revisions_;
    int permits_{};
};

struct World {
    WorldModel model;
    World() { model.setWorkspaceFrame(kTable, "frame-A"); }
    void add(double x, double y)
    {
        if (!model.addObstacle({pt(x, y), pt(x + 0.02, y), pt(x + 0.02, y + 0.02), pt(x, y + 0.02)})) {
            throw std::logic_error("test obstacle rejected");
        }
    }
};

bool settle(const PlanningMapController& maps)
{
    return QTest::qWaitFor([&] { return !maps.busy() && !maps.pending(); }, kWaitMs);
}

TEST(PlanningMapControllerTest, PublishesTheMapAndInflatedGridForTheInstalledFrame)
{
    World world;
    world.add(0.0, 0.0);
    PlanningMapController maps{kSpec, kFootprint};
    EXPECT_FALSE(maps.current());
    EXPECT_TRUE(maps.status().contains(QStringLiteral("no workspace frame")));

    QSignalSpy changed{&maps, &PlanningMapController::changed};
    maps.update(world.model.obstacles());
    EXPECT_TRUE(maps.pending());
    ASSERT_TRUE(settle(maps));
    ASSERT_TRUE(maps.current());
    EXPECT_GE(changed.count(), 2);

    const auto expected = PlanningMap::build(world.model.obstacles(), kSpec);
    EXPECT_EQ(maps.current()->key(), expected.map->key());
    EXPECT_EQ(maps.requestedKey(), expected.map->key());
    EXPECT_EQ(maps.current()->blocked().values(), expected.map->blocked().values());
    ASSERT_TRUE(maps.currentInflated());
    EXPECT_EQ(maps.currentInflated()->values(), expected.map->inflated(kFootprint).values());
    EXPECT_EQ(maps.publishedBuilds(), 1U);
    EXPECT_TRUE(maps.status().contains(QStringLiteral("60×40 cells at 5 mm"))) << maps.status().toStdString();
    EXPECT_TRUE(maps.status().contains(QStringLiteral("radius 12 mm + margin 4 mm")));
    maps.shutdown();
}

TEST(PlanningMapControllerTest, MetadataOnlyUpdatesKeepTheCurrentMapWithoutRebuilding)
{
    World world;
    world.add(0.0, 0.0);
    PlanningMapController maps{kSpec, kFootprint};
    maps.update(world.model.obstacles());
    ASSERT_TRUE(settle(maps));
    const auto published = maps.current();
    ASSERT_TRUE(published);

    ASSERT_TRUE(world.model.registerRobot(RobotId{1}, Timestamp{1s}));
    ASSERT_EQ(world.model.updatePose(RobotId{1}, Pose2D{Meters{0.05}, Meters{0.05}, Radians{0.0}}, Timestamp{2s}),
              PoseUpdateResult::Applied);
    QSignalSpy changed{&maps, &PlanningMapController::changed};
    for (int i = 0; i < 5; ++i) maps.update(world.model.obstacles());
    EXPECT_EQ(maps.current(), published);
    EXPECT_FALSE(maps.pending());
    EXPECT_FALSE(maps.busy());
    EXPECT_EQ(maps.startedBuilds(), 1U);
    EXPECT_EQ(changed.count(), 0);
    maps.shutdown();
}

TEST(PlanningMapControllerTest, NewGeometryInvalidatesAtOnceAndRepublishes)
{
    World world;
    world.add(0.0, 0.0);
    Gate gate;
    PlanningMapController maps{kSpec, kFootprint, nullptr, gate.builder()};
    gate.release();
    maps.update(world.model.obstacles());
    ASSERT_TRUE(settle(maps));
    ASSERT_TRUE(maps.current());

    world.add(0.1, 0.05);
    maps.update(world.model.obstacles());
    // The old map no longer matches the world and is withdrawn before the build ends.
    EXPECT_FALSE(maps.current());
    EXPECT_FALSE(maps.currentInflated());
    EXPECT_TRUE(maps.pending());
    EXPECT_TRUE(maps.status().contains(QStringLiteral("building")));
    ASSERT_TRUE(gate.entered(2));
    gate.release();
    ASSERT_TRUE(settle(maps));
    ASSERT_TRUE(maps.current());
    EXPECT_EQ(maps.current()->key().obstacleRevision, world.model.obstacleRevision());
    EXPECT_EQ(maps.current()->occupancy().manualCells(),
              PlanningMap::build(world.model.obstacles(), kSpec).map->occupancy().manualCells());
    maps.shutdown();
}

TEST(PlanningMapControllerTest, BurstsCoalesceAndSupersededBuildsAreDiscarded)
{
    World world;
    Gate gate;
    PlanningMapController maps{kSpec, kFootprint, nullptr, gate.builder()};

    world.add(0.0, 0.0);
    maps.update(world.model.obstacles());
    const std::uint64_t first = world.model.obstacleRevision();
    ASSERT_TRUE(gate.entered(1)); // The first build is now running and held.
    world.add(0.05, 0.0);
    maps.update(world.model.obstacles()); // Queued.
    world.add(0.1, 0.0);
    maps.update(world.model.obstacles()); // Replaces the queued request.
    const std::uint64_t last = world.model.obstacleRevision();
    EXPECT_FALSE(maps.current());

    gate.release(2);
    ASSERT_TRUE(settle(maps));
    EXPECT_EQ(gate.revisions(), (std::vector<std::uint64_t>{first, last}));
    EXPECT_EQ(maps.startedBuilds(), 2U);
    EXPECT_EQ(maps.discardedBuilds(), 1U);
    EXPECT_EQ(maps.publishedBuilds(), 1U);
    ASSERT_TRUE(maps.current());
    EXPECT_EQ(maps.current()->key().obstacleRevision, last);
    maps.shutdown();
}

TEST(PlanningMapControllerTest, FrameLossDropsTheMapAndDiscardsTheBuildInFlight)
{
    World world;
    world.add(0.0, 0.0);
    Gate gate;
    PlanningMapController maps{kSpec, kFootprint, nullptr, gate.builder()};
    gate.release();
    maps.update(world.model.obstacles());
    ASSERT_TRUE(settle(maps));
    ASSERT_TRUE(maps.current());

    world.add(0.1, 0.0);
    maps.update(world.model.obstacles());
    ASSERT_TRUE(gate.entered(2));
    world.model.setWorkspaceBounds(std::nullopt);
    maps.update(world.model.obstacles());
    EXPECT_FALSE(maps.current());
    EXPECT_FALSE(maps.requestedKey());
    EXPECT_FALSE(maps.pending());
    EXPECT_TRUE(maps.status().contains(QStringLiteral("no workspace frame")));

    gate.release();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !maps.busy(); }, kWaitMs));
    EXPECT_FALSE(maps.current());
    EXPECT_EQ(maps.discardedBuilds(), 1U);
    EXPECT_EQ(maps.publishedBuilds(), 1U);
    maps.shutdown();
}

TEST(PlanningMapControllerTest, ShutdownWithABuildInFlightPublishesNothingAndStops)
{
    World world;
    world.add(0.0, 0.0);
    Gate gate;
    PlanningMapController maps{kSpec, kFootprint, nullptr, gate.builder()};
    QSignalSpy stopped{&maps, &PlanningMapController::stopped};
    maps.update(world.model.obstacles());
    ASSERT_TRUE(gate.entered(1));
    world.add(0.1, 0.0);
    maps.update(world.model.obstacles()); // Queued behind the held build.

    maps.shutdown();
    EXPECT_FALSE(maps.current());
    EXPECT_FALSE(maps.pending());
    EXPECT_TRUE(maps.status().contains(QStringLiteral("stopped")));
    EXPECT_FALSE(maps.isStopped()); // The held build still runs.

    gate.release();
    ASSERT_TRUE(QTest::qWaitFor([&] { return maps.isStopped(); }, kWaitMs));
    ASSERT_TRUE(QTest::qWaitFor([&] { return stopped.count() == 1; }, kWaitMs));
    QCoreApplication::processEvents();
    EXPECT_FALSE(maps.current());
    EXPECT_EQ(maps.publishedBuilds(), 0U);
    EXPECT_EQ(gate.revisions().size(), 1U); // The queued build never started.

    // Later updates are ignored.
    maps.update(world.model.obstacles());
    EXPECT_FALSE(maps.pending());
    EXPECT_EQ(maps.startedBuilds(), 1U);
}

TEST(PlanningMapControllerTest, BuildFailuresAreExplicitAndNotRetriedForTheSameKey)
{
    World world;
    world.add(0.0, 0.0);
    // 0.1 mm cells are below kMinGridCellSizeMeters.
    PlanningMapController maps{GridSpec{Meters{0.0001}, GridConnectivity::Eight}, kFootprint};
    maps.update(world.model.obstacles());
    ASSERT_TRUE(settle(maps));
    EXPECT_FALSE(maps.current());
    EXPECT_EQ(maps.error(), OccupancyMapError::InvalidLayout);
    EXPECT_TRUE(maps.status().contains(QStringLiteral("unavailable")));
    maps.update(world.model.obstacles());
    EXPECT_EQ(maps.startedBuilds(), 1U);
    maps.shutdown();

    PlanningMapController throwing{kSpec, kFootprint, nullptr,
                                   [](const ObstacleSet&, const GridSpec&) -> PlanningMap::Build {
                                       throw std::runtime_error("injected failure");
                                   }};
    throwing.update(world.model.obstacles());
    ASSERT_TRUE(settle(throwing));
    EXPECT_FALSE(throwing.current());
    EXPECT_TRUE(throwing.status().contains(QStringLiteral("injected failure")));
    throwing.shutdown();
}

TEST(PlanningMapControllerTest, RejectsAnInvalidFootprintOrBuilder)
{
    EXPECT_THROW(PlanningMapController(kSpec, RobotFootprint{Meters{0.0}, Meters{0.0}}), std::invalid_argument);
    EXPECT_THROW(PlanningMapController(kSpec, kFootprint, nullptr, PlanningMapController::Builder{}),
                 std::invalid_argument);
}

} // namespace
} // namespace micro_robot
