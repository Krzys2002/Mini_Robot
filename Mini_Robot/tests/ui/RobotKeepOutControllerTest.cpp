#include "app/ObstacleDetectionController.hpp"
#include "app/RobotKeepOutController.hpp"
#include "tracking/RobotTracker.hpp"
#include "ui/RobotKeepOutPanel.hpp"
#include "world/WorldModel.hpp"

#include <QComboBox>
#include <QLabel>
#include <QPushButton>

#include <gtest/gtest.h>

#include <chrono>
#include <optional>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;

const WorkspaceBounds kTable{Meters{0.6}, Meters{0.4}};
const TrackingThresholds kThresholds{250ms, 1s};
const RobotKeepOutSettings kSettings{};
const double kBase = kSettings.body.radius.value + kSettings.body.localizationUncertainty.value;

Timestamp at(Duration t) { return Timestamp{} + 1h + t; }
Pose2D poseAt(double x, double y) { return {Meters{x}, Meters{y}, Radians{0}}; }

// The world model, its tracker and the keep-out service as the desktop composes them.
struct Desk {
    WorldModel world;
    RobotTracker tracker{world, kThresholds};
    RobotKeepOutController keepOuts{kSettings, RobotId{1}};

    Desk() { world.setWorkspaceFrame(kTable, "table"); }
    void see(RobotId robot, double x, double y, Timestamp t)
    {
        ASSERT_EQ(tracker.observe(robot, poseAt(x, y), t, t), TrackerUpdate::Applied);
    }
    void refresh(Timestamp t) { keepOuts.refresh(world.snapshot(), t); }
    std::optional<RobotKeepOut> keepOut(RobotId robot) const
    {
        for (const auto& k : keepOuts.keepOuts())
            if (k.robot == robot) return k;
        return std::nullopt;
    }
};

TEST(RobotKeepOutControllerTest, AMovingRobotsDiscFollowsItsTrackedPose)
{
    Desk desk;
    for (int step = 0; step < 5; ++step) {
        const auto t = at(step * 100ms);
        desk.see(RobotId{2}, 0.1 + 0.05 * step, 0.2, t);
        desk.refresh(t + 40ms);
        const auto keepOut = *desk.keepOut(RobotId{2});
        EXPECT_EQ(keepOut.state, KeepOutState::Fresh);
        EXPECT_NEAR(keepOut.disc.centre.x.value, 0.1 + 0.05 * step, 1e-12);
        EXPECT_NEAR(keepOut.disc.radius.value, kBase + kSettings.body.maxSpeedMetersPerSecond * 0.04, 1e-12);
    }
    ASSERT_EQ(desk.keepOuts.discsFor(RobotId{1}).size(), 1U);
    EXPECT_TRUE(desk.keepOuts.status().contains(QStringLiteral("Robot 2: fresh, pose 40 ms old")));
}

TEST(RobotKeepOutControllerTest, ALostRobotSurvivesACalibrationLossOfTheSameWorkspace)
{
    // The #335 review probe through the world model: `table` has one lost robot,
    // calibration becomes unavailable, then `table` is reactivated with no new pose
    // and no coverage.
    Desk desk;
    desk.see(RobotId{2}, 0.3, 0.2, at(0s));
    desk.refresh(at(3s));
    ASSERT_EQ(desk.keepOuts.lostRobots(), std::vector<RobotId>{RobotId{2}});

    desk.world.setWorkspaceBounds(std::nullopt); // Calibration unavailable.
    desk.refresh(at(4s));
    EXPECT_EQ(desk.keepOuts.lostRobots(), std::vector<RobotId>{RobotId{2}});
    EXPECT_TRUE(desk.keepOuts.discsFor(std::nullopt).empty());
    EXPECT_TRUE(desk.keepOuts.recentReleases().empty());
    EXPECT_TRUE(desk.keepOuts.status().contains(QStringLiteral("retained until that frame returns")));

    desk.world.setWorkspaceFrame(kTable, "table"); // Reactivated; poses cleared.
    desk.refresh(at(5s));
    EXPECT_EQ(desk.keepOuts.lostRobots(), std::vector<RobotId>{RobotId{2}});
    ASSERT_EQ(desk.keepOuts.discsFor(RobotId{1}).size(), 1U);
    EXPECT_NEAR(desk.keepOuts.discsFor(RobotId{1}).front().centre.x.value, 0.3, 1e-12);
    EXPECT_TRUE(desk.keepOuts.recentReleases().empty());

    // A genuinely different frame still drops the old coordinates.
    desk.world.setWorkspaceBounds(std::nullopt);
    desk.refresh(at(6s));
    desk.world.setWorkspaceFrame(kTable, "other-table");
    desk.refresh(at(7s));
    EXPECT_TRUE(desk.keepOuts.lostRobots().empty());
    ASSERT_EQ(desk.keepOuts.recentReleases().size(), 1U);
    EXPECT_EQ(desk.keepOuts.recentReleases().front().reason, KeepOutRelease::FrameChanged);
}

TEST(RobotKeepOutControllerTest, AMissingTagAgesTheDiscThenRetainsItAsLost)
{
    Desk desk;
    desk.see(RobotId{2}, 0.3, 0.2, at(0s));
    desk.refresh(at(300ms));
    auto keepOut = *desk.keepOut(RobotId{2});
    EXPECT_EQ(keepOut.state, KeepOutState::Stale);
    EXPECT_NEAR(keepOut.disc.radius.value, kBase + kSettings.body.maxSpeedMetersPerSecond * 0.3, 1e-12);
    EXPECT_TRUE(desk.keepOuts.status().contains(QStringLiteral("stale, pose 300 ms old")));

    desk.refresh(at(3s));
    keepOut = *desk.keepOut(RobotId{2});
    EXPECT_EQ(keepOut.state, KeepOutState::Lost);
    EXPECT_NEAR(keepOut.disc.radius.value, kBase + kSettings.maxGrowth.value, 1e-12);
    EXPECT_EQ(desk.keepOuts.lostRobots(), std::vector<RobotId>{RobotId{2}});
    EXPECT_TRUE(desk.keepOuts.status().contains(QStringLiteral("lost for 2.0 s, retained at (0.300, 0.200) m")));
}

TEST(RobotKeepOutControllerTest, ALostDiscWhoseCoverageNeverBecomesValidStaysUntilTheOperatorReleasesIt)
{
    Desk desk;
    desk.see(RobotId{2}, 0.3, 0.2, at(0s));
    desk.refresh(at(2s));
    ASSERT_EQ(desk.keepOuts.lostRobots().size(), 1U);

    // Detected-map evidence that never becomes Valid: fully confirmed, but the
    // detector is warming up, stale or manual-only.
    auto layout = std::make_shared<const OccupancyGridLayout>(
        *OccupancyGridLayout::create(kTable, GridSpec{Meters{0.01}}).layout);
    auto occupancy = std::make_shared<const DetectedOccupancy>(DetectedOccupancy{
        layout->key(),
        std::vector<DetectedCell>(layout->cellCount(), DetectedCell{DetectedCellState::Confirmed}),
        {}, 1, at(5s), std::nullopt});
    desk.keepOuts.setCoverage(KeepOutCoverage{"table", false, layout, occupancy});
    for (int second = 3; second < 600; second += 30) desk.refresh(at(std::chrono::seconds{second}));
    EXPECT_EQ(desk.keepOuts.lostRobots().size(), 1U) << "elapsed time and invalid coverage never release";
    EXPECT_TRUE(desk.keepOuts.recentReleases().empty());

    RobotKeepOutPanel panel{desk.keepOuts};
    auto* lost = panel.findChild<QComboBox*>(QStringLiteral("robotKeepOutLost"));
    auto* release = panel.findChild<QPushButton*>(QStringLiteral("robotKeepOutRelease"));
    auto* status = panel.findChild<QLabel*>(QStringLiteral("robotKeepOutStatus"));
    ASSERT_TRUE(lost && release && status);
    ASSERT_EQ(lost->count(), 1);
    EXPECT_EQ(lost->currentText(), QStringLiteral("Robot 2"));
    EXPECT_TRUE(release->isEnabled());
    EXPECT_TRUE(status->text().contains(QStringLiteral("elapsed time never releases them")));

    release->click();
    EXPECT_TRUE(desk.keepOuts.lostRobots().empty());
    // The world model still holds the lost pose; the timer keeps refreshing.
    for (int second = 600; second < 660; second += 10) desk.refresh(at(std::chrono::seconds{second}));
    EXPECT_TRUE(desk.keepOuts.keepOuts().empty());
    ASSERT_EQ(desk.keepOuts.recentReleases().size(), 1U);
    EXPECT_EQ(desk.keepOuts.recentReleases().front().reason, KeepOutRelease::OperatorRemoved);
    EXPECT_EQ(lost->count(), 0);
    EXPECT_FALSE(release->isEnabled());
    EXPECT_TRUE(status->text().contains(QStringLiteral("Released robot 2: removed by the operator.")));
}

TEST(RobotKeepOutControllerTest, TrackingRecoveryAndAFrameChangeReleaseLostDiscs)
{
    Desk desk;
    desk.see(RobotId{2}, 0.3, 0.2, at(0s));
    desk.see(RobotId{3}, 0.1, 0.1, at(0s));
    desk.refresh(at(2s));
    ASSERT_EQ(desk.keepOuts.lostRobots().size(), 2U);
    desk.see(RobotId{2}, 0.32, 0.2, at(2100ms));
    desk.refresh(at(2150ms));
    EXPECT_EQ(desk.keepOut(RobotId{2})->state, KeepOutState::Fresh);
    EXPECT_EQ(desk.keepOuts.recentReleases().back().reason, KeepOutRelease::Recovered);

    desk.world.setWorkspaceFrame(kTable, "recalibrated");
    desk.refresh(at(2200ms));
    EXPECT_TRUE(desk.keepOuts.keepOuts().empty());
    EXPECT_EQ(desk.keepOuts.recentReleases().back().reason, KeepOutRelease::FrameChanged);
}

TEST(RobotKeepOutControllerTest, TheEgoRobotIsShownButExcludedFromItsOwnDiscs)
{
    Desk desk;
    desk.see(RobotId{1}, 0.3, 0.2, at(0s));
    desk.see(RobotId{2}, 0.1, 0.1, at(0s));
    desk.refresh(at(10ms));
    EXPECT_EQ(desk.keepOuts.discsFor(desk.keepOuts.ego()).size(), 1U);
    EXPECT_TRUE(desk.keepOuts.status().contains(QStringLiteral("Robot 1 (ego, not in its own checks)")));
}

TEST(RobotKeepOutSettingsTest, ConfigurationDefaultsMatchTheCoreDefaults)
{
    const ApplicationConfig config;
    bool raised = true;
    const auto body = robotBodyModel(config, &raised);
    EXPECT_FALSE(raised);
    const RobotBodyModel core;
    EXPECT_DOUBLE_EQ(body.radius.value, core.radius.value);
    EXPECT_DOUBLE_EQ(body.height.value, core.height.value);
    EXPECT_DOUBLE_EQ(body.localizationUncertainty.value, core.localizationUncertainty.value);
    EXPECT_DOUBLE_EQ(body.maxSpeedMetersPerSecond, core.maxSpeedMetersPerSecond);
    EXPECT_DOUBLE_EQ(robotKeepOutSettings(config, body).maxGrowth.value, RobotKeepOutSettings{}.maxGrowth.value);

    const auto mask = obstacleDetectionSettings(config.obstacleDetection, body, GridSpec{}).robotMask;
    const RobotMaskSettings coreMask;
    EXPECT_DOUBLE_EQ(mask.margin.value, coreMask.margin.value);
    EXPECT_EQ(mask.maxPoseSkew, coreMask.maxPoseSkew);
    EXPECT_DOUBLE_EQ(mask.maxMotionGrowth.value, coreMask.maxMotionGrowth.value);
    EXPECT_EQ(mask.lostRobotHold, coreMask.lostRobotHold);
}

TEST(RobotKeepOutSettingsTest, TheSpeedBoundCoversTheManualLimit)
{
    ApplicationConfig config;
    config.manual.maximumLinearMetersPerSecond = 0.3;
    bool raised = false;
    EXPECT_DOUBLE_EQ(robotBodyModel(config, &raised).maxSpeedMetersPerSecond, 0.3);
    EXPECT_TRUE(raised);
}

} // namespace
} // namespace micro_robot
