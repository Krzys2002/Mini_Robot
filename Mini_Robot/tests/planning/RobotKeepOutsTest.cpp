#include "planning/PlanningMap.hpp"
#include "planning/RobotKeepOuts.hpp"

#include "PlanningTestGeometry.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;
using planning_test::pt;

constexpr double kCell = 0.01;
const WorkspaceBounds kTable{Meters{0.6}, Meters{0.4}};
const TrackingThresholds kThresholds{250ms, 1s};
const std::string kFrame{"table"};
const RobotKeepOutSettings kSettings{};
const double kBase = kSettings.body.radius.value + kSettings.body.localizationUncertainty.value;
const double kLostRadius = kBase + kSettings.maxGrowth.value;

Timestamp at(Duration t) { return Timestamp{} + 1h + t; }

RobotState tracked(RobotId id, double x, double y, Timestamp poseAt, std::string frame = kFrame)
{
    TrackingMetadata tracking;
    tracking.thresholds = kThresholds;
    MeasurementProvenance provenance;
    provenance.frameId = std::move(frame);
    tracking.provenance = provenance;
    return RobotState{id, Timestamp{}, Pose2D{Meters{x}, Meters{y}, Radians{0}}, poseAt, tracking};
}

std::map<RobotId, RobotState> robots(std::initializer_list<RobotState> states)
{
    std::map<RobotId, RobotState> out;
    for (const auto& state : states) out.emplace(state.id, state);
    return out;
}

RobotKeepOutTracker boundTracker()
{
    RobotKeepOutTracker tracker;
    EXPECT_TRUE(tracker.bindFrame(kFrame).empty());
    return tracker;
}

std::optional<RobotKeepOut> keepOutOf(const RobotKeepOutTracker& tracker, RobotId robot)
{
    for (const auto& keepOut : tracker.keepOuts())
        if (keepOut.robot == robot) return keepOut;
    return std::nullopt;
}

OccupancyGridLayout tableLayout()
{
    return planning_test::layoutFor(kTable, kCell);
}

// A detected map of `bounds` whose every cell has `cell`, observed at `observedAt`.
KeepOutCoverage coverage(DetectedCell cell, Timestamp observedAt, bool valid = true,
                         const WorkspaceBounds& bounds = kTable)
{
    auto layout = std::make_shared<const OccupancyGridLayout>(planning_test::layoutFor(bounds, kCell));
    auto occupancy = std::make_shared<DetectedOccupancy>(DetectedOccupancy{
        layout->key(), std::vector<DetectedCell>(layout->cellCount(), cell), {}, 1, observedAt, std::nullopt});
    return KeepOutCoverage{kFrame, valid, layout, occupancy};
}

DetectedCell verifiedFree(Timestamp since) { return DetectedCell{DetectedCellState::Free, false, std::nullopt, since}; }
DetectedCell confirmed() { return DetectedCell{DetectedCellState::Confirmed, false, std::nullopt, std::nullopt}; }

// Cells of `layout` whose box can touch the disc, by brute force.
std::vector<CellId> cellsTouching(const OccupancyGridLayout& layout, const KeepOutDisc& disc)
{
    std::vector<CellId> out;
    const double half = layout.cellSize().value / 2;
    for (std::uint32_t id = 0; id < layout.cellCount(); ++id) {
        const auto c = *layout.centre(CellId{id});
        const double dx = std::max(0.0, std::abs(c.x.value - disc.centre.x.value) - half);
        const double dy = std::max(0.0, std::abs(c.y.value - disc.centre.y.value) - half);
        if (std::hypot(dx, dy) <= disc.radius.value) out.push_back(CellId{id});
    }
    return out;
}

// A lost robot 1 at (0.3, 0.2): its last pose was captured at t = 0.
RobotKeepOutTracker lostRobot()
{
    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(2s));
    EXPECT_EQ(keepOutOf(tracker, RobotId{1})->state, KeepOutState::Lost);
    return tracker;
}

TEST(RobotKeepOutSettingsTest, DefaultsAreValidAndBoundsAreChecked)
{
    EXPECT_TRUE(validateRobotKeepOutSettings({}).empty());
    EXPECT_EQ(RobotKeepOutSettings{}.maxGrowth.value, kDefaultKeepOutMaxGrowthMeters);
    RobotKeepOutSettings settings;
    settings.maxGrowth = Meters{-0.01};
    EXPECT_FALSE(validateRobotKeepOutSettings(settings).empty());
    settings.maxGrowth = Meters{std::nan("")};
    EXPECT_FALSE(validateRobotKeepOutSettings(settings).empty());
    settings = {};
    settings.body.radius = Meters{0};
    EXPECT_FALSE(validateRobotKeepOutSettings(settings).empty());
    settings = {};
    settings.body.maxSpeedMetersPerSecond = 0;
    EXPECT_FALSE(validateRobotKeepOutSettings(settings).empty());
    settings = {};
    settings.body.localizationUncertainty = Meters{1.0};
    EXPECT_FALSE(validateRobotKeepOutSettings(settings).empty());
    settings = {};
    settings.body.radius = Meters{0.04};
    settings.maxGrowth = Meters{0.0};
    EXPECT_NO_THROW(RobotKeepOutTracker{settings});
    settings.maxGrowth = Meters{-1};
    EXPECT_THROW(RobotKeepOutTracker{settings}, std::invalid_argument);
}

// --- Fresh and stale discs -------------------------------------------------

TEST(RobotKeepOutTrackerTest, FreshDiscCoversFootprintUncertaintyAndMotionOverItsAge)
{
    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(100ms));
    const auto keepOut = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(keepOut.state, KeepOutState::Fresh);
    EXPECT_EQ(keepOut.age, 100ms);
    const double motion = kSettings.body.maxSpeedMetersPerSecond * 0.1;
    EXPECT_NEAR(keepOut.motionAllowance.value, motion, 1e-12);
    EXPECT_NEAR(keepOut.disc.radius.value, kBase + motion, 1e-12);
    EXPECT_DOUBLE_EQ(keepOut.disc.centre.x.value, 0.3);
    EXPECT_DOUBLE_EQ(keepOut.disc.centre.y.value, 0.2);
    EXPECT_FALSE(keepOut.lostAt);

    // Age zero is the footprint plus the localization uncertainty only.
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(1s))}), at(1s));
    EXPECT_NEAR(keepOutOf(tracker, RobotId{1})->disc.radius.value, kBase, 1e-12);
}

TEST(RobotKeepOutTrackerTest, StaleDiscKeepsGrowingUntilTheCap)
{
    auto tracker = boundTracker();
    const auto state = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    tracker.update(robots({state}), at(300ms));
    auto keepOut = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(keepOut.state, KeepOutState::Stale);
    EXPECT_NEAR(keepOut.disc.radius.value, kBase + 0.15 * 0.3, 1e-12);

    tracker.update(robots({state}), at(900ms));
    keepOut = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(keepOut.state, KeepOutState::Stale);
    EXPECT_NEAR(keepOut.motionAllowance.value, kSettings.maxGrowth.value, 1e-12) << "0.135 m capped at 0.05 m";
    EXPECT_NEAR(keepOut.disc.radius.value, kLostRadius, 1e-12);
}

// --- Lost discs ------------------------------------------------------------

TEST(RobotKeepOutTrackerTest, LostDiscIsRetainedAtTheLastPoseWithTheFullAllowance)
{
    auto tracker = lostRobot();
    const auto keepOut = *keepOutOf(tracker, RobotId{1});
    EXPECT_NEAR(keepOut.disc.radius.value, kLostRadius, 1e-12);
    EXPECT_EQ(keepOut.lostAt, at(1s)) << "became lost at pose time + lostAfter";
    EXPECT_EQ(keepOut.poseCapturedAt, at(0s));
    EXPECT_EQ(tracker.lostCount(), 1U);
}

TEST(RobotKeepOutTrackerTest, ElapsedTimeAloneNeverReleasesALostDisc)
{
    auto tracker = lostRobot();
    const auto state = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    for (const auto later : {at(10s), at(1h), at(24h)}) {
        EXPECT_TRUE(tracker.update(robots({state}), later).empty());
        const auto keepOut = keepOutOf(tracker, RobotId{1});
        ASSERT_TRUE(keepOut);
        EXPECT_EQ(keepOut->state, KeepOutState::Lost);
        EXPECT_EQ(keepOut->lostAt, at(1s));
        EXPECT_NEAR(keepOut->disc.radius.value, kLostRadius, 1e-12);
    }
}

TEST(RobotKeepOutTrackerTest, InvalidatedTrackingIsLostAtOnce)
{
    auto tracker = boundTracker();
    auto state = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    tracker.update(robots({state}), at(50ms));
    state.tracking->invalidated = true;
    tracker.update(robots({state}), at(60ms));
    const auto keepOut = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(keepOut.state, KeepOutState::Lost);
    EXPECT_EQ(keepOut.lostAt, at(60ms));
}

TEST(RobotKeepOutTrackerTest, ClearedMeasurementsOrUnregisteringKeepTheLastDiscAsLost)
{
    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s)), tracked(RobotId{2}, 0.1, 0.1, at(0s))}), at(50ms));
    RobotState cleared{RobotId{1}, Timestamp{}, std::nullopt, std::nullopt, std::nullopt};
    tracker.update(robots({cleared}), at(80ms)); // Robot 2 unregistered.
    for (const auto robot : {RobotId{1}, RobotId{2}}) {
        const auto keepOut = keepOutOf(tracker, robot);
        ASSERT_TRUE(keepOut);
        EXPECT_EQ(keepOut->state, KeepOutState::Lost);
        EXPECT_EQ(keepOut->lostAt, at(80ms));
        EXPECT_NEAR(keepOut->disc.radius.value, kLostRadius, 1e-12);
    }
    EXPECT_DOUBLE_EQ(keepOutOf(tracker, RobotId{2})->disc.centre.x.value, 0.1);
    tracker.update({}, at(1h));
    EXPECT_EQ(tracker.lostCount(), 2U);
}

TEST(RobotKeepOutTrackerTest, TrackingRecoveryReleasesTheLostDisc)
{
    auto tracker = lostRobot();
    // The same old pose is not a recovery.
    EXPECT_TRUE(tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(3s)).empty());
    const auto released = tracker.update(robots({tracked(RobotId{1}, 0.35, 0.2, at(3s))}), at(3100ms));
    ASSERT_EQ(released.size(), 1U);
    EXPECT_EQ(released.front().robot, RobotId{1});
    EXPECT_EQ(released.front().reason, KeepOutRelease::Recovered);
    const auto keepOut = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(keepOut.state, KeepOutState::Fresh);
    EXPECT_DOUBLE_EQ(keepOut.disc.centre.x.value, 0.35);
    EXPECT_EQ(tracker.lostCount(), 0U);
}

TEST(RobotKeepOutTrackerTest, OperatorRemovalReleasesOnlyLostDiscs)
{
    auto tracker = lostRobot();
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s)), tracked(RobotId{2}, 0.1, 0.1, at(2s))}), at(2s));
    EXPECT_FALSE(tracker.remove(RobotId{2})) << "a tracked robot has no lost disc to remove";
    EXPECT_FALSE(tracker.remove(RobotId{9}));
    EXPECT_TRUE(tracker.remove(RobotId{1}));
    EXPECT_FALSE(keepOutOf(tracker, RobotId{1}));
    EXPECT_FALSE(tracker.remove(RobotId{1})) << "already released";
}

TEST(RobotKeepOutTrackerTest, AReleasedLostDiscStaysReleasedUntilANewerPose)
{
    auto tracker = lostRobot();
    ASSERT_TRUE(tracker.remove(RobotId{1}));
    // The world model still holds the same lost pose on every later refresh.
    const auto oldPose = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    for (const auto later : {at(2100ms), at(5s), at(1h)}) {
        EXPECT_TRUE(tracker.update(robots({oldPose}), later).empty());
        EXPECT_FALSE(keepOutOf(tracker, RobotId{1}));
    }
    // Its measurements cleared: still nothing.
    tracker.update(robots({RobotState{RobotId{1}, Timestamp{}, std::nullopt, std::nullopt, std::nullopt}}), at(2h));
    EXPECT_TRUE(tracker.keepOuts().empty());
    // A newer pose tracks the robot again, and losing it again retains a new disc.
    tracker.update(robots({tracked(RobotId{1}, 0.4, 0.2, at(3h))}), at(3h));
    EXPECT_EQ(keepOutOf(tracker, RobotId{1})->state, KeepOutState::Fresh);
    tracker.update(robots({tracked(RobotId{1}, 0.4, 0.2, at(3h))}), at(3h + 2s));
    const auto lost = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(lost.state, KeepOutState::Lost);
    EXPECT_DOUBLE_EQ(lost.disc.centre.x.value, 0.4);
}

TEST(RobotKeepOutTrackerTest, AnotherWorldFrameDropsEveryDisc)
{
    auto tracker = lostRobot();
    EXPECT_TRUE(tracker.bindFrame(kFrame).empty()) << "same frame";
    const auto released = tracker.bindFrame(std::string{"other"});
    ASSERT_EQ(released.size(), 1U);
    EXPECT_EQ(released.front().reason, KeepOutRelease::FrameChanged);
    EXPECT_TRUE(tracker.keepOuts().empty());

    // A pose from the previous frame is not trusted in the new one.
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(3s), "table")}), at(3s));
    EXPECT_TRUE(tracker.keepOuts().empty());
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(4s), "other")}), at(4s));
    EXPECT_EQ(tracker.keepOuts().size(), 1U);

    RobotKeepOutTracker unbound;
    EXPECT_TRUE(unbound.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(0s)).empty());
    EXPECT_TRUE(unbound.keepOuts().empty());
}

TEST(RobotKeepOutTrackerTest, ATemporaryFrameLossSuspendsAndTheSameWorkspaceResumes)
{
    // The #335 review probe: frame `table` with one lost robot, calibration becomes
    // unavailable, `table` is reactivated with the same bounds, and no new pose or
    // coverage arrives. The lost robot must still be accounted for.
    RobotKeepOutTracker tracker;
    ASSERT_TRUE(tracker.bindFrame(kFrame, kTable).empty());
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s)), tracked(RobotId{2}, 0.1, 0.1, at(2s))}), at(2s));
    ASSERT_EQ(keepOutOf(tracker, RobotId{1})->state, KeepOutState::Lost);
    ASSERT_EQ(keepOutOf(tracker, RobotId{2})->state, KeepOutState::Fresh);
    ASSERT_EQ(tracker.lostCount(), 1U);

    // Calibration lost: no release, nothing used, everything still retained.
    EXPECT_TRUE(tracker.bindFrame(std::nullopt).empty());
    EXPECT_FALSE(tracker.frameId());
    EXPECT_EQ(tracker.suspendedFrameId(), kFrame);
    EXPECT_EQ(tracker.lostCount(), 1U);
    EXPECT_EQ(tracker.keepOuts().size(), 2U);
    EXPECT_TRUE(tracker.discsFor(std::nullopt).empty());
    // Updates while unbound change nothing, even with the poses gone.
    EXPECT_TRUE(tracker.update({}, at(5s)).empty());
    EXPECT_EQ(tracker.keepOuts().size(), 2U);
    EXPECT_TRUE(tracker.bindFrame(std::nullopt).empty());

    // The same frame and bounds return; WorldModel cleared every pose.
    EXPECT_TRUE(tracker.bindFrame(kFrame, kTable).empty());
    EXPECT_EQ(tracker.frameId(), kFrame);
    EXPECT_FALSE(tracker.suspendedFrameId());
    const RobotState cleared1{RobotId{1}, Timestamp{}, std::nullopt, std::nullopt, std::nullopt};
    const RobotState cleared2{RobotId{2}, Timestamp{}, std::nullopt, std::nullopt, std::nullopt};
    EXPECT_TRUE(tracker.update(robots({cleared1, cleared2}), at(6s)).empty());
    EXPECT_EQ(tracker.lostCount(), 2U); // The fresh robot's pose is gone too: retained as lost.
    const auto lost = *keepOutOf(tracker, RobotId{1});
    EXPECT_EQ(lost.state, KeepOutState::Lost);
    EXPECT_DOUBLE_EQ(lost.disc.centre.x.value, 0.3);
    EXPECT_DOUBLE_EQ(lost.disc.radius.value, kLostRadius);
    const auto second = *keepOutOf(tracker, RobotId{2});
    EXPECT_EQ(second.state, KeepOutState::Lost);
    EXPECT_DOUBLE_EQ(second.disc.centre.x.value, 0.1);
    EXPECT_EQ(tracker.discsFor(std::nullopt).size(), 2U);

    // Only a newer pose recovers it.
    const auto recovered = tracker.update(robots({tracked(RobotId{1}, 0.35, 0.2, at(7s)), cleared2}), at(7s));
    ASSERT_EQ(recovered.size(), 1U);
    EXPECT_EQ(recovered.front().reason, KeepOutRelease::Recovered);
}

TEST(RobotKeepOutTrackerTest, AnotherFrameOrOtherBoundsAfterAFrameLossDropEveryDisc)
{
    const WorkspaceBounds moved{Meters{0.6}, Meters{0.4}, {Meters{-0.1}, Meters{0.0}}};
    for (const auto& [frame, bounds] : std::vector<std::pair<std::string, WorkspaceBounds>>{
             {"other", kTable}, {kFrame, moved}, {kFrame, WorkspaceBounds{Meters{0.7}, Meters{0.4}}}}) {
        RobotKeepOutTracker tracker;
        ASSERT_TRUE(tracker.bindFrame(kFrame, kTable).empty());
        tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(2s));
        ASSERT_EQ(tracker.lostCount(), 1U);
        EXPECT_TRUE(tracker.bindFrame(std::nullopt).empty());
        const auto released = tracker.bindFrame(frame, bounds);
        ASSERT_EQ(released.size(), 1U) << frame;
        EXPECT_EQ(released.front().reason, KeepOutRelease::FrameChanged);
        EXPECT_TRUE(tracker.keepOuts().empty());
        EXPECT_FALSE(tracker.suspendedFrameId());
        // A pose from the old frame is not trusted in another one.
        if (frame != kFrame) {
            tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(3s), kFrame)}), at(3s));
            EXPECT_TRUE(tracker.keepOuts().empty());
        }
    }
    // Changing bounds while bound also drops them.
    RobotKeepOutTracker tracker;
    ASSERT_TRUE(tracker.bindFrame(kFrame, kTable).empty());
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(2s));
    EXPECT_EQ(tracker.bindFrame(kFrame, moved).size(), 1U);
}

TEST(RobotKeepOutTrackerTest, EgoRobotIsExcludedFromItsOwnDiscs)
{
    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s)), tracked(RobotId{2}, 0.1, 0.1, at(0s))}), at(0s));
    EXPECT_EQ(tracker.discsFor(std::nullopt).size(), 2U);
    const auto discs = tracker.discsFor(RobotId{1});
    ASSERT_EQ(discs.size(), 1U);
    EXPECT_DOUBLE_EQ(discs.front().centre.x.value, 0.1);
}

// --- Release by detected-map coverage --------------------------------------

TEST(RobotKeepOutCoverageTest, ConfirmedOrVerifiedFreeCoverageReleasesALostDisc)
{
    for (const auto cell : {confirmed(), verifiedFree(at(500ms))}) {
        auto tracker = lostRobot();
        const auto released = tracker.releaseCovered(coverage(cell, at(1200ms)));
        ASSERT_EQ(released.size(), 1U);
        EXPECT_EQ(released.front().reason, KeepOutRelease::CoverageVerified);
        EXPECT_TRUE(tracker.keepOuts().empty());
    }
}

TEST(RobotKeepOutCoverageTest, ACoveredDiscIsReleasedOnceAndNotRecreated)
{
    auto tracker = lostRobot();
    const auto map = coverage(confirmed(), at(1200ms));
    ASSERT_EQ(tracker.releaseCovered(map).size(), 1U);
    const auto oldPose = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    for (const auto later : {at(2100ms), at(10s), at(1h)}) {
        EXPECT_TRUE(tracker.update(robots({oldPose}), later).empty());
        EXPECT_TRUE(tracker.releaseCovered(map).empty()) << "no repeated release events";
        EXPECT_TRUE(tracker.keepOuts().empty());
    }
}

TEST(RobotKeepOutCoverageTest, MixedConfirmedAndVerifiedFreeCoverageReleases)
{
    auto tracker = lostRobot();
    auto map = coverage(verifiedFree(at(1100ms)), at(1200ms));
    auto cells = std::const_pointer_cast<DetectedOccupancy>(map.occupancy);
    const auto disc = keepOutOf(tracker, RobotId{1})->disc;
    const auto touched = cellsTouching(*map.layout, disc);
    for (std::size_t i = 0; i < touched.size(); i += 2) cells->cells[touched[i].value()] = confirmed();
    EXPECT_EQ(tracker.releaseCovered(map).size(), 1U);
}

TEST(RobotKeepOutCoverageTest, PartialMaskedUnknownTentativeOrUnverifiedFreeCoverageNeverReleases)
{
    const auto disc = keepOutOf(lostRobot(), RobotId{1})->disc;
    const auto layout = tableLayout();
    const auto touched = cellsTouching(layout, disc);
    ASSERT_GT(touched.size(), 100U);

    const std::vector<std::pair<const char*, DetectedCell>> spoilers{
        {"unverified", DetectedCell{DetectedCellState::Unverified}},
        {"unobservable", DetectedCell{DetectedCellState::Unobservable}},
        {"masked free", DetectedCell{DetectedCellState::Free, false, at(500ms), at(400ms)}},
        {"masked confirmed", DetectedCell{DetectedCellState::Confirmed, false, at(500ms)}},
        {"tentative free", DetectedCell{DetectedCellState::Free, true, std::nullopt, at(400ms)}},
        // A Free state kept from before a robot hid the cell: never re-verified.
        {"free without verification", DetectedCell{DetectedCellState::Free}},
    };
    // One spoiled cell anywhere in the disc, even its outermost cell, blocks release.
    for (const auto& [name, spoiled] : spoilers) {
        for (const auto index : {touched.front(), touched[touched.size() / 2], touched.back()}) {
            auto tracker = lostRobot();
            auto map = coverage(confirmed(), at(1200ms));
            std::const_pointer_cast<DetectedOccupancy>(map.occupancy)->cells[index.value()] = spoiled;
            EXPECT_TRUE(tracker.releaseCovered(map).empty()) << name << " at cell " << index.value();
            EXPECT_EQ(tracker.lostCount(), 1U) << name;
        }
    }
}

TEST(RobotKeepOutCoverageTest, StaleInvalidManualOnlyOrForeignMapsNeverRelease)
{
    auto tracker = lostRobot();
    // Not Valid (ManualOnly, WarmUp, Stale or InvalidCalibration).
    EXPECT_TRUE(tracker.releaseCovered(coverage(confirmed(), at(1200ms), false)).empty());
    // Manual-only: no detected layer at all.
    auto manualOnly = coverage(confirmed(), at(1200ms));
    manualOnly.occupancy.reset();
    EXPECT_TRUE(tracker.releaseCovered(manualOnly).empty());
    // Evidence not newer than the loss.
    EXPECT_TRUE(tracker.releaseCovered(coverage(confirmed(), at(1s))).empty());
    EXPECT_TRUE(tracker.releaseCovered(coverage(confirmed(), at(500ms))).empty());
    auto neverObserved = coverage(confirmed(), at(1200ms));
    std::const_pointer_cast<DetectedOccupancy>(neverObserved.occupancy)->lastObservationAt.reset();
    EXPECT_TRUE(tracker.releaseCovered(neverObserved).empty());
    // Another world frame or grid.
    auto foreign = coverage(confirmed(), at(1200ms));
    foreign.frameId = "other";
    EXPECT_TRUE(tracker.releaseCovered(foreign).empty());
    auto otherGrid = coverage(confirmed(), at(1200ms));
    otherGrid.layout = std::make_shared<const OccupancyGridLayout>(planning_test::layoutFor(kTable, 0.02));
    EXPECT_TRUE(tracker.releaseCovered(otherGrid).empty());
    EXPECT_EQ(tracker.lostCount(), 1U);

    // Another workspace under the same frame ID: occupancy and layout agree with
    // each other, but their bounds are not the bound 0.60 m x 0.40 m table's.
    const WorkspaceBounds wider{Meters{0.7}, Meters{0.4}};
    const WorkspaceBounds shifted{Meters{0.6}, Meters{0.4}, {Meters{0.05}, Meters{0.0}}};
    for (const auto& [name, bounds] : {std::pair{"wider", wider}, std::pair{"shifted", shifted}}) {
        RobotKeepOutTracker bounded;
        ASSERT_TRUE(bounded.bindFrame(kFrame, kTable).empty());
        bounded.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(2s));
        ASSERT_EQ(bounded.lostCount(), 1U);
        const auto otherWorkspace = coverage(confirmed(), at(1200ms), true, bounds);
        ASSERT_EQ(otherWorkspace.occupancy->layout, otherWorkspace.layout->key()) << name;
        ASSERT_TRUE(RobotKeepOutTracker::coverageVerifies(*otherWorkspace.layout, *otherWorkspace.occupancy,
                                                          keepOutOf(bounded, RobotId{1})->disc))
            << name << ": the disc itself is covered, so only the bounds can reject it";
        EXPECT_TRUE(bounded.releaseCovered(otherWorkspace).empty()) << name;
        EXPECT_EQ(bounded.lostCount(), 1U) << name;
        // The bound table's own map still releases it.
        EXPECT_EQ(bounded.releaseCovered(coverage(confirmed(), at(1200ms))).size(), 1U) << name;
    }
}

TEST(RobotKeepOutCoverageTest, ALostDiscWhoseCoverageNeverBecomesValidStaysForever)
{
    auto tracker = lostRobot();
    const auto state = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    for (int second = 2; second < 600; second += 7) {
        const auto now = at(std::chrono::seconds{second});
        EXPECT_TRUE(tracker.update(robots({state}), now).empty());
        // Valid but always partially unknown, or fully confirmed but never Valid.
        auto partial = coverage(confirmed(), now);
        std::const_pointer_cast<DetectedOccupancy>(partial.occupancy)->cells
            [cellsTouching(*partial.layout, keepOutOf(tracker, RobotId{1})->disc).front().value()] =
            DetectedCell{DetectedCellState::Unobservable};
        EXPECT_TRUE(tracker.releaseCovered(partial).empty());
        EXPECT_TRUE(tracker.releaseCovered(coverage(confirmed(), now, false)).empty());
    }
    EXPECT_EQ(keepOutOf(tracker, RobotId{1})->lostAt, at(1s));
}

TEST(RobotKeepOutCoverageTest, OnlyLostDiscsAreReleasedByCoverage)
{
    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{1}, 0.3, 0.2, at(0s))}), at(100ms));
    EXPECT_TRUE(tracker.releaseCovered(coverage(confirmed(), at(200ms))).empty());
    EXPECT_EQ(tracker.keepOuts().size(), 1U);
}

TEST(RobotKeepOutCoverageTest, OnlyADiscInsideTheTableCanBeFullyCovered)
{
    const auto layout = tableLayout();
    const DetectedOccupancy occupancy{layout.key(), std::vector<DetectedCell>(layout.cellCount(), confirmed()), {},
                                      1, at(0s), std::nullopt};
    const auto covers = [&](double x, double y, double radius) {
        return RobotKeepOutTracker::coverageVerifies(layout, occupancy, KeepOutDisc{pt(x, y), Meters{radius}});
    };
    EXPECT_TRUE(covers(0.3, 0.2, kLostRadius)) << "centred disc";
    EXPECT_TRUE(covers(0.05, 0.2, 0.05)) << "a disc touching the edge is still entirely on the table";
    EXPECT_FALSE(covers(0.05 - 1e-6, 0.2, 0.05)) << "1 um past the edge is unobserved";
    EXPECT_FALSE(covers(0.0, 0.0, 0.05)) << "a disc over the table corner";
    EXPECT_FALSE(covers(2.0, 2.0, 0.05)) << "a disc off the table";
    // The reviewed case: a lost disc reaching 71 mm past the edge, with every
    // in-grid cell verified, still has 71 mm of the disc nobody observed.
    EXPECT_FALSE(covers(kLostRadius - 0.071, 0.2, kLostRadius));
}

TEST(RobotKeepOutCoverageTest, ALostDiscCrossingATableEdgeIsRetainedWhileACentredOneIsReleased)
{
    // Every cell of the table is verified Free after the loss.
    const auto map = coverage(verifiedFree(at(1100ms)), at(1200ms));
    const auto lostAt = [](double x, double y) {
        auto tracker = boundTracker();
        tracker.update(robots({tracked(RobotId{1}, x, y, at(0s))}), at(2s));
        EXPECT_EQ(tracker.lostCount(), 1U);
        return tracker;
    };
    const double inside = kLostRadius - 0.071; // The disc reaches 71 mm past the edge.
    const double width = kTable.width().value, depth = kTable.height().value;
    const std::pair<double, double> crossing[] = {
        {inside, 0.2}, {width - inside, 0.2}, {0.3, inside}, {0.3, depth - inside}, {inside, inside},
    };
    for (const auto& [x, y] : crossing) {
        auto tracker = lostAt(x, y);
        EXPECT_TRUE(tracker.releaseCovered(map).empty()) << "disc at (" << x << ", " << y << ")";
        EXPECT_EQ(tracker.lostCount(), 1U) << "disc at (" << x << ", " << y << ")";
    }
    auto centred = lostAt(0.3, 0.2);
    ASSERT_EQ(centred.releaseCovered(map).size(), 1U);
    EXPECT_TRUE(centred.keepOuts().empty());
}

// --- Consumers -------------------------------------------------------------

TEST(RobotKeepOutConsumerTest, SegmentChecksCountTheEgoSafetyMarginOnce)
{
    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{2}, 0.3, 0.2, at(0s))}), at(200ms));
    const auto other = keepOutOf(tracker, RobotId{2})->disc;
    EXPECT_NEAR(other.radius.value, kBase + 0.15 * 0.2, 1e-12) << "no safety margin in the disc";

    const RobotFootprint ego{Meters{0.036}, Meters{0.010}};
    ObstacleSet obstacles{ObstacleFrame{kFrame, kTable}, 1, {}};
    const auto map = PlanningMap::build(obstacles, GridSpec{Meters{kCell}}).map;
    ASSERT_TRUE(map);
    auto built = map->checker(ego, tracker.discsFor(RobotId{1}));
    ASSERT_TRUE(built);
    const auto& checker = *built.checker;
    const double contact = ego.radius.value + ego.safetyMargin.value + other.radius.value;
    const double y = 0.2 + contact;
    EXPECT_TRUE(checker.segment(pt(0.1, y + 1e-9), pt(0.5, y + 1e-9)).clear());
    EXPECT_FALSE(checker.segment(pt(0.1, y - 1e-6), pt(0.5, y - 1e-6)).clear());
    // A second margin (r + R + 2m) is not required.
    EXPECT_TRUE(checker.segment(pt(0.1, y + ego.safetyMargin.value / 2), pt(0.5, y + ego.safetyMargin.value / 2)).clear());
}

TEST(RobotKeepOutConsumerTest, DynamicDiscsNeverTouchTheStaticMap)
{
    ObstacleSet obstacles{ObstacleFrame{kFrame, kTable}, 1, {}};
    const auto map = PlanningMap::build(obstacles, GridSpec{Meters{kCell}}).map;
    ASSERT_TRUE(map);
    const auto key = map->key();
    const auto blocked = map->blocked();
    const auto* field = map->clearance().get();

    auto tracker = boundTracker();
    const RobotFootprint ego{Meters{0.036}, Meters{0.010}};
    for (int step = 0; step < 5; ++step) {
        tracker.update(robots({tracked(RobotId{2}, 0.1 + 0.08 * step, 0.2, at(step * 100ms))}), at(step * 100ms));
        auto built = map->checker(ego, tracker.discsFor(RobotId{1}));
        ASSERT_TRUE(built);
        EXPECT_EQ(&built.checker->field(), field);
        EXPECT_EQ(map->key(), key);
        EXPECT_TRUE(map->blocked().values() == blocked.values());
    }
    EXPECT_EQ(planningMapKey(obstacles, GridSpec{Meters{kCell}}), key) << "robot discs are not part of the map key";
}

TEST(RobotKeepOutConsumerTest, TurningAboutTheReferencePointStaysInsideTheConfiguredFootprint)
{
    // PROVISIONAL case bounding box (about 50 x 51 mm) centred on the pose reference.
    constexpr double halfLength = 0.025, halfWidth = 0.0255;
    const double radius = kSettings.body.radius.value;
    const auto maxReach = [&](double referenceForward) {
        double reach = 0.0;
        for (int step = 0; step < 360; ++step) {
            const double heading = step * std::numbers::pi / 180.0;
            for (const double sx : {-1.0, 1.0})
                for (const double sy : {-1.0, 1.0}) {
                    // Corner relative to the reference point, rotated by the heading.
                    const double fx = sx * halfLength - referenceForward, fy = sy * halfWidth;
                    reach = std::max(reach, std::hypot(fx * std::cos(heading) - fy * std::sin(heading),
                                                       fx * std::sin(heading) + fy * std::cos(heading)));
                }
        }
        return reach;
    };
    EXPECT_LE(maxReach(0.0), radius) << "the default radius covers the case turning about its centre";

    auto tracker = boundTracker();
    tracker.update(robots({tracked(RobotId{2}, 0.3, 0.2, at(0s))}), at(0s));
    EXPECT_GE(keepOutOf(tracker, RobotId{2})->disc.radius.value, maxReach(0.0));
    // A reference 8 mm off the case centre (an axle behind it) needs a larger,
    // measured radius: the default does not cover that turn.
    EXPECT_GT(maxReach(0.008), radius);
}

TEST(RobotKeepOutNamesTest, EveryStateAndReleaseHasAName)
{
    for (const auto state : {KeepOutState::Fresh, KeepOutState::Stale, KeepOutState::Lost})
        EXPECT_STRNE(keepOutStateName(state), "unknown keep-out state");
    for (const auto release : {KeepOutRelease::Recovered, KeepOutRelease::OperatorRemoved,
                               KeepOutRelease::CoverageVerified, KeepOutRelease::FrameChanged})
        EXPECT_STRNE(keepOutReleaseName(release), "unknown keep-out release");
}

} // namespace
} // namespace micro_robot
