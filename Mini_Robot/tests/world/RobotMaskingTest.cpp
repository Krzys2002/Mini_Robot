#include "planning/RobotKeepOuts.hpp"
#include "tracking/MetricTracking.hpp"
#include "tracking/ObstacleTracker.hpp"
#include "tracking/RobotMasking.hpp"
#include "vision/BackgroundDifferenceDetector.hpp"
#include "vision/CameraCellEvidence.hpp"
#include "vision/CellLabelMap.hpp"

#include "../calibration/ElevatedFixtures.hpp"
#include "../vision/ObstacleFrameFixtures.hpp"
#include "../vision/ObstacleGeometryFixtures.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <random>
#include <vector>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;
using Kind = CellEvidenceKind;

constexpr double kCell = 0.01;
const WorkspaceBounds kTable{Meters{0.6}, Meters{0.4}};
const TrackingThresholds kThresholds{250ms, 1s};
const std::string kSource{"camera-0"};
const std::string kFrame{"table"};
const RobotMaskSettings kSettings{};
// Ground-disc mask radius before motion growth: r + margin + u.
const double kMaskRadius =
    kSettings.body.radius.value + kSettings.margin.value + kSettings.body.localizationUncertainty.value;

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }
Timestamp at(Duration t) { return Timestamp{} + 1h + t; }

OccupancyGridLayout tableLayout() { return test::gridLayout(kTable, kCell); }

MetricPoseMeasurement measured(RobotId robot, double x, double y, std::uint64_t sequence, Timestamp capturedAt,
                               const std::string& frame = kFrame)
{
    MetricPoseMeasurement measurement{.robotId = robot,
                                      .pose = Pose2D{Meters{x}, Meters{y}, Radians{0}},
                                      .capturedAt = capturedAt,
                                      .frameSequence = sequence,
                                      .minimumEdgePixels = 20,
                                      .decisionMargin = {}};
    measurement.cameraId = kSource;
    measurement.worldFrameId = frame;
    return measurement;
}

MetricObservationBatchPtr batchOf(std::uint64_t sequence, Timestamp capturedAt,
                                  std::vector<MetricPoseMeasurement> measurements,
                                  MetricObservationStatus status = MetricObservationStatus::Valid)
{
    auto batch = std::make_shared<MetricObservationBatch>();
    batch->status = status;
    batch->measurements = std::move(measurements);
    batch->provenance.sourceId = kSource;
    batch->provenance.frameSequence = sequence;
    batch->provenance.observedAt = capturedAt;
    batch->provenance.frameId = kFrame;
    return batch;
}

RobotMaskFrame frameOf(std::uint64_t sequence, Timestamp capturedAt, MetricObservationBatchPtr batch = {})
{
    return RobotMaskFrame{kSource, kFrame, sequence, capturedAt, std::move(batch)};
}

RobotState tracked(RobotId id, double x, double y, Timestamp poseAt, std::optional<std::string> frame = kFrame)
{
    TrackingMetadata tracking;
    tracking.thresholds = kThresholds;
    if (frame) {
        MeasurementProvenance provenance;
        provenance.frameId = *frame;
        tracking.provenance = provenance;
    }
    return RobotState{id, Timestamp{}, Pose2D{Meters{x}, Meters{y}, Radians{0}}, poseAt, tracking};
}

std::map<RobotId, RobotState> robots(std::initializer_list<RobotState> states)
{
    std::map<RobotId, RobotState> out;
    for (const auto& state : states) out.emplace(state.id, state);
    return out;
}

const RobotMaskEntry& entryOf(const RobotMask& mask, RobotId robot)
{
    const auto found = std::find_if(mask.robots.begin(), mask.robots.end(),
                                    [robot](const RobotMaskEntry& entry) { return entry.robot == robot; });
    if (found == mask.robots.end()) throw std::logic_error("robot not in mask");
    return *found;
}

bool maskedAt(const OccupancyGridLayout& layout, const RobotMask& mask, double x, double y)
{
    return mask.cells[layout.cellAt(pt(x, y))->value()] != 0;
}

// Every masked cell can touch a disc of `radius` around `centre`, and every cell
// within `radius` of it is masked.
void expectDiscMask(const OccupancyGridLayout& layout, const RobotMask& mask, WorldPoint2D centre, double radius)
{
    for (std::uint32_t id = 0; id < layout.cellCount(); ++id) {
        const auto c = *layout.centre(CellId{id});
        const double distance = std::hypot(c.x.value - centre.x.value, c.y.value - centre.y.value);
        if (distance <= radius) {
            EXPECT_EQ(mask.cells[id], 1) << "cell " << id;
        }
        if (mask.cells[id]) {
            EXPECT_LE(distance, radius + layout.circumradius().value + 1e-12) << "cell " << id;
        }
    }
}

// --- Settings and geometry -------------------------------------------------

TEST(RobotMaskSettingsTest, DefaultsAreValidAndBoundsAreChecked)
{
    EXPECT_TRUE(validateRobotMaskSettings({}).empty());
    EXPECT_EQ(kSettings.maxPoseSkew, kDefaultMaxMaskPoseSkew);
    EXPECT_EQ(kSettings.lostRobotHold, kDefaultLostRobotHold);
    const auto invalid = [](auto change) {
        RobotMaskSettings settings;
        change(settings);
        return !validateRobotMaskSettings(settings).empty();
    };
    EXPECT_TRUE(invalid([](auto& s) { s.margin = Meters{-0.001}; }));
    EXPECT_TRUE(invalid([](auto& s) { s.margin = Meters{std::nan("")}; }));
    EXPECT_TRUE(invalid([](auto& s) { s.maxMotionGrowth = Meters{0.6}; }));
    EXPECT_TRUE(invalid([](auto& s) { s.maxPoseSkew = -1ms; }));
    EXPECT_TRUE(invalid([](auto& s) { s.maxPoseSkew = kMaxMaskPoseSkew + 1ms; }));
    EXPECT_TRUE(invalid([](auto& s) { s.lostRobotHold = -1ms; }));
    EXPECT_TRUE(invalid([](auto& s) { s.body.height = Meters{-0.01}; }));
    EXPECT_TRUE(invalid([](auto& s) { s.body.maxSpeedMetersPerSecond = 0; }));
    EXPECT_FALSE(invalid([](auto& s) {
        s.maxPoseSkew = 0ms;
        s.lostRobotHold = 0ms;
        s.margin = Meters{0};
    }));
}

TEST(RobotMaskGeometryTest, DiscHullDistanceMatchesTheUnionOfInterpolatedDiscs)
{
    // The hull of two discs is the union of the discs whose centre and radius
    // interpolate linearly between them.
    std::mt19937 rng{320};
    std::uniform_real_distribution<double> coordinate(-0.2, 0.2), radius(0.0, 0.08);
    for (int trial = 0; trial < 200; ++trial) {
        const auto a = pt(coordinate(rng), coordinate(rng)), b = pt(coordinate(rng), coordinate(rng));
        const double ra = radius(rng), rb = radius(rng);
        const auto p = pt(coordinate(rng) * 1.5, coordinate(rng) * 1.5);
        double sampled = std::numeric_limits<double>::infinity();
        constexpr int samples = 4000;
        for (int k = 0; k <= samples; ++k) {
            const double t = static_cast<double>(k) / samples;
            const double cx = a.x.value + t * (b.x.value - a.x.value), cy = a.y.value + t * (b.y.value - a.y.value);
            sampled = std::min(sampled, std::hypot(p.x.value - cx, p.y.value - cy) - (ra + t * (rb - ra)));
        }
        const double exact = discHullDistance(p, a, ra, b, rb);
        EXPECT_EQ(exact <= 0.0, sampled <= 0.0) << "trial " << trial;
        if (sampled > 0.0) {
            EXPECT_NEAR(exact, sampled, 2e-4) << "trial " << trial;
        }
        EXPECT_LE(exact, sampled + 1e-12) << "never further than a sampled disc";
    }
    // Containment and equal discs.
    EXPECT_NEAR(discHullDistance(pt(0.3, 0), pt(0, 0), 0.1, pt(0.01, 0), 0.02), 0.2, 1e-12);
    EXPECT_NEAR(discHullDistance(pt(0, 0.3), pt(0, 0), 0.1, pt(0, 0), 0.1), 0.2, 1e-12);
}

TEST(RobotMaskGeometryTest, CameraGeometryComesFromTheElevatedLocalization)
{
    const auto profile = test::elevatedProfile();
    const auto camera = robotMaskCameraOf(profile);
    ASSERT_TRUE(camera.position);
    const double a = .45 / std::hypot(.45, .75), b = .75 / std::hypot(.45, .75), depth = std::hypot(.45, .75);
    EXPECT_NEAR((*camera.position)[0], 0.0, 1e-12);
    EXPECT_NEAR((*camera.position)[1], -a * depth, 1e-12);
    EXPECT_NEAR((*camera.position)[2], b * depth, 1e-12);
    ASSERT_EQ(camera.mountHeights.size(), 1U);
    EXPECT_DOUBLE_EQ(camera.mountHeights.at(RobotId{0}), 0.05);

    auto homographyOnly = profile;
    homographyOnly.localization.reset();
    const auto none = robotMaskCameraOf(homographyOnly);
    EXPECT_FALSE(none.position);
    EXPECT_TRUE(none.mountHeights.empty());
}

// --- Matched robots --------------------------------------------------------

TEST(RobotMaskTest, MatchedRobotWithoutExtrinsicsIsTheApproximateGroundDisc)
{
    const auto layout = tableLayout();
    const auto mask = buildRobotMask(layout, frameOf(5, at(1s), batchOf(5, at(1s), {measured(RobotId{1}, 0.3, 0.2, 5, at(1s))})),
                                     {}, {}, kSettings);
    ASSERT_TRUE(mask.applied());
    const auto& entry = entryOf(mask, RobotId{1});
    EXPECT_EQ(entry.reason, RobotMaskReason::MatchedFrame);
    EXPECT_TRUE(entry.masked());
    EXPECT_TRUE(entry.approximate);
    EXPECT_TRUE(mask.approximate());
    EXPECT_EQ(entry.poseSkew, Duration::zero());
    EXPECT_EQ(entry.motionGrowth.value, 0.0);
    EXPECT_EQ(entry.cells, mask.maskedCells);
    expectDiscMask(layout, mask, pt(0.3, 0.2), kMaskRadius);
}

TEST(RobotMaskTest, CalibratedSilhouetteCoversTheTallRobotProjectedFromTheCamera)
{
    const auto profile = test::elevatedProfile();
    const auto camera = robotMaskCameraOf(profile);
    const auto layout = test::gridLayout(profile.bounds, kCell);
    const double x = 0.2, y = 0.1;
    RobotMaskFrame frame{kSource, kFrame, 3, at(0s), batchOf(3, at(0s), {measured(RobotId{1}, x, y, 3, at(0s))})};
    const auto mask = buildRobotMask(layout, frame, {}, camera, kSettings);
    ASSERT_TRUE(mask.applied());
    EXPECT_FALSE(entryOf(mask, RobotId{1}).approximate);
    EXPECT_FALSE(mask.approximate());

    // Independent check: every point of the robot cylinder (radius r, height h)
    // projected onto the table along its camera ray lands in a masked cell.
    const auto& c = *camera.position;
    const double r = kSettings.body.radius.value, h = kSettings.body.height.value;
    std::size_t checked = 0;
    for (int ring = 0; ring <= 8; ++ring)
        for (int step = 0; step < 72; ++step)
            for (int level = 0; level <= 10; ++level) {
                const double angle = step * std::numbers::pi / 36, rho = r * ring / 8, z = h * level / 10;
                const double qx = x + rho * std::cos(angle), qy = y + rho * std::sin(angle);
                const double s = c[2] / (c[2] - z); // Ray through (q, z) meets the table at C + s (q - C).
                const auto cell = layout.cellAt(pt(c[0] + s * (qx - c[0]), c[1] + s * (qy - c[1])));
                if (!cell) continue;
                EXPECT_EQ(mask.cells[cell->value()], 1) << "ring " << ring << " step " << step << " level " << level;
                ++checked;
            }
    EXPECT_GT(checked, 5000U);
    // The top projects away from the camera (+y here), beyond the ground disc.
    const double topShift = (c[2] / (c[2] - h) - 1.0) * (y - c[1]);
    EXPECT_GT(topShift, 0.03);
    EXPECT_TRUE(maskedAt(layout, mask, x, y + kMaskRadius + topShift * 0.9));
    EXPECT_FALSE(maskedAt(layout, mask, x, y - kMaskRadius - 2 * kCell)) << "nothing grows towards the camera";
}

TEST(RobotMaskTest, MountHeightRaisesTheSilhouetteAndAFlatRobotIsExact)
{
    const auto profile = test::elevatedProfile();
    const auto camera = robotMaskCameraOf(profile);
    const auto layout = test::gridLayout(profile.bounds, kCell);
    auto flat = kSettings;
    flat.body.height = Meters{0.0};
    const auto frame = frameOf(1, at(0s),
                               batchOf(1, at(0s), {measured(RobotId{0}, -0.2, 0.1, 1, at(0s)),
                                                   measured(RobotId{1}, 0.2, 0.1, 1, at(0s))}));
    const auto mask = buildRobotMask(layout, frame, {}, camera, flat);
    // Robot 1 has no mount and no body height: an exact ground disc.
    EXPECT_FALSE(entryOf(mask, RobotId{1}).approximate);
    // Robot 0's 5 cm mount height still raises its silhouette.
    EXPECT_GT(entryOf(mask, RobotId{0}).cells, entryOf(mask, RobotId{1}).cells);
}

TEST(RobotMaskTest, ACameraNotAboveTheRobotFallsBackToTheApproximateDisc)
{
    const auto layout = tableLayout();
    RobotMaskCamera low;
    low.position = std::array<double, 3>{0.3, -0.5, kSettings.body.height.value};
    const auto mask = buildRobotMask(
        layout, frameOf(1, at(0s), batchOf(1, at(0s), {measured(RobotId{1}, 0.3, 0.2, 1, at(0s))})), {}, low, kSettings);
    EXPECT_TRUE(entryOf(mask, RobotId{1}).approximate);
    expectDiscMask(layout, mask, pt(0.3, 0.2), kMaskRadius);
}

TEST(RobotMaskTest, MismatchedBatchesAndMeasurementsAreRejected)
{
    const auto layout = tableLayout();
    const auto check = [&](MetricObservationBatchPtr batch, const char* what) {
        const auto mask = buildRobotMask(layout, frameOf(7, at(1s), std::move(batch)),
                                         robots({tracked(RobotId{2}, 0.1, 0.1, at(1s))}), {}, kSettings);
        EXPECT_EQ(mask.status, RobotMaskStatus::MatchedFrameMismatch) << what;
        EXPECT_TRUE(mask.cells.empty()) << what;
        EXPECT_TRUE(mask.robots.empty()) << what;
    };
    const auto good = measured(RobotId{1}, 0.3, 0.2, 7, at(1s));
    check(batchOf(6, at(1s), {}), "batch sequence");
    check(batchOf(7, at(1s) - 1ms, {}), "batch capture time");
    auto otherSource = std::const_pointer_cast<MetricObservationBatch>(batchOf(7, at(1s), {}));
    otherSource->provenance.sourceId = "camera-1";
    check(otherSource, "batch source");
    auto otherFrame = std::const_pointer_cast<MetricObservationBatch>(batchOf(7, at(1s), {}));
    otherFrame->provenance.frameId = "other";
    check(otherFrame, "batch world frame");
    check(batchOf(7, at(1s), {good, measured(RobotId{2}, 0.1, 0.1, 6, at(1s))}), "measurement sequence");
    check(batchOf(7, at(1s), {good, measured(RobotId{2}, 0.1, 0.1, 7, at(900ms))}), "measurement capture time");
    check(batchOf(7, at(1s), {good, measured(RobotId{2}, 0.1, 0.1, 7, at(1s), "other")}), "measurement frame");

    EXPECT_TRUE(buildRobotMask(layout, frameOf(7, at(1s), batchOf(7, at(1s), {good})), {}, {}, kSettings).applied());
}

TEST(RobotMaskTest, AnInvalidBatchMasksNoMeasurementButRobotsStillFallBack)
{
    const auto layout = tableLayout();
    const auto batch =
        batchOf(4, at(1s), {measured(RobotId{1}, 0.3, 0.2, 4, at(1s))}, MetricObservationStatus::PlacementUnverified);
    const auto mask = buildRobotMask(layout, frameOf(4, at(1s), batch),
                                     robots({tracked(RobotId{2}, 0.1, 0.1, at(900ms))}), {}, kSettings);
    ASSERT_TRUE(mask.applied());
    ASSERT_EQ(mask.robots.size(), 1U);
    EXPECT_EQ(entryOf(mask, RobotId{2}).reason, RobotMaskReason::RecentPose);
    EXPECT_FALSE(maskedAt(layout, mask, 0.3, 0.2));
}

// --- Missed tags -----------------------------------------------------------

TEST(RobotMaskTest, AMissedTagFallsBackToARecentPoseWithMotionGrowth)
{
    const auto layout = tableLayout();
    const auto mask = buildRobotMask(layout, frameOf(9, at(1s), batchOf(9, at(1s), {})),
                                     robots({tracked(RobotId{1}, 0.3, 0.2, at(800ms))}), {}, kSettings);
    const auto& entry = entryOf(mask, RobotId{1});
    EXPECT_EQ(entry.reason, RobotMaskReason::RecentPose);
    EXPECT_EQ(entry.tracking, TrackingStatus::Fresh) << "evaluated at the frame capture time";
    EXPECT_EQ(entry.poseSkew, 200ms);
    const double growth = kSettings.body.maxSpeedMetersPerSecond * 0.2;
    EXPECT_NEAR(entry.motionGrowth.value, growth, 1e-12);
    expectDiscMask(layout, mask, pt(0.3, 0.2), kMaskRadius + growth);

    // A pose newer than the frame (the worker is behind) is skewed the other way.
    const auto newer = buildRobotMask(layout, frameOf(9, at(1s)), robots({tracked(RobotId{1}, 0.3, 0.2, at(1100ms))}),
                                      {}, kSettings);
    EXPECT_EQ(entryOf(newer, RobotId{1}).reason, RobotMaskReason::RecentPose);
    EXPECT_EQ(entryOf(newer, RobotId{1}).poseSkew, 100ms);
}

TEST(RobotMaskTest, ExcessFallbackSkewUnmasksTheRobot)
{
    const auto layout = tableLayout();
    const auto skewed = [&](Duration skew) {
        return buildRobotMask(layout, frameOf(9, at(1s)), robots({tracked(RobotId{1}, 0.3, 0.2, at(1s) - skew)}), {},
                              kSettings);
    };
    EXPECT_EQ(entryOf(skewed(kSettings.maxPoseSkew), RobotId{1}).reason, RobotMaskReason::RecentPose);
    const auto beyond = skewed(kSettings.maxPoseSkew + 1ms);
    EXPECT_EQ(entryOf(beyond, RobotId{1}).reason, RobotMaskReason::SkewExceeded);
    EXPECT_FALSE(entryOf(beyond, RobotId{1}).masked());
    EXPECT_EQ(beyond.maskedCells, 0U);
}

TEST(RobotMaskTest, MotionGrowthIsCapped)
{
    auto settings = kSettings;
    settings.maxPoseSkew = 2s;
    const auto mask = buildRobotMask(tableLayout(), frameOf(9, at(2s)),
                                     robots({tracked(RobotId{1}, 0.3, 0.2, at(1s))}), {}, settings);
    EXPECT_NEAR(entryOf(mask, RobotId{1}).motionGrowth.value, settings.maxMotionGrowth.value, 1e-12);
}

TEST(RobotMaskTest, LostTagTransitionsAreDeterministic)
{
    const auto layout = tableLayout();
    const auto state = tracked(RobotId{1}, 0.3, 0.2, at(0s)); // Last seen at t = 0.
    auto lenient = kSettings;
    lenient.maxPoseSkew = 10s; // Let the lost-robot hold decide.
    const auto reasonAt = [&](Duration t, const RobotMaskSettings& settings) {
        const auto mask = buildRobotMask(layout, frameOf(1, at(t)), robots({state}), {}, settings);
        return std::pair{entryOf(mask, RobotId{1}).reason, entryOf(mask, RobotId{1}).tracking};
    };
    using R = RobotMaskReason;
    using T = TrackingStatus;
    EXPECT_EQ(reasonAt(200ms, kSettings), std::pair(R::RecentPose, T::Fresh));
    EXPECT_EQ(reasonAt(250ms, kSettings), std::pair(R::RecentPose, T::Stale));
    EXPECT_EQ(reasonAt(251ms, kSettings), std::pair(R::SkewExceeded, T::Stale));
    EXPECT_EQ(reasonAt(2s, kSettings), std::pair(R::SkewExceeded, T::Lost));
    // With a long skew limit, a lost robot stays masked until the hold ends.
    EXPECT_EQ(reasonAt(2s, lenient), std::pair(R::RecentPose, T::Lost));
    EXPECT_EQ(reasonAt(1s + kSettings.lostRobotHold - 1ms, lenient), std::pair(R::RecentPose, T::Lost));
    EXPECT_EQ(reasonAt(1s + kSettings.lostRobotHold, lenient), std::pair(R::LostBeyondHold, T::Lost));
    // Re-evaluating the same inputs gives the same answer.
    EXPECT_EQ(reasonAt(2s, lenient), reasonAt(2s, lenient));
}

TEST(RobotMaskTest, PosesTheMaskerCannotPlaceAreNotMasked)
{
    const auto layout = tableLayout();
    auto invalidated = tracked(RobotId{2}, 0.2, 0.2, at(1s));
    invalidated.tracking->invalidated = true;
    const RobotState untracked{RobotId{3}, Timestamp{}, std::nullopt, std::nullopt, std::nullopt};
    const auto mask = buildRobotMask(
        layout, frameOf(1, at(1s)),
        robots({invalidated, untracked, tracked(RobotId{4}, 0.3, 0.2, at(1s), std::nullopt),
                tracked(RobotId{5}, 0.4, 0.2, at(1s), "other")}),
        {}, kSettings);
    EXPECT_EQ(entryOf(mask, RobotId{2}).reason, RobotMaskReason::TrackingInvalidated);
    EXPECT_EQ(entryOf(mask, RobotId{3}).reason, RobotMaskReason::NoTrackedPose);
    EXPECT_EQ(entryOf(mask, RobotId{4}).reason, RobotMaskReason::PoseFrameMismatch);
    EXPECT_EQ(entryOf(mask, RobotId{5}).reason, RobotMaskReason::PoseFrameMismatch);
    EXPECT_EQ(mask.maskedCells, 0U);
    for (const auto& entry : mask.robots) EXPECT_STRNE(robotMaskReasonName(entry.reason), "unknown robot mask reason");
}

// --- Applying a mask and the temporal filter -------------------------------

ObstacleObservation observationOf(const OccupancyGridLayout& layout, std::uint64_t sequence, Timestamp capturedAt,
                                  Kind fill)
{
    ObstacleObservation observation{.sourceId = kSource, .inputGeneration = 1, .calibrationRevision = "rev",
                                    .frameId = kFrame, .layout = layout.key(), .frameSequence = sequence,
                                    .capturedAt = capturedAt, .processingTime = {}, .counts = {}, .cells = {},
                                    .matchedBatch = {}};
    observation.cells.assign(layout.cellCount(), fill);
    for (const auto kind : observation.cells) {
        switch (kind) {
        case Kind::Free: ++observation.counts.free; break;
        case Kind::Hit: ++observation.counts.hit; break;
        case Kind::Ambiguous: ++observation.counts.ambiguous; break;
        case Kind::Masked: ++observation.counts.masked; break;
        case Kind::Unobservable: ++observation.counts.unobservable; break;
        }
    }
    return observation;
}

// Free everywhere, Hit on the cells within `radius` of each robot centre.
ObstacleObservation withRobots(const OccupancyGridLayout& layout, std::uint64_t sequence, Timestamp capturedAt,
                               const std::vector<WorldPoint2D>& centres, double radius)
{
    auto observation = observationOf(layout, sequence, capturedAt, Kind::Free);
    for (std::uint32_t id = 0; id < layout.cellCount(); ++id) {
        const auto c = *layout.centre(CellId{id});
        for (const auto& centre : centres)
            if (std::hypot(c.x.value - centre.x.value, c.y.value - centre.y.value) <= radius) {
                observation.cells[id] = Kind::Hit;
                --observation.counts.free;
                ++observation.counts.hit;
                break;
            }
    }
    return observation;
}

TEST(RobotMaskApplyTest, MasksObservableCellsOnlyAndRecounts)
{
    const auto layout = tableLayout();
    auto observation = observationOf(layout, 1, at(0s), Kind::Free);
    observation.cells[0] = Kind::Unobservable;
    observation.cells[1] = Kind::Hit;
    observation.counts = {1, layout.cellCount() - 2, 1, 0, 0};
    RobotMask mask;
    mask.cells.assign(layout.cellCount(), 1);
    ASSERT_TRUE(applyRobotMask(observation, mask));
    EXPECT_EQ(observation.cells[0], Kind::Unobservable);
    EXPECT_EQ(observation.cells[1], Kind::Masked);
    EXPECT_EQ(observation.counts, (CellEvidenceCounts{1, 0, 0, 0, layout.cellCount() - 1}));

    const auto before = observation;
    mask.cells.pop_back();
    EXPECT_FALSE(applyRobotMask(observation, mask));
    mask.cells.push_back(1);
    mask.status = RobotMaskStatus::MatchedFrameMismatch;
    EXPECT_FALSE(applyRobotMask(observation, mask));
    EXPECT_EQ(observation.cells, before.cells);
}

TEST(RobotMaskTrackerTest, MaskedCellsKeepStateAndCountersExposeMaskedSinceAndNeverCertifyFree)
{
    const auto layout = tableLayout();
    ObstacleTracker tracker;
    ASSERT_TRUE(tracker.bind(evidenceBindingOf(observationOf(layout, 0, at(0s), Kind::Free))));
    const auto ingest = [&](ObstacleObservation observation) {
        ASSERT_TRUE(tracker.ingest(observation, observation.capturedAt).applied());
    };
    const auto parked = layout.cellAt(pt(0.3, 0.2))->value();
    const auto unseen = layout.cellAt(pt(0.1, 0.1))->value();
    // Certify the table Free except one cell that is still Unverified.
    for (std::uint64_t s = 1; s <= 2; ++s) {
        auto observation = observationOf(layout, s, at(s * 200ms), Kind::Free);
        observation.cells[unseen] = Kind::Ambiguous;
        --observation.counts.free;
        ++observation.counts.ambiguous;
        ingest(observation);
    }
    // One stray hit on the parked cell: ego tentative evidence.
    auto stray = observationOf(layout, 3, at(600ms), Kind::Free);
    stray.cells[parked] = Kind::Hit;
    --stray.counts.free;
    ++stray.counts.hit;
    ingest(stray);
    ASSERT_TRUE(tracker.cell(CellId{parked})->tentative);
    const auto beforeMask = *tracker.filterState(CellId{parked});

    // A robot parks over both cells and is masked for many frames.
    const auto mask = buildRobotMask(layout, frameOf(4, at(800ms)),
                                     robots({tracked(RobotId{1}, 0.3, 0.2, at(800ms)),
                                             tracked(RobotId{2}, 0.1, 0.1, at(800ms))}), {}, kSettings);
    for (std::uint64_t s = 4; s < 30; ++s) {
        auto observation = withRobots(layout, s, at(s * 200ms), {pt(0.3, 0.2), pt(0.1, 0.1)}, 0.03);
        ASSERT_TRUE(applyRobotMask(observation, mask));
        ingest(observation);
    }
    const auto parkedState = *tracker.filterState(CellId{parked});
    EXPECT_EQ(parkedState.state, beforeMask.state) << "state retained";
    EXPECT_EQ(parkedState.consecutiveHits, beforeMask.consecutiveHits) << "counters retained";
    EXPECT_EQ(parkedState.consecutiveMisses, beforeMask.consecutiveMisses);
    EXPECT_TRUE(parkedState.tentative) << "ego tentative evidence is not suppressed";
    EXPECT_EQ(parkedState.maskedSince, at(800ms));
    const auto unseenState = *tracker.cell(CellId{unseen});
    EXPECT_EQ(unseenState.state, DetectedCellState::Unverified) << "masking never certifies Free";
    EXPECT_EQ(unseenState.maskedSince, at(800ms));
    EXPECT_EQ(tracker.snapshot()->counts.confirmed, 0U) << "the parked robots never became obstacles";
}

// --- Keep-out release against the filtered map -----------------------------

TEST(RobotMaskTrackerTest, AStaleFreeStateUnderALostRobotNeverReleasesItsKeepOut)
{
    const auto layout = tableLayout();
    const auto shared = std::make_shared<const OccupancyGridLayout>(layout);
    ObstacleTracker tracker;
    ASSERT_TRUE(tracker.bind(evidenceBindingOf(observationOf(layout, 0, at(0s), Kind::Free))));
    std::uint64_t sequence = 0;
    const auto push = [&](ObstacleObservation observation) {
        ASSERT_TRUE(tracker.ingest(observation, observation.capturedAt).applied());
    };
    const auto next = [&] { ++sequence; return std::pair{sequence, at(sequence * 200ms)}; };
    // Empty table certified Free.
    for (int i = 0; i < 3; ++i) {
        const auto [s, t] = next();
        push(observationOf(layout, s, t, Kind::Free));
    }
    // A robot drives in, is tracked and masked, then its tag is lost.
    RobotKeepOutTracker keepOuts;
    keepOuts.bindFrame(kFrame);
    auto robot = tracked(RobotId{1}, 0.3, 0.2, at(0s));
    for (int i = 0; i < 5; ++i) {
        const auto [s, t] = next();
        robot.pose = Pose2D{Meters{0.3}, Meters{0.2}, Radians{0}};
        robot.poseUpdatedAt = t;
        keepOuts.update(robots({robot}), t);
        auto observation = withRobots(layout, s, t, {pt(0.3, 0.2)}, 0.03);
        const auto mask = buildRobotMask(layout, frameOf(s, t, batchOf(s, t, {measured(RobotId{1}, 0.3, 0.2, s, t)})),
                                         robots({robot}), {}, kSettings);
        ASSERT_TRUE(applyRobotMask(observation, mask));
        push(observation);
    }
    const auto lastSeen = *robot.poseUpdatedAt;
    const auto coverageNow = [&] {
        return KeepOutCoverage{kFrame, true, shared, std::make_shared<const DetectedOccupancy>(*tracker.snapshot())};
    };
    // Lost: the keep-out is retained, and the robot was lifted away. The cells
    // under it still hold their old Free state.
    const auto lostTime = lastSeen + kThresholds.lostAfter;
    keepOuts.update(robots({robot}), lostTime);
    ASSERT_EQ(keepOuts.lostCount(), 1U);
    EXPECT_EQ(tracker.cell(*layout.cellAt(pt(0.3, 0.2)))->state, DetectedCellState::Free);
    EXPECT_TRUE(keepOuts.releaseCovered(coverageNow()).empty()) << "no evidence after the loss yet";

    // First unmasked frame after the loss: Free evidence, but not yet verified.
    sequence = static_cast<std::uint64_t>((lostTime - at(0s)) / 200ms) + 1;
    const auto first = at(sequence * 200ms);
    push(observationOf(layout, sequence, first, Kind::Free));
    keepOuts.update(robots({robot}), first);
    EXPECT_TRUE(keepOuts.releaseCovered(coverageNow()).empty()) << "one unmasked Free frame is not verification";
    // initFreeMisses unmasked Free frames verify the whole disc.
    for (int i = 1; i < kDefaultObstacleInitFreeMisses; ++i) {
        const auto [s, t] = next();
        push(observationOf(layout, s, t, Kind::Free));
    }
    const auto released = keepOuts.releaseCovered(coverageNow());
    ASSERT_EQ(released.size(), 1U);
    EXPECT_EQ(released.front().reason, KeepOutRelease::CoverageVerified);
    // The world model keeps the lost pose; later refreshes do not bring the disc back.
    for (int i = 0; i < 3; ++i) {
        const auto [s, t] = next();
        keepOuts.update(robots({robot}), t);
        EXPECT_TRUE(keepOuts.keepOuts().empty());
        EXPECT_TRUE(keepOuts.releaseCovered(coverageNow()).empty());
    }
}

TEST(RobotMaskTest, TheFallbackWorksOnPosesStoredByTheMetricTracker)
{
    // Poses reach the world model through ingestMetricBatch with the batch's
    // provenance, as OpenCvMetricObservation stamps it on every measurement.
    WorldModel world;
    RobotTracker tracker{world, kThresholds};
    const auto seenAt = at(1s);
    auto batch = std::const_pointer_cast<MetricObservationBatch>(batchOf(11, seenAt, {}));
    auto measurement = measured(RobotId{1}, 0.3, 0.2, 11, seenAt);
    measurement.provenance = batch->provenance;
    batch->measurements.push_back(measurement);
    const auto ingested = ingestMetricBatchWithOutcomes(tracker, batch, seenAt);
    ASSERT_EQ(ingested.accepted, std::vector<RobotId>{RobotId{1}});
    const auto stored = world.snapshot().robots;
    ASSERT_TRUE(stored.at(RobotId{1}).tracking->provenance);
    EXPECT_EQ(stored.at(RobotId{1}).tracking->provenance->frameId, kFrame);

    // The next frame misses the tag: the stored pose masks it.
    const auto mask = buildRobotMask(tableLayout(), frameOf(12, seenAt + 200ms, batchOf(12, seenAt + 200ms, {})),
                                     stored, {}, kSettings);
    EXPECT_EQ(entryOf(mask, RobotId{1}).reason, RobotMaskReason::RecentPose);
    EXPECT_GT(mask.maskedCells, 0U);
}

// --- End to end on rendered frames (validated fixture envelope) ------------

// The elevated fixture camera (analytic pinhole, R and t below), independent of
// the masking code: world ray direction of a raw pixel.
std::array<double, 3> rayOf(double u, double v)
{
    const double a = .45 / std::hypot(.45, .75), b = .75 / std::hypot(.45, .75);
    const double cu = 960, cv = 540, focal = 1100;
    const std::array<double, 3> cameraRay{(u - cu) / focal, (v - cv) / focal, 1.0};
    const std::array<double, 9> worldToCamera{1, 0, 0, 0, -b, -a, 0, a, -b};
    std::array<double, 3> ray{};
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j) ray[i] += worldToCamera[j * 3 + i] * cameraRay[j];
    return ray;
}

struct Cylinder {
    double x, y, radius, height;
};

// Grey matte table; every pixel whose camera ray passes through a robot
// cylinder between the table and its top is painted dark.
test::SyntheticImage renderTable(const std::vector<Cylinder>& robots)
{
    const double a = .45 / std::hypot(.45, .75), b = .75 / std::hypot(.45, .75), depth = std::hypot(.45, .75);
    const std::array<double, 3> camera{0.0, -a * depth, b * depth};
    test::SyntheticImage image{1920, 1080, PixelFormat::Rgb8, {150, 150, 150}};
    for (std::uint32_t row = 0; row < image.height; ++row)
        for (std::uint32_t column = 0; column < image.width; ++column) {
            const auto ray = rayOf(column, row);
            if (ray[2] >= 0) continue;
            const double s = -camera[2] / ray[2];
            const double tx = camera[0] + s * ray[0], ty = camera[1] + s * ray[1];
            for (const auto& robot : robots) {
                // The ray between heights 0 and h is the segment from the table
                // point towards the camera foot, scaled by h / cz.
                const double fraction = robot.height / camera[2];
                const double ex = (camera[0] - tx) * fraction, ey = (camera[1] - ty) * fraction;
                const double length = ex * ex + ey * ey;
                const double t = length > 0
                    ? std::clamp(((robot.x - tx) * ex + (robot.y - ty) * ey) / length, 0.0, 1.0) : 0.0;
                if (std::hypot(tx + t * ex - robot.x, ty + t * ey - robot.y) <= robot.radius) {
                    image.set(column, row, {40, 40, 40});
                    break;
                }
            }
        }
    return image;
}

class RobotMaskPipelineTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        layout = std::make_shared<const OccupancyGridLayout>(test::gridLayout(profile.bounds, kCell));
        const test::PinholePointUndistorter lens;
        auto built = CellLabelMap::build(profile, "rev", *layout, source, profile.intrinsics.width,
                                         profile.intrinsics.height, lens);
        ASSERT_TRUE(built) << built.message;
        labels = std::make_shared<const CellLabelMap>(std::move(*built.map));
        detector.setWorkspaceMask(labels->workspaceMask());
        ASSERT_TRUE(detector.captureBackground(renderTable({}).frame(1)).applied);
        ASSERT_TRUE(tracker.bind({source, 1, "rev", profile.frameId, layout->key()}));
    }

    // One frame through segmentation, the pixel-to-cell map, the robot mask,
    // cell evidence and the temporal filter.
    ObstacleObservation process(std::uint64_t sequence, const std::vector<Cylinder>& scene,
                                const std::vector<Cylinder>& tagsSeen, const std::map<RobotId, RobotState>& world,
                                const RobotMaskCamera& camera, RobotMask* maskOut = nullptr)
    {
        const auto frame = renderTable(scene).frame(sequence);
        std::vector<MetricPoseMeasurement> measurements;
        for (std::size_t i = 0; i < tagsSeen.size(); ++i)
            measurements.push_back(measured(RobotId{static_cast<std::uint32_t>(i + 1)}, tagsSeen[i].x, tagsSeen[i].y,
                                            sequence, frame.capturedAt, profile.frameId));
        auto batch = std::const_pointer_cast<MetricObservationBatch>(batchOf(sequence, frame.capturedAt, measurements));
        batch->provenance.frameId = profile.frameId;
        batch->provenance.sourceId = source;
        const auto mask = buildRobotMask(*layout, {source, profile.frameId, sequence, frame.capturedAt, batch}, world,
                                         camera, kSettings);
        EXPECT_TRUE(mask.applied());
        const auto outcome = detector.detect(frame);
        EXPECT_EQ(outcome.status, ObstacleDetectionStatus::Valid) << outcome.error;
        auto evidence = buildCellEvidence(*labels, outcome.mask->foreground, mask.cells, CellEvidenceSettings{});
        ObstacleObservation observation{.sourceId = source, .inputGeneration = 1, .calibrationRevision = "rev",
                                        .frameId = profile.frameId, .layout = layout->key(),
                                        .frameSequence = sequence, .capturedAt = frame.capturedAt,
                                        .processingTime = {}, .counts = evidence->counts,
                                        .cells = std::move(evidence->cells), .matchedBatch = batch};
        EXPECT_TRUE(tracker.ingest(observation, frame.capturedAt).applied());
        if (maskOut) *maskOut = mask;
        return observation;
    }

    WorkspaceCalibrationProfile profile{test::elevatedProfile()};
    std::string source{profile.intrinsics.sourceId}; // The label map is bound to the calibrated camera.
    std::shared_ptr<const OccupancyGridLayout> layout;
    std::shared_ptr<const CellLabelMap> labels;
    BackgroundDifferenceDetector detector;
    ObstacleTracker tracker;
};

// The validated envelope: a robot no wider and no taller than the configured
// body, measured exactly in the frame, on a matte table under fixed light.
constexpr double kRobotRadius = 0.03, kRobotHeight = 0.05;

TEST_F(RobotMaskPipelineTest, AMovingMatchedRobotNeverLeaksIntoStaticDetection)
{
    const auto camera = robotMaskCameraOf(profile);
    for (std::uint64_t s = 2; s <= 3; ++s) process(s, {}, {}, {}, camera); // Certify the table Free.
    ASSERT_EQ(tracker.snapshot()->counts.confirmed, 0U);
    std::size_t maskedTotal = 0;
    for (std::uint64_t step = 0; step < 12; ++step) {
        const Cylinder robot{-0.3 + 0.05 * static_cast<double>(step), 0.05, kRobotRadius, kRobotHeight};
        const auto observation = process(4 + step, {robot}, {robot}, {}, camera);
        EXPECT_EQ(observation.counts.hit, 0U) << "step " << step;
        EXPECT_EQ(observation.counts.ambiguous, 0U) << "step " << step;
        maskedTotal += observation.counts.masked;
        const auto snapshot = *tracker.snapshot();
        EXPECT_EQ(snapshot.counts.confirmed, 0U) << "step " << step;
        EXPECT_EQ(snapshot.counts.tentative, 0U) << "step " << step;
    }
    EXPECT_GT(maskedTotal, 0U);
}

TEST_F(RobotMaskPipelineTest, TheApproximateGroundDiscLeaksATallRobotSeenObliquely)
{
    for (std::uint64_t s = 2; s <= 3; ++s) process(s, {}, {}, {}, {});
    std::size_t leaked = 0;
    for (std::uint64_t step = 0; step < 4; ++step) {
        const Cylinder robot{-0.2 + 0.1 * static_cast<double>(step), 0.15, kRobotRadius, kRobotHeight};
        leaked += process(4 + step, {robot}, {robot}, {}, {}).counts.hit;
    }
    EXPECT_GT(leaked, 0U) << "the fixture must exercise height: without extrinsics the top leaks";
    EXPECT_GT(tracker.snapshot()->counts.tentative + tracker.snapshot()->counts.confirmed, 0U);
}

TEST_F(RobotMaskPipelineTest, AMissedTagIsCoveredWithinTheSkewAndShowsUpBeyondIt)
{
    const auto camera = robotMaskCameraOf(profile);
    for (std::uint64_t s = 2; s <= 3; ++s) process(s, {}, {}, {}, camera);
    // Frame 4: measured at x = 0. The tracker stores that pose.
    Cylinder robot{0.0, 0.05, kRobotRadius, kRobotHeight};
    const auto seenAt = renderTable({}).frame(4).capturedAt;
    process(4, {robot}, {robot}, {}, camera);
    const auto world = robots({tracked(RobotId{1}, robot.x, robot.y, seenAt, profile.frameId)});

    // Frame 5 (200 ms later): the tag is missed while the robot moves 25 mm.
    robot.x += 0.025;
    RobotMask mask;
    auto observation = process(5, {robot}, {}, world, camera, &mask);
    EXPECT_EQ(entryOf(mask, RobotId{1}).reason, RobotMaskReason::RecentPose);
    EXPECT_NEAR(entryOf(mask, RobotId{1}).motionGrowth.value, 0.03, 1e-9);
    EXPECT_EQ(observation.counts.hit, 0U) << "the fallback mask covers the motion";
    EXPECT_EQ(tracker.snapshot()->counts.tentative, 0U);

    // Frame 6 (400 ms after the pose): beyond the skew, the robot is not hidden.
    observation = process(6, {robot}, {}, world, camera, &mask);
    EXPECT_EQ(entryOf(mask, RobotId{1}).reason, RobotMaskReason::SkewExceeded);
    EXPECT_GT(observation.counts.hit, 0U);
    EXPECT_GT(tracker.snapshot()->counts.tentative, 0U) << "an unplaced robot becomes tentative evidence";
}

} // namespace
} // namespace micro_robot
