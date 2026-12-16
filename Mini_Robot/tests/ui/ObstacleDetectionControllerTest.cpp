#include "app/ObstacleDetectionController.hpp"
#include "app/VisionController.hpp"
#include "planning/PlanningMap.hpp"
#include "ui/ObstacleDetectionPanel.hpp"
#include "world/WorldModel.hpp"

#include "../calibration/HomographyFixtures.hpp"
#include "../vision/ObstacleGeometryFixtures.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QElapsedTimer>
#include <QLabel>
#include <QPushButton>
#include <QThread>

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <map>
#include <mutex>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;

constexpr std::uint32_t kWidth = 1000, kHeight = 800;
const GridSpec kGrid{Meters{0.05}, GridConnectivity::Eight};

bool until(const std::function<bool()>& done)
{
    QElapsedTimer timer;
    timer.start();
    while (!done() && timer.elapsed() < 10000) {
        QApplication::processEvents();
        QThread::yieldCurrentThread();
    }
    return done();
}

// Overhead fixture: x = 0.00125 u - 0.125, y = 0.7 - 0.001 v on a 1 x 0.6 m table.
WorkspaceCalibrationProfile overheadProfile()
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    return profile;
}

FramePtr frameAt(std::uint64_t sequence, std::chrono::milliseconds at, std::uint32_t width = kWidth)
{
    auto frame = std::make_shared<Frame>();
    frame->sequence = sequence;
    frame->capturedAt = Timestamp{} + at;
    frame->width = width;
    frame->height = kHeight;
    frame->strideBytes = width;
    frame->pixelFormat = PixelFormat::Gray8;
    frame->pixels = std::make_shared<const std::vector<std::byte>>(static_cast<std::size_t>(width) * kHeight);
    return frame;
}

MetricObservationBatchPtr batchFor(const Frame& frame, std::vector<WorldPoint2D> robots = {},
                                   std::optional<PlacementReport> placement = std::nullopt)
{
    auto batch = std::make_shared<MetricObservationBatch>();
    batch->status = MetricObservationStatus::Valid;
    batch->provenance.sourceId = "camera-a";
    batch->provenance.frameSequence = frame.sequence;
    batch->provenance.observedAt = frame.capturedAt;
    batch->provenance.frameId = overheadProfile().frameId;
    std::uint32_t id = 1;
    for (const auto& robot : robots) {
        MetricPoseMeasurement measurement{RobotId{id++}, {robot.x, robot.y, Radians{0}}, frame.capturedAt,
                                          frame.sequence, 20, {}};
        measurement.worldFrameId = overheadProfile().frameId;
        batch->measurements.push_back(std::move(measurement));
    }
    batch->placement = std::move(placement);
    return batch;
}

// Detector double: synthetic foreground masks instead of images, an optional
// gate that holds a job on the worker, and a record of what the worker did.
class ScriptedDetector final : public IObstacleDetector {
public:
    void setWorkspaceMask(PixelMask mask) override
    {
        maskWidth = mask.width;
        maskedPixels = static_cast<std::size_t>(std::count(mask.values.begin(), mask.values.end(), kMaskSet));
    }
    BackgroundCaptureOutcome captureBackground(const Frame& frame) override
    {
        ++captures;
        captured = frame.sequence;
        background = true;
        return {true, {}};
    }
    void resetBackground() override
    {
        ++resets;
        background = false;
    }
    bool hasBackground() const override { return background; }
    ObstacleDetectionOutcome detect(const Frame& frame) override
    {
        onWorker = QThread::currentThread() != QApplication::instance()->thread();
        {
            std::unique_lock lock{mutex};
            ++entered;
            changed.notify_all();
            changed.wait(lock, [this] { return !gated || permits > 0; });
            if (gated) --permits;
        }
        detected.push_back(frame.sequence);
        if (!background) return {ObstacleDetectionStatus::NoBackground, std::nullopt, "no background"};
        ObstacleMask mask;
        mask.foreground = PixelMask{frame.width, frame.height,
                                    std::vector<std::uint8_t>(static_cast<std::size_t>(frame.width) * frame.height, kMaskClear)};
        for (const auto& block : foreground)
            for (std::uint32_t row = block.row; row < block.row + block.size; ++row)
                for (std::uint32_t column = block.column; column < block.column + block.size; ++column)
                    mask.foreground.values[static_cast<std::size_t>(row) * frame.width + column] = kMaskSet;
        mask.frameSequence = frame.sequence;
        mask.capturedAt = frame.capturedAt;
        mask.stats.chromaUsed = true;
        return {ObstacleDetectionStatus::Valid, std::move(mask), {}};
    }
    void release(int count = 1)
    {
        {
            std::lock_guard lock{mutex};
            permits += count;
        }
        changed.notify_all();
    }
    bool waitEntered(int count)
    {
        std::unique_lock lock{mutex};
        return changed.wait_for(lock, 10s, [&] { return entered >= count; });
    }

    // Square foreground blocks by top-left raw pixel.
    struct Block {
        std::uint32_t column{}, row{}, size{};
    };
    std::vector<Block> foreground;
    std::atomic<bool> gated{};
    std::atomic<bool> onWorker{};
    std::atomic<int> captures{}, resets{};
    std::atomic<std::uint64_t> captured{};
    std::atomic<std::uint32_t> maskWidth{};
    std::atomic<std::size_t> maskedPixels{};
    std::vector<std::uint64_t> detected; // Worker writes, read after jobs finish.
    std::atomic<bool> background{};

private:
    std::mutex mutex;
    std::condition_variable changed;
    int entered{};
    int permits{};
};

ObstacleDetectionSettings enabledSettings(std::chrono::milliseconds period = 200ms)
{
    ObstacleDetectionSettings settings;
    settings.enabled = true;
    settings.period = period;
    // A 20 mm body with a 5 mm margin and no uncertainty: a 25 mm ground disc.
    settings.robotMask.body.radius = Meters{0.02};
    settings.robotMask.body.localizationUncertainty = Meters{0.0};
    settings.robotMask.margin = Meters{0.005};
    settings.grid = kGrid;
    return settings;
}

ObstacleDetectionSettings disabledSettings()
{
    ObstacleDetectionSettings settings;
    settings.grid = kGrid;
    return settings;
}

struct Fixture {
    ScriptedDetector* detector{};
    std::unique_ptr<ObstacleDetectionController> detection;
    std::vector<ObstacleObservationPtr> observations;
    int clears{};
    std::uint64_t sequence{};
    std::chrono::milliseconds clock{};

    explicit Fixture(ObstacleDetectionSettings settings = enabledSettings())
    {
        auto scripted = std::make_unique<ScriptedDetector>();
        detector = scripted.get();
        detection = std::make_unique<ObstacleDetectionController>(
            std::move(scripted), std::make_shared<const test::PinholePointUndistorter>(), settings);
        QObject::connect(detection.get(), &ObstacleDetectionController::observationAvailable, detection.get(),
                         [this](ObstacleObservationPtr observation) {
                             if (observation) observations.push_back(std::move(observation));
                             else ++clears;
                         });
        detection->setCalibration(overheadProfile());
    }
    ~Fixture()
    {
        detector->gated = false;
        detector->release(100);
        detection->shutdown();
        (void)until([&] { return detection->isStopped(); });
    }
    // Feeds the next frame `step` after the previous one, with its own batch.
    FramePtr feed(std::chrono::milliseconds step = 250ms, std::vector<WorldPoint2D> robots = {},
                  const QString& source = QStringLiteral("camera-a"))
    {
        clock += step;
        auto frame = frameAt(++sequence, clock);
        detection->receiveMatched(source, frame, batchFor(*frame, std::move(robots)));
        return frame;
    }
    // A frame first binds the source; a capture request is for that source.
    bool captureBackground()
    {
        feed();
        detection->requestBackgroundCapture();
        feed();
        return until([&] { return detection->diagnostics().background == BackgroundState::Captured; });
    }
};

std::uint32_t cellAt(double x, double y)
{
    const auto layout = test::gridLayout(overheadProfile().bounds, kGrid.cellSize.value);
    return layout.cellAt(WorldPoint2D{Meters{x}, Meters{y}})->value();
}

TEST(ObstacleDetectionControllerTest, DisabledByDefaultProcessesNothingAndLeavesManualPlanningUnchanged)
{
    WorldModel world;
    world.setWorkspaceFrame(overheadProfile().bounds, overheadProfile().frameId);
    ASSERT_TRUE(world.addObstacle({{Meters{0.1}, Meters{0.1}}, {Meters{0.2}, Meters{0.1}}, {Meters{0.2}, Meters{0.2}}}));
    const auto before = PlanningMap::build(world.obstacles(), kGrid);
    ASSERT_TRUE(before.map);

    Fixture f{disabledSettings()};
    EXPECT_FALSE(f.detection->enabled());
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("manual obstacles only")));
    f.detection->requestBackgroundCapture();
    for (int i = 0; i < 5; ++i) f.feed();
    QApplication::processEvents();
    EXPECT_FALSE(f.detection->busy());
    EXPECT_EQ(f.detector->captures, 0);
    EXPECT_TRUE(f.detector->detected.empty());
    EXPECT_TRUE(f.observations.empty());
    EXPECT_EQ(f.detection->diagnostics().background, BackgroundState::None);

    // The planner's manual-only map is unaffected: same key, no Unknown cells.
    const auto after = PlanningMap::build(world.obstacles(), kGrid);
    ASSERT_TRUE(after.map);
    EXPECT_EQ(after.map->key(), before.map->key());
    EXPECT_EQ(after.map->occupancy().unknownCells(), 0U);
    EXPECT_EQ(after.map->blocked().values(), before.map->blocked().values());
}

TEST(ObstacleDetectionControllerTest, CapturesBackgroundThenPublishesBoundMetricEvidence)
{
    Fixture f;
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("empty-table")) ||
                f.detection->status().contains(QStringLiteral("waiting")));
    // No detection before an explicit empty-table capture.
    f.feed();
    QApplication::processEvents();
    EXPECT_TRUE(f.detector->detected.empty());

    ASSERT_TRUE(f.captureBackground());
    EXPECT_EQ(f.detector->captures, 1);
    EXPECT_EQ(f.detection->diagnostics().backgroundFrame, f.detector->captured.load());
    // The label map's workspace pixels became the detector's workspace mask.
    EXPECT_EQ(f.detector->maskWidth, kWidth);
    EXPECT_NEAR(static_cast<double>(f.detector->maskedPixels), 801.0 * 601.0, 801.0 + 601.0);

    // Synthetic foreground inside the cell around world (0.525, 0.325), i.e. raw
    // pixels 500..539 x 351..400: 900 of its 2000 pixels.
    f.detector->foreground = {{505, 360, 30}};
    const auto frame = f.feed();
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
    EXPECT_TRUE(f.detector->onWorker);
    const auto& observation = *f.observations.front();
    EXPECT_EQ(observation.sourceId, "camera-a");
    EXPECT_EQ(observation.inputGeneration, f.detection->inputGeneration());
    EXPECT_EQ(observation.calibrationRevision, calibrationRevisionOf(overheadProfile()));
    EXPECT_EQ(observation.frameId, overheadProfile().frameId);
    EXPECT_EQ(observation.layout, test::gridLayout(overheadProfile().bounds, kGrid.cellSize.value).key());
    EXPECT_EQ(observation.frameSequence, frame->sequence);
    EXPECT_EQ(observation.capturedAt, frame->capturedAt);
    ASSERT_EQ(observation.cells.size(), observation.layout.cellCount());
    EXPECT_EQ(observation.cells[cellAt(0.525, 0.325)], CellEvidenceKind::Hit);
    EXPECT_EQ(observation.cells[cellAt(0.875, 0.125)], CellEvidenceKind::Free);
    EXPECT_EQ(observation.counts.hit, 1U);
    EXPECT_EQ(observation.counts.ambiguous, 0U);
    ASSERT_TRUE(observation.matchedBatch);
    EXPECT_EQ(observation.matchedBatch->provenance.frameSequence, frame->sequence);
    EXPECT_EQ(f.detection->latest(), f.observations.front());
    ASSERT_TRUE(f.detection->latestForeground());
    EXPECT_EQ(f.detection->diagnostics().cellCount, observation.layout.cellCount());
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("hit")));
}

TEST(ObstacleDetectionControllerTest, MasksRobotsOfTheSameFrameAndRejectsMismatchedPairs)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    // A robot in the cell around (0.525, 0.325) and an obstacle in the one around (0.125, 0.125).
    f.detector->foreground = {{505, 360, 30}, {185, 560, 30}};
    f.feed(250ms, {{Meters{0.53}, Meters{0.32}}});
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
    const auto& cells = f.observations.front()->cells;
    EXPECT_EQ(cells[cellAt(0.525, 0.325)], CellEvidenceKind::Masked);
    EXPECT_EQ(cells[cellAt(0.125, 0.125)], CellEvidenceKind::Hit);
    EXPECT_GT(f.observations.front()->counts.masked, 0U);

    // A batch of another frame is never paired with this frame's pixels.
    f.clock += 250ms;
    const auto frame = frameAt(++f.sequence, f.clock);
    const auto older = frameAt(f.sequence - 1, f.clock - 250ms);
    f.detection->receiveMatched(QStringLiteral("camera-a"), frame, batchFor(*older));
    QApplication::processEvents();
    EXPECT_EQ(f.detection->diagnostics().mismatched, 1U);
    EXPECT_FALSE(f.detection->busy());
}

RobotState trackedRobot(RobotId id, double x, double y, Timestamp poseAt)
{
    TrackingMetadata tracking;
    tracking.thresholds = {250ms, 1s};
    MeasurementProvenance provenance;
    provenance.frameId = overheadProfile().frameId;
    tracking.provenance = provenance;
    return RobotState{id, Timestamp{}, Pose2D{Meters{x}, Meters{y}, Radians{0}}, poseAt, tracking};
}

// Raw pixel of a table point in the overhead fixture.
std::uint32_t columnOf(double x) { return static_cast<std::uint32_t>(std::lround((x + 0.125) / 0.00125)); }
std::uint32_t rowOf(double y) { return static_cast<std::uint32_t>(std::lround((0.7 - y) / 0.001)); }

TEST(ObstacleDetectionControllerTest, MasksAMovingMatchedRobotInEveryFrame)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    for (std::size_t step = 0; step < 4; ++step) {
        const double x = 0.325 + 0.1 * static_cast<double>(step), y = 0.325;
        // The robot's foreground: a 20 px (25 x 20 mm) block around its pose.
        f.detector->foreground = {{columnOf(x) - 10, rowOf(y) - 10, 20}};
        f.feed(250ms, {{Meters{x}, Meters{y}}});
        ASSERT_TRUE(until([&] { return f.observations.size() == step + 1; }));
        const auto& observation = *f.observations.back();
        EXPECT_EQ(observation.cells[cellAt(x, y)], CellEvidenceKind::Masked) << "step " << step;
        EXPECT_EQ(observation.counts.hit, 0U) << "the moving robot never becomes evidence";
        EXPECT_EQ(observation.counts.ambiguous, 0U);
        const auto& masks = f.detection->diagnostics().robotMasks;
        ASSERT_EQ(masks.size(), 1U);
        EXPECT_EQ(masks.front().reason, RobotMaskReason::MatchedFrame);
        EXPECT_TRUE(masks.front().approximate) << "homography-only calibration";
    }
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("measured in this frame")));
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("Robot mask approximate")));
}

TEST(ObstacleDetectionControllerTest, AMissedTagFallsBackToTheTrackedPoseUntilItIsTooOld)
{
    Fixture f;
    std::map<RobotId, RobotState> world;
    f.detection->setRobotStateSource([&world] { return world; });
    ASSERT_TRUE(f.captureBackground());
    const double x = 0.525, y = 0.325;
    f.detector->foreground = {{505, 360, 30}};
    const auto seen = f.feed(200ms, {{Meters{x}, Meters{y}}});
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
    world.emplace(RobotId{1}, trackedRobot(RobotId{1}, x, y, seen->capturedAt));

    // 200 ms later the tag is missed: the tracked pose masks it, grown by v_max * 200 ms.
    f.feed(200ms);
    ASSERT_TRUE(until([&] { return f.observations.size() == 2; }));
    EXPECT_EQ(f.observations.back()->cells[cellAt(x, y)], CellEvidenceKind::Masked);
    auto entry = f.detection->diagnostics().robotMasks.front();
    EXPECT_EQ(entry.reason, RobotMaskReason::RecentPose);
    EXPECT_EQ(entry.poseSkew, 200ms);
    EXPECT_NEAR(entry.motionGrowth.value, kDefaultRobotMaxSpeedMetersPerSecond * 0.2, 1e-9);
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("tag missed, recent pose (200 ms old, +30 mm)")));

    // 400 ms after the pose it exceeds the 250 ms skew: the robot is not hidden.
    f.feed(200ms);
    ASSERT_TRUE(until([&] { return f.observations.size() == 3; }));
    EXPECT_EQ(f.observations.back()->cells[cellAt(x, y)], CellEvidenceKind::Hit);
    entry = f.detection->diagnostics().robotMasks.front();
    EXPECT_EQ(entry.reason, RobotMaskReason::SkewExceeded);
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("pose too old for this frame (400 ms, stale), not masked")));
}

TEST(ObstacleDetectionControllerTest, SkipsAFrameWhoseMeasurementBelongsToAnotherFrame)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    const auto published = f.observations.size();
    f.clock += 250ms;
    const auto frame = frameAt(++f.sequence, f.clock);
    auto batch = std::const_pointer_cast<MetricObservationBatch>(batchFor(*frame, {{Meters{0.5}, Meters{0.3}}}));
    batch->measurements.front().frameSequence = frame->sequence - 1;
    f.detection->receiveMatched(QStringLiteral("camera-a"), frame, batch);
    ASSERT_TRUE(until([&] { return f.detection->diagnostics().mismatched == 1; }));
    EXPECT_EQ(f.observations.size(), published);
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("another frame")));
}

TEST(ObstacleDetectionControllerTest, PreservesTheV5PlacementReportOfTheMatchedBatch)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    f.clock += 250ms;
    const auto frame = frameAt(++f.sequence, f.clock);
    PlacementReport placement;
    placement.state = PlacementConsistency::Consistent;
    placement.frameSequence = frame->sequence;
    placement.message = "references consistent";
    placement.permitsMeasurements = true;
    const auto batch = batchFor(*frame, {}, placement);
    f.detection->receiveMatched(QStringLiteral("camera-a"), frame, batch);
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
    EXPECT_EQ(f.observations.front()->matchedBatch, batch);
    ASSERT_TRUE(f.observations.front()->matchedBatch->placement);
    EXPECT_EQ(f.observations.front()->matchedBatch->placement->message, "references consistent");
    EXPECT_EQ(f.detection->diagnostics().placement, "references consistent");
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("references consistent")));
}

TEST(ObstacleDetectionControllerTest, NewBackgroundCaptureWithdrawsThePreviousResultAndDropsOldBackgroundJobs)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    const auto firstBackground = f.detection->diagnostics().backgroundFrame;
    f.detector->foreground = {{505, 360, 30}};
    f.feed();
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
    ASSERT_TRUE(f.detection->latest());
    ASSERT_EQ(f.detection->diagnostics().counts.hit, 1U);

    // A job against the old background is still running when the operator recaptures.
    f.detector->gated = true;
    f.feed();
    ASSERT_TRUE(f.detector->waitEntered(2));
    const int clearsBefore = f.clears;
    f.detection->requestBackgroundCapture();
    EXPECT_FALSE(f.detection->latest());
    EXPECT_FALSE(f.detection->latestForeground());
    EXPECT_EQ(f.clears, clearsBefore + 1);
    EXPECT_FALSE(f.detection->diagnostics().frameSequence);
    EXPECT_EQ(f.detection->diagnostics().counts.hit, 0U);
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("capturing")));
    f.detector->gated = false;
    f.detector->release();
    ASSERT_TRUE(until([&] { return f.detection->diagnostics().discarded == 1; }));
    EXPECT_EQ(f.observations.size(), 1U);
    EXPECT_FALSE(f.detection->latest());

    // The next frame becomes the new reference; nothing old is shown beside it.
    f.feed();
    ASSERT_TRUE(until([&] { return f.detection->diagnostics().background == BackgroundState::Captured; }));
    EXPECT_NE(f.detection->diagnostics().backgroundFrame, firstBackground);
    EXPECT_FALSE(f.detection->latest());
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("waiting for the next frame")));
    f.feed();
    ASSERT_TRUE(until([&] { return f.observations.size() == 2; }));
    EXPECT_EQ(f.detection->latest(), f.observations.back());
}

TEST(ObstacleDetectionControllerTest, ThrottlesToThePeriodAndKeepsOnlyTheNewestPendingPair)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    f.detector->gated = true;
    f.feed(250ms);
    ASSERT_TRUE(f.detector->waitEntered(1));
    for (int i = 0; i < 4; ++i) f.feed(40ms); // Within the 200 ms period: skipped.
    EXPECT_EQ(f.detection->diagnostics().throttled, 4U);
    const auto first = f.sequence - 4;
    for (int i = 0; i < 3; ++i) f.feed(250ms); // Accepted while busy: newest replaces pending.
    EXPECT_EQ(f.detection->diagnostics().replaced, 2U);
    f.detector->release(2);
    ASSERT_TRUE(until([&] { return f.observations.size() == 2; }));
    EXPECT_EQ(f.observations[0]->frameSequence, first);
    EXPECT_EQ(f.observations[1]->frameSequence, f.sequence);
    EXPECT_EQ(f.detector->detected, (std::vector<std::uint64_t>{first, f.sequence}));
}

TEST(ObstacleDetectionControllerTest, DiscardsResultsOfObsoleteSourceSizeAndCalibrationGenerations)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    f.feed();
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));

    // A job in flight when the source changes is discarded, never published.
    f.detector->gated = true;
    f.feed();
    ASSERT_TRUE(f.detector->waitEntered(2));
    const auto generation = f.detection->inputGeneration();
    f.feed(250ms, {}, QStringLiteral("camera-b"));
    EXPECT_GT(f.detection->inputGeneration(), generation);
    EXPECT_EQ(f.clears, 1);
    EXPECT_FALSE(f.detection->latest());
    EXPECT_EQ(f.detection->diagnostics().background, BackgroundState::None);
    f.detector->gated = false;
    f.detector->release();
    ASSERT_TRUE(until([&] { return f.detection->diagnostics().discarded == 1; }));
    EXPECT_EQ(f.observations.size(), 1U);

    // A new image size, a new calibration or a stopped camera each start a new
    // generation that needs a new background.
    ASSERT_TRUE(f.captureBackground()); // Back on camera-a, whose calibration this is.
    auto generation2 = f.detection->inputGeneration();
    f.clock += 250ms;
    f.detection->receiveMatched(QStringLiteral("camera-a"), frameAt(++f.sequence, f.clock, kWidth / 2), {});
    EXPECT_EQ(f.detection->diagnostics().background, BackgroundState::None);
    EXPECT_GT(f.detection->inputGeneration(), generation2);
    ASSERT_TRUE(f.captureBackground());
    generation2 = f.detection->inputGeneration();
    auto moved = overheadProfile();
    moved.frameId = "moved-table";
    f.detection->setCalibration(moved);
    EXPECT_EQ(f.detection->diagnostics().background, BackgroundState::None);
    EXPECT_GT(f.detection->inputGeneration(), generation2);
    generation2 = f.detection->inputGeneration();
    f.detection->receiveMatched(QStringLiteral("camera-a"), {}, {});
    EXPECT_GT(f.detection->inputGeneration(), generation2);
}

TEST(ObstacleDetectionControllerTest, FailedLabelRebuildSkipsDetectorWorkAndLeavesCoverageEmpty)
{
    // Review of #333: on a changed CellLabelMapKey whose rebuild fails, the worker
    // must not fall back to the previous map for capture, detection or coverage.
    for (const bool otherSource : {false, true}) {
        Fixture f;
        ASSERT_TRUE(f.captureBackground());
        f.feed();
        ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
        ASSERT_GT(f.detection->diagnostics().cellCount, 0U);
        const int captures = f.detector->captures;
        const int resets = f.detector->resets;
        const auto detected = f.detector->detected.size();
        const std::uint32_t maskWidth = f.detector->maskWidth;

        // Input the calibration cannot label: half the calibrated width, or a
        // source the intrinsics do not belong to.
        const auto source = otherSource ? QStringLiteral("camera-b") : QStringLiteral("camera-a");
        const std::uint32_t width = otherSource ? kWidth : kWidth / 2;
        const auto next = [&] {
            f.clock += 250ms;
            auto frame = frameAt(++f.sequence, f.clock, width);
            f.detection->receiveMatched(source, frame, batchFor(*frame));
        };
        next();
        f.detection->requestBackgroundCapture();
        ASSERT_EQ(f.detection->diagnostics().background, BackgroundState::CapturePending);
        next();
        // The capture job has finished once the pending state is gone.
        ASSERT_TRUE(until([&] { return f.detection->diagnostics().background != BackgroundState::CapturePending; }))
            << (otherSource ? "other source" : "other size");
        EXPECT_TRUE(f.detection->status().contains(QStringLiteral("no pixel-to-cell map")))
            << f.detection->status().toStdString();

        EXPECT_EQ(f.detector->captures, captures);
        EXPECT_EQ(f.detector->resets, resets);
        EXPECT_EQ(f.detector->detected.size(), detected);
        EXPECT_EQ(f.detector->maskWidth, maskWidth);
        EXPECT_EQ(f.detection->diagnostics().imagePixels, 0U);
        EXPECT_EQ(f.detection->diagnostics().labeledPixels, 0U);
        EXPECT_EQ(f.detection->diagnostics().cellCount, 0U);
        EXPECT_EQ(f.detection->diagnostics().background, BackgroundState::None);
        EXPECT_FALSE(f.detection->latest());
        EXPECT_EQ(f.observations.size(), 1U);
    }
}

// Matched frames carry the access source ID (a V4L2 device path); the workspace
// calibration is bound to the camera's persistent identity. The pixel-to-cell map
// must check that identity, while observations stay scoped by the access source.
TEST(ObstacleDetectionControllerTest, PixelToCellMapUsesPersistentCalibrationIdentity)
{
    Fixture f;
    auto profile = overheadProfile();
    profile.intrinsics.sourceId = "v4l2-usb-v1:test-persistent";
    f.detection->setCalibration(profile);
    f.feed();
    f.detection->requestBackgroundCapture();
    f.feed();
    ASSERT_TRUE(until([&] { return f.detection->diagnostics().background != BackgroundState::CapturePending; }));
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("no pixel-to-cell map")))
        << f.detection->status().toStdString();
    EXPECT_EQ(f.detector->captures, 0);

    f.detection->setCalibrationIdentity(QStringLiteral("v4l2-usb-v1:test-persistent"));
    ASSERT_TRUE(f.captureBackground()) << f.detection->status().toStdString();
    f.detector->foreground = {{505, 360, 30}};
    f.feed();
    ASSERT_TRUE(until([&] { return f.observations.size() == 1; }));
    EXPECT_EQ(f.observations.front()->sourceId, "camera-a");
    EXPECT_EQ(f.observations.front()->cells[cellAt(0.525, 0.325)], CellEvidenceKind::Hit);
}

TEST(ObstacleDetectionControllerTest, ReportsMissingCalibrationAndBatchSupport)
{
    Fixture f;
    f.detection->setCalibration(std::nullopt);
    f.detection->requestBackgroundCapture();
    f.feed();
    QApplication::processEvents();
    EXPECT_EQ(f.detector->captures, 0);
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("workspace calibration")));

    auto scripted = std::make_unique<ScriptedDetector>();
    auto* detector = scripted.get();
    ObstacleDetectionController legacy{std::move(scripted), std::make_shared<const test::LegacyUndistorter>(),
                                       enabledSettings()};
    legacy.setCalibration(overheadProfile());
    // Before a frame binds the source a capture request is ignored.
    legacy.requestBackgroundCapture();
    EXPECT_EQ(legacy.diagnostics().background, BackgroundState::None);
    legacy.receiveMatched(QStringLiteral("camera-a"), frameAt(1, 1s), {});
    legacy.requestBackgroundCapture();
    legacy.receiveMatched(QStringLiteral("camera-a"), frameAt(2, 2s), {});
    ASSERT_TRUE(until([&] { return legacy.status().contains(QStringLiteral("pixel-to-cell")); }));
    EXPECT_EQ(detector->captures, 0);
    EXPECT_EQ(legacy.diagnostics().background, BackgroundState::None);
    // A new request retries the map once instead of waiting forever.
    legacy.requestBackgroundCapture();
    EXPECT_EQ(legacy.diagnostics().background, BackgroundState::CapturePending);
    legacy.receiveMatched(QStringLiteral("camera-a"), frameAt(3, 3s), {});
    ASSERT_TRUE(until([&] {
        return legacy.diagnostics().background == BackgroundState::None
            && legacy.status().contains(QStringLiteral("pixel-to-cell"));
    }));
    EXPECT_EQ(detector->captures, 0);
    legacy.shutdown();
    ASSERT_TRUE(until([&] { return legacy.isStopped(); }));

    auto noPeriod = enabledSettings();
    noPeriod.period = 0ms;
    EXPECT_THROW((ObstacleDetectionController{std::make_unique<ScriptedDetector>(),
                                              std::make_shared<const test::PinholePointUndistorter>(), noPeriod}),
                 std::invalid_argument);
}

TEST(ObstacleDetectionControllerTest, ShutdownWithAJobInFlightStopsTheWorker)
{
    Fixture f;
    ASSERT_TRUE(f.captureBackground());
    f.detector->gated = true;
    f.feed();
    ASSERT_TRUE(f.detector->waitEntered(1));
    f.detection->shutdown();
    EXPECT_TRUE(f.detection->status().contains(QStringLiteral("stopped")));
    f.detector->gated = false;
    f.detector->release();
    ASSERT_TRUE(until([&] { return f.detection->isStopped(); }));
    QApplication::processEvents();
    EXPECT_TRUE(f.observations.empty());
}

TEST(ObstacleDetectionControllerTest, PanelDrivesTheControllerAndShowsDiagnostics)
{
    Fixture f{disabledSettings()};
    ObstacleDetectionPanel panel{*f.detection};
    auto* enabled = panel.findChild<QCheckBox*>(QStringLiteral("obstacleDetectionEnabled"));
    auto* capture = panel.findChild<QPushButton*>(QStringLiteral("obstacleDetectionCapture"));
    auto* clear = panel.findChild<QPushButton*>(QStringLiteral("obstacleDetectionClear"));
    auto* status = panel.findChild<QLabel*>(QStringLiteral("obstacleDetectionStatus"));
    auto* evidence = panel.findChild<QLabel*>(QStringLiteral("obstacleDetectionEvidence"));
    ASSERT_TRUE(enabled && capture && clear && status && evidence);
    EXPECT_FALSE(enabled->isChecked());
    EXPECT_FALSE(capture->isEnabled());
    EXPECT_TRUE(status->text().contains(QStringLiteral("manual obstacles only")));

    enabled->setChecked(true);
    EXPECT_TRUE(f.detection->enabled());
    ASSERT_TRUE(capture->isEnabled());
    f.feed();
    capture->click();
    EXPECT_FALSE(capture->isEnabled());
    f.feed();
    ASSERT_TRUE(until([&] { return f.detection->diagnostics().background == BackgroundState::Captured; }));
    EXPECT_TRUE(clear->isEnabled());
    f.detector->foreground = {{505, 360, 30}};
    f.feed();
    ASSERT_TRUE(until([&] { return !f.observations.empty(); }));
    EXPECT_TRUE(status->text().contains(QStringLiteral("hit")));
    EXPECT_FALSE(evidence->pixmap().isNull());
    EXPECT_EQ(ObstacleDetectionPanel::evidenceColor(CellEvidenceKind::Hit), QColor(230, 60, 40));

    clear->click();
    EXPECT_EQ(f.detection->diagnostics().background, BackgroundState::None);
    EXPECT_TRUE(evidence->pixmap().isNull());
}

// VisionController publishes the exact frame and final batch, also without debug previews.
class EmptyMarkerDetector final : public IMarkerDetector {
public:
    MarkerDetections detect(const Frame&) override { return {}; }
};
class ValidConverter final : public IMetricObservationConverter {
public:
    MetricObservationBatch convert(const MarkerDetections&, const std::string&, const RobotMarkerMap&,
                                   const std::optional<WorkspaceCalibrationProfile>&) override
    {
        return MetricObservationBatch{MetricObservationStatus::Valid, {}, {}};
    }
};

TEST(ObstacleDetectionControllerTest, VisionControllerPublishesMatchedPairsIndependentOfDebugPreviews)
{
    Logger logger;
    VisionController vision{std::make_unique<EmptyMarkerDetector>(), logger.channel("vision")};
    vision.setMetricConverter(std::make_unique<ValidConverter>());
    vision.setDebugEnabled(false);
    std::vector<std::pair<FramePtr, MetricObservationBatchPtr>> pairs;
    int clears = 0;
    QObject::connect(&vision, &VisionController::matchedFrameAvailable, &vision,
                     [&](const QString&, FramePtr frame, MetricObservationBatchPtr batch) {
                         if (frame) pairs.emplace_back(std::move(frame), std::move(batch));
                         else ++clears;
                     });
    vision.setInput(QStringLiteral("camera-a"), true);
    const auto frame = frameAt(7, 1s, 4);
    vision.receiveFrame(frame);
    ASSERT_TRUE(until([&] { return pairs.size() == 1; }));
    EXPECT_EQ(pairs.front().first, frame);
    ASSERT_TRUE(pairs.front().second);
    EXPECT_EQ(pairs.front().second->provenance.frameSequence, 7U);
    EXPECT_EQ(pairs.front().second->provenance.observedAt, frame->capturedAt);
    const int before = clears;
    vision.setInput(QStringLiteral("camera-b"), true);
    EXPECT_EQ(clears, before + 1);
    vision.shutdown();
    ASSERT_TRUE(until([&] { return vision.isStopped(); }));
}

} // namespace
} // namespace micro_robot
