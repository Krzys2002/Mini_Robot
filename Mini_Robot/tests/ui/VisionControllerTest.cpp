#include "app/VisionController.hpp"
#include "app/DesktopController.hpp"
#include "ui/MainWindow.hpp"
#include "ManualBackends.hpp"
#include "../calibration/HomographyFixtures.hpp"
#include "../calibration/IntrinsicFixtures.hpp"

#include <QApplication>
#include <QElapsedTimer>
#include <QLabel>
#include <QTimer>
#include <gtest/gtest.h>
#include <atomic>
#include <future>
#include <functional>

namespace {
using namespace micro_robot;
using namespace micro_robot::test;
bool visionUntil(const std::function<bool()>& done)
{
    QElapsedTimer timer;
    timer.start();
    while (!done() && timer.elapsed() < 5000) {
        QApplication::processEvents();
        QThread::yieldCurrentThread();
    }
    return done();
}
FramePtr visionFrame(std::uint64_t sequence, std::uint32_t width = 2)
{
    auto f = std::make_shared<Frame>();
    f->sequence = sequence;
    f->capturedAt = Timestamp{} + std::chrono::milliseconds{sequence};
    f->width = width;
    f->height = 2;
    f->strideBytes = width;
    f->pixelFormat = PixelFormat::Gray8;
    f->pixels = std::make_shared<const std::vector<std::byte>>(width * 2);
    return f;
}
class GatedMarkerDetector final : public IMarkerDetector {
public:
    MarkerDetections detect(const Frame& frame) override
    {
        onWorker = QThread::currentThread() != QApplication::instance()->thread();
        ++calls;
        if (gate.valid()) gate.wait();
        if (fail && frame.sequence == 1) throw std::runtime_error("test detector failure");
        MarkerDetections result;
        result.markers.push_back({MarkerFamily::AprilTag36h11, static_cast<int>(frame.sequence), {}, {}});
        return result;
    }
    std::shared_future<void> gate;
    std::atomic<int> calls{};
    std::atomic<bool> onWorker{};
    bool fail{};
};
struct VisionFixture {
    Logger logger;
    std::promise<void> release;
    GatedMarkerDetector* detector{};
    std::unique_ptr<VisionController> vision;
    std::vector<MarkerDetectionsPtr> results;
    std::vector<VisionDebugFramePtr> previews;
    std::vector<QString> sources;
    int clears{};
    VisionFixture()
    {
        auto d = std::make_unique<GatedMarkerDetector>();
        detector = d.get();
        detector->gate = release.get_future().share();
        vision = std::make_unique<VisionController>(std::move(d), logger.channel("vision"));
        QObject::connect(vision.get(), &VisionController::observationsAvailable, vision.get(),
            [this](const QString& source, MarkerDetectionsPtr result) {
                if (result) { results.push_back(result); sources.push_back(source); }
                else ++clears;
            });
        QObject::connect(vision.get(), &VisionController::previewAvailable, vision.get(),
            [this](const QString&, VisionDebugFramePtr preview) { if (preview) previews.push_back(preview); });
        vision->setInput("camera-a", true);
    }
    void unblock() { if (!released) { released = true; release.set_value(); } }
    ~VisionFixture()
    {
        unblock();
        vision->shutdown();
        (void)visionUntil([&] { return vision->isStopped(); });
    }
    bool released{};
};
TEST(VisionControllerTest, SlowPreviewCorrectionDoesNotBlockMeasurementsOrQueueEveryFrame)
{
    class GatedCorrection final : public ICalibrationUndistorter {
    public:
        explicit GatedCorrection(std::shared_future<void> ready) : ready_(std::move(ready)) {}
        UndistortedPreviewOutcome undistort(const Frame& frame, const IntrinsicCalibration&) override
        {
            ++calls;
            ready_.wait();
            return {std::make_shared<Frame>(frame), {}};
        }
        std::atomic<int> calls{};
    private:
        std::shared_future<void> ready_;
    };

    VisionFixture f;
    std::promise<void> release;
    auto correction = std::make_unique<GatedCorrection>(release.get_future().share());
    auto* const observed = correction.get();
    f.vision->setPreviewUndistorter(std::move(correction));
    const auto optics = validIntrinsicCalibration();
    f.vision->setPreviewCalibration(optics);
    f.vision->setUndistortedPreviewEnabled(true);
    int matched = 0;
    QObject::connect(f.vision.get(), &VisionController::matchedFrameAvailable, f.vision.get(),
                     [&](const QString&, const FramePtr& frame, const MetricObservationBatchPtr&) {
        if (frame) ++matched;
    });
    const auto frame = [&](std::uint64_t sequence) {
        auto resized = std::make_shared<Frame>(*visionFrame(sequence, optics.width));
        resized->height = optics.height;
        resized->pixels = std::make_shared<const std::vector<std::byte>>(optics.width * optics.height);
        return resized;
    };

    f.unblock();
    f.vision->receiveFrame(frame(1));
    EXPECT_TRUE(visionUntil([&] { return observed->calls == 1 && matched == 1; }));
    f.vision->receiveFrame(frame(2));
    EXPECT_TRUE(visionUntil([&] { return matched == 2; }));
    f.vision->receiveFrame(frame(3));
    EXPECT_TRUE(visionUntil([&] { return matched == 3; }));
    EXPECT_TRUE(f.previews.empty());
    release.set_value();
    ASSERT_TRUE(visionUntil([&] { return !f.vision->busy(); }));
    ASSERT_EQ(f.previews.size(), 2U);
    EXPECT_EQ(f.previews.front()->frame->sequence, 1U);
    EXPECT_EQ(f.previews.back()->frame->sequence, 3U);
}

TEST(VisionControllerTest, KeepsOnlyNewestPendingFrameAndGuiProcessesEventsDuringDetection)
{
    VisionFixture f;
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return f.detector->calls == 1; }));
    int beats = 0;
    QTimer heartbeat;
    QObject::connect(&heartbeat, &QTimer::timeout, [&] { ++beats; });
    heartbeat.start(0);
    std::weak_ptr<const Frame> skipped;
    for (std::uint64_t i = 2; i <= 100; ++i) {
        auto frame = visionFrame(i);
        if (i == 2) skipped = frame;
        f.vision->receiveFrame(frame);
    }
    EXPECT_TRUE(skipped.expired());
    EXPECT_TRUE(visionUntil([&] { return beats >= 3; }));
    EXPECT_TRUE(f.detector->onWorker);
    EXPECT_EQ(f.detector->calls, 1);
    f.unblock();
    ASSERT_TRUE(visionUntil([&] { return f.results.size() == 2; }));
    EXPECT_EQ(f.detector->calls, 2);
    const auto report=f.vision->localizationReport(MonotonicClock::now());
    EXPECT_EQ(report.inputFrames,100U); EXPECT_EQ(report.pendingReplaced,98U);
    EXPECT_EQ(report.detection.samples,2U); EXPECT_EQ(report.queue.samples,2U);
    EXPECT_EQ(report.instrumentation.samples,2U);
    EXPECT_FALSE(report.exposureToOutput.p50Milliseconds);
    EXPECT_EQ(f.results[0]->frameSequence, 1U);
    EXPECT_EQ(f.results[1]->frameSequence, 100U);
    EXPECT_EQ(f.results[1]->capturedAt, visionFrame(100)->capturedAt);
    EXPECT_EQ(f.results[1]->width, 2U);
    EXPECT_GE(f.results[1]->processingTime, Duration::zero());
    ASSERT_EQ(f.previews.size(), 2U);
    EXPECT_EQ(f.previews[0]->frame->sequence, 1U);
    EXPECT_EQ(f.previews[1]->frame->sequence, 100U);
    EXPECT_EQ(f.previews[1]->frame->capturedAt, f.previews[1]->detections->capturedAt);
    EXPECT_EQ(f.previews[1]->detections.get(), f.results[1].get());
    EXPECT_FALSE(f.previews[0]->outputFramesPerSecond);
    EXPECT_TRUE(f.previews[1]->outputFramesPerSecond);
}
TEST(VisionControllerTest, SourceChangeDiscardsInFlightAndPendingOldFrames)
{
    VisionFixture f;
    f.vision->receiveFrame(visionFrame(5));
    ASSERT_TRUE(visionUntil([&] { return f.detector->calls == 1; }));
    f.vision->receiveFrame(visionFrame(6));
    f.vision->setInput("camera-b", true);
    f.vision->receiveFrame(visionFrame(1));
    f.unblock();
    ASSERT_TRUE(visionUntil([&] { return f.results.size() == 1; }));
    EXPECT_EQ(f.sources[0], "camera-b");
    ASSERT_EQ(f.previews.size(), 1U);
    EXPECT_EQ(f.previews[0]->frame->sequence, 1U);
    EXPECT_FALSE(f.previews[0]->outputFramesPerSecond);
    EXPECT_EQ(f.results[0]->frameSequence, 1U);
    EXPECT_EQ(f.detector->calls, 2);
}
TEST(VisionControllerTest, ResolutionChangeInvalidatesAndOldOrDuplicateFramesAreIgnored)
{
    VisionFixture f;
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return f.detector->calls == 1; }));
    f.vision->receiveFrame(visionFrame(2, 4));
    f.vision->receiveFrame(visionFrame(2, 4));
    f.vision->receiveFrame(visionFrame(1, 4));
    f.unblock();
    ASSERT_TRUE(visionUntil([&] { return f.results.size() == 1; }));
    EXPECT_EQ(f.results[0]->width, 4U);
    EXPECT_EQ(f.results[0]->frameSequence, 2U);
    EXPECT_EQ(f.detector->calls, 2);
}
TEST(VisionControllerTest, ShutdownIsPromptWhileDetectorRunsAndPublishesNoStaleResults)
{
    VisionFixture f;
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return f.detector->calls == 1; }));
    f.vision->receiveFrame(visionFrame(2));
    f.vision->shutdown();
    EXPECT_FALSE(f.vision->isStopped());
    f.vision->receiveFrame(visionFrame(3));
    f.unblock();
    ASSERT_TRUE(visionUntil([&] { return f.vision->isStopped(); }));
    QApplication::processEvents();
    EXPECT_TRUE(f.results.empty());
    EXPECT_EQ(f.detector->calls, 1);
}
TEST(VisionControllerTest, DetectorFailureIsReportedAndNextFrameRecovers)
{
    VisionFixture f;
    f.detector->fail = true;
    f.unblock();
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return f.results.size() == 1; }));
    EXPECT_FALSE(f.results[0]->error.empty());
    EXPECT_TRUE(f.results[0]->markers.empty());
    f.vision->receiveFrame(visionFrame(2));
    ASSERT_TRUE(visionUntil([&] { return f.results.size() == 2; }));
    EXPECT_TRUE(f.results[1]->error.empty());
    EXPECT_EQ(f.results[1]->markers.size(), 1U);
}
TEST(VisionControllerTest, StopClearsPendingWorkAndRestartAcceptsANewSourceSequence)
{
    VisionFixture f;
    f.vision->receiveFrame(visionFrame(10));
    ASSERT_TRUE(visionUntil([&] { return f.detector->calls == 1; }));
    f.vision->receiveFrame(visionFrame(11));
    f.vision->setInput("camera-a", false);
    f.vision->receiveFrame(visionFrame(12));
    f.unblock();
    ASSERT_TRUE(visionUntil([&] { return !f.vision->busy(); }));
    EXPECT_TRUE(f.results.empty());
    EXPECT_EQ(f.detector->calls, 1);
    f.vision->setInput("camera-a", true);
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return f.results.size() == 1; }));
    EXPECT_EQ(f.results[0]->frameSequence, 1U);
}
TEST(VisionControllerTest, DescriptionObserverCanInvalidateResultsBeforePublication)
{
    VisionFixture f;
    f.unblock();
    QObject::connect(f.vision.get(), &VisionController::descriptionChanged, f.vision.get(),
        [&](const QString& description) {
            EXPECT_EQ(QThread::currentThread(), QApplication::instance()->thread());
            if (description.contains("tags")) f.vision->setInput("camera-a", false);
        });
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return !f.vision->busy(); }));
    EXPECT_TRUE(f.results.empty());
    EXPECT_TRUE(f.vision->description().contains("inactive"));
}
TEST(VisionControllerTest, ObservationObserverCanInvalidateBeforePreviewPublication)
{
    VisionFixture f;
    f.unblock();
    QObject::connect(f.vision.get(), &VisionController::observationsAvailable, f.vision.get(),
        [&](const QString&, MarkerDetectionsPtr detections) { if (detections) f.vision->setInput("camera-a", false); });
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return !f.vision->busy(); }));
    EXPECT_TRUE(f.previews.empty());
}
TEST(VisionControllerTest, DesktopCameraEventsFeedServiceAndStatusWithoutWorldPoseChanges)
{
    VisionFixture f;
    f.unblock();
    ManualTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, f.logger.channel("controller")};
    QObject::connect(&desktop, &DesktopController::cameraInputChanged, f.vision.get(), &VisionController::setInput);
    QObject::connect(&desktop, &DesktopController::frameAvailable, f.vision.get(), &VisionController::receiveFrame);
    MainWindow window{desktop};
    window.bindVision(*f.vision);
    desktop.initialize(MonotonicClock::now());
    auto camera = std::make_unique<ManualCamera>();
    auto* input = camera.get();
    desktop.setCameraSource(std::move(camera));
    input->publishState(CameraState::Streaming, MonotonicClock::now());
    auto frame = std::make_shared<Frame>(*visionFrame(1));
    frame->capturedAt = MonotonicClock::now();
    input->publishFrame(frame);
    ASSERT_TRUE(visionUntil([&] { return !f.results.empty(); }));
    EXPECT_EQ(f.sources.back(), "manual-camera");
    EXPECT_TRUE(window.findChild<QLabel*>("visionStatus")->text().contains("1 tags"));
    EXPECT_EQ(transport.commands.size(), 0U);
    ASSERT_TRUE(world.robot(RobotId{1}));
    EXPECT_FALSE(world.robot(RobotId{1})->pose);
    input->publishState(CameraState::Stopped, MonotonicClock::now());
    EXPECT_GT(f.clears, 1);
    desktop.shutdown();
}
} // namespace

namespace {
class TestMetricConverter final : public micro_robot::IMetricObservationConverter {
public:
    micro_robot::MetricObservationBatch convert(const micro_robot::MarkerDetections&, const std::string&,
        const micro_robot::RobotMarkerMap&, const std::optional<micro_robot::WorkspaceCalibrationProfile>&) override
    {
        return {micro_robot::MetricObservationStatus::Valid, {}, {}};
    }
};
TEST(VisionControllerMetricTest, CalibrationChangeDiscardsInFlightMeasurement)
{
    VisionFixture f;
    f.vision->setMetricConverter(std::make_unique<TestMetricConverter>());
    int batches = 0;
    QObject::connect(f.vision.get(), &VisionController::metricObservationsAvailable, f.vision.get(),
        [&](const QString&, MetricObservationBatchPtr result) { if (result) ++batches; });
    f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&] { return f.detector->calls == 1; }));
    f.vision->setWorkspaceCalibration({});
    f.unblock();
    ASSERT_TRUE(visionUntil([&] { return !f.vision->busy(); }));
    EXPECT_EQ(batches, 0);
    f.vision->receiveFrame(visionFrame(2));
    ASSERT_TRUE(visionUntil([&] { return batches == 1; }));
}
}

#include "app/VisionTracking.hpp"
namespace {
using namespace std::chrono_literals;
class TrackingConverter final : public IMetricObservationConverter {
public:
    MetricObservationBatch convert(const MarkerDetections& input, const std::string&, const RobotMarkerMap&,
        const std::optional<WorkspaceCalibrationProfile>&) override
    {
        MetricObservationBatch batch{MetricObservationStatus::Valid, {}, {}};
        if (input.frameSequence != 3)
            for (auto id : {RobotId{1}, RobotId{2}})
                batch.measurements.push_back({id, {Meters{.2},Meters{.3},Radians{.4}},
                    input.capturedAt,input.frameSequence,20,{}});
        return batch;
    }
};
FramePtr trackingFrame(std::uint64_t sequence, Timestamp captured)
{
    auto frame=std::make_shared<Frame>(*visionFrame(sequence)); frame->capturedAt=captured; return frame;
}
TEST(VisionTrackingIntegrationTest, DelayedCaptureMultipleRobotsEmptyFramesAndShutdown)
{
    VisionFixture f;
    WorldModel world; RobotTracker tracker{world,{200ms,1s}};
    Timestamp now=Timestamp{}+10s;
    int delivered=0;
    QObject trackingContext;
    connectVisionTracking(*f.vision,tracker,trackingContext,[&]{++delivered;},[&]{return now;});
    f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    f.vision->receiveFrame(trackingFrame(1,Timestamp{}+11s));
    ASSERT_TRUE(visionUntil([&]{return f.detector->calls==1;}));
    now=Timestamp{}+11400ms; f.unblock();
    ASSERT_TRUE(visionUntil([&]{return world.robot(RobotId{1}).has_value();}));
    for (auto id:{RobotId{1},RobotId{2}}) {
        EXPECT_EQ(world.tracking(id,now).status,TrackingStatus::Stale);
        EXPECT_EQ(world.tracking(id,now).age,400ms);
    }
    int previous=delivered;
    now=Timestamp{}+11600ms;
    f.vision->receiveFrame(trackingFrame(3,now));
    ASSERT_TRUE(visionUntil([&]{return delivered>previous;}));
    EXPECT_EQ(world.tracking(RobotId{1},now).age,600ms);
    EXPECT_EQ(world.tracking(RobotId{2},Timestamp{}+12s).status,TrackingStatus::Lost);
    f.vision->shutdown();
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Unknown);
}
TEST(VisionTrackingIntegrationTest, CalibrationReplacementAndCameraRestartFenceObsoleteResults)
{
    VisionFixture f;
    WorldModel world; RobotTracker tracker{world,{200ms,1s}};
    Timestamp now=Timestamp{}+10s;
    int delivered=0;
    QObject trackingContext;
    connectVisionTracking(*f.vision,tracker,trackingContext,[&]{++delivered;},[&]{return now;});
    f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    ASSERT_EQ(tracker.observe(RobotId{1},{Meters{.2},Meters{.3},Radians{0}},now+1s,now+1s),TrackerUpdate::Applied);
    f.vision->receiveFrame(trackingFrame(50,now+1100ms));
    ASSERT_TRUE(visionUntil([&]{return f.detector->calls==1;}));
    auto replacement=micro_robot::test::homographyInput().profile;
    replacement.bounds=WorkspaceBounds{Meters{1},Meters{0.6},WorldPoint2D{Meters{-0.4},Meters{-0.2}}};
    replacement.frameId="signed-origin-replacement";
    now+=1200ms; f.vision->setWorkspaceCalibration(replacement);
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Unknown);
    EXPECT_FALSE(world.robot(RobotId{1})->pose);
    EXPECT_FALSE(world.robot(RobotId{1})->tracking);
    const auto invalidations=delivered;
    f.unblock(); ASSERT_TRUE(visionUntil([&]{return !f.vision->busy();}));
    EXPECT_EQ(delivered,invalidations);
    now+=100ms;
    f.vision->receiveFrame(trackingFrame(51,now));
    ASSERT_TRUE(visionUntil([&]{return delivered>invalidations;}));
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Fresh);
    f.vision->setInput("camera-a",false);
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Unknown);
    f.vision->setInput("camera-b",true); now+=100ms;
    auto before=delivered;
    f.vision->receiveFrame(trackingFrame(1,now));
    ASSERT_TRUE(visionUntil([&]{return delivered>before;}));
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Fresh);
    EXPECT_EQ(world.robot(RobotId{1})->poseUpdatedAt,now);
    f.vision->shutdown();
    EXPECT_EQ(world.tracking(RobotId{2},now).status,TrackingStatus::Unknown);
}
}

TEST(VisionTrackingIntegrationTest, ExpiredDelayedDetectionCannotCreateTrack)
{
    VisionFixture f;
    WorldModel world; RobotTracker tracker{world,{200ms,1s}};
    Timestamp now=Timestamp{}+10s;
    int delivered=0;
    QObject trackingContext;
    connectVisionTracking(*f.vision,tracker,trackingContext,[&]{++delivered;},[&]{return now;});
    f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    auto before=delivered;
    f.vision->receiveFrame(trackingFrame(1,now+1s));
    ASSERT_TRUE(visionUntil([&]{return f.detector->calls==1;}));
    now+=2s; f.unblock();
    ASSERT_TRUE(visionUntil([&]{return delivered>before;}));
    EXPECT_FALSE(world.robot(RobotId{1})); EXPECT_FALSE(world.robot(RobotId{2}));
}
TEST(VisionTrackingIntegrationTest, ShutdownInvalidatesImmediatelyWhileDetectionIsBlocked)
{
    VisionFixture f;
    WorldModel world; RobotTracker tracker{world,{200ms,1s}};
    Timestamp now=Timestamp{}+10s;
    QObject trackingContext;
    connectVisionTracking(*f.vision,tracker,trackingContext,[]{},[&]{return now;});
    f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    now+=1s;
    ASSERT_EQ(tracker.observe(RobotId{1},{Meters{.2},Meters{.3},Radians{0}},now,now),TrackerUpdate::Applied);
    f.vision->receiveFrame(trackingFrame(1,now));
    ASSERT_TRUE(visionUntil([&]{return f.detector->calls==1;}));
    f.vision->shutdown();
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Unknown);
    f.unblock(); ASSERT_TRUE(visionUntil([&]{return !f.vision->busy();}));
    EXPECT_EQ(world.tracking(RobotId{1},now).status,TrackingStatus::Unknown);
    EXPECT_FALSE(world.robot(RobotId{2}));
}

TEST(VisionTimingTest, ReceiptMetadataQualityAndFeatureCostsSurviveWorkerLifecycle) {
    VisionFixture f; f.unblock(); f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    f.vision->setWorkspaceCalibration(micro_robot::test::homographyInput().profile);
    f.vision->setDebugEnabled(false); f.vision->setFrameLoggingEnabled(false);
    MetricObservationBatchPtr batch;
    QObject::connect(f.vision.get(),&VisionController::metricObservationsAvailable,f.vision.get(),
        [&](const QString&,MetricObservationBatchPtr b){if(b) batch=std::move(b);});
    WorldModel world;
    RobotTracker tracker{world, {200ms, 1s}};
    QObject context;
    MetricObservationBatchPtr applied;
    connectVisionTracking(*f.vision, tracker, context, [] {}, [] { return MonotonicClock::now(); },
        [&](const MetricObservationBatchPtr& value) { applied = value; });
    auto t=MonotonicClock::now(); auto frame=std::make_shared<Frame>(*trackingFrame(1,t));
    frame->timing={t,{},ObservationTimeSource::Receipt,{},{},false};
    f.vision->receiveFrame(frame); ASSERT_TRUE(visionUntil([&]{return bool(batch);}));
    EXPECT_EQ(batch->provenance.timing.receivedAt,t); EXPECT_FALSE(batch->provenance.timing.exposureAt);
    EXPECT_EQ(batch->provenance.sourceId,"camera-a"); EXPECT_TRUE(batch->provenance.profileIdentity);
    ASSERT_EQ(batch->measurements.size(),2U);
    EXPECT_EQ(batch->measurements[0].provenance.observedAt,t);
    EXPECT_EQ(batch->measurements[0].capturedAt,t); EXPECT_EQ(batch->measurements[0].provenance.frameSequence,1U);
    auto report=f.vision->localizationReport(MonotonicClock::now());
    EXPECT_EQ(report.detection.samples,1U); EXPECT_EQ(report.conversion.samples,1U);
    EXPECT_EQ(report.debugPreparation.samples,0U); EXPECT_EQ(report.logging.samples,0U); EXPECT_TRUE(f.previews.empty());
    LocalizationQualityGates gates; gates.minimumEdgePixels=21; f.vision->setQualityGates(gates);
    applied.reset(); f.vision->receiveFrame(trackingFrame(2,MonotonicClock::now()));
    ASSERT_TRUE(visionUntil([&]{return bool(applied);}));
    EXPECT_TRUE(applied->measurements.empty());
    const auto gated = f.vision->localizationReport(MonotonicClock::now());
    ASSERT_FALSE(gated.robots.empty());
    EXPECT_EQ(gated.robots[0].lastRejection, measurementRejectionName(MeasurementRejection::TooSmall));
    EXPECT_EQ(batch->missingRobots, (std::vector<RobotId>{RobotId{2}}));
    EXPECT_EQ(f.vision->localizationReport(MonotonicClock::now()).inputFrames,2U);
    f.vision->setInput("camera-b",true);
    EXPECT_EQ(f.vision->localizationReport(MonotonicClock::now()).detection.samples,0U);
}
TEST(VisionTimingTest, TrackingPublicationCountsOnlyAppliedRobotMeasurements) {
    VisionFixture f; f.unblock(); f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    WorldModel world; RobotTracker tracker{world,{200ms,1s}}; QObject context;
    connectVisionTracking(*f.vision,tracker,context,[]{});
    f.vision->receiveFrame(trackingFrame(1,MonotonicClock::now()));
    ASSERT_TRUE(visionUntil([&]{return world.robot(RobotId{1}).has_value();}));
    const auto r=f.vision->localizationReport(MonotonicClock::now());
    ASSERT_FALSE(r.robots.empty()); EXPECT_EQ(r.robots[0].accepted,1U);
    EXPECT_TRUE(r.receiptToOutput.samples==0); EXPECT_TRUE(r.observationAge.p50Milliseconds);
    EXPECT_FALSE(r.exposureToOutput.p50Milliseconds);
    ASSERT_TRUE(world.robot(RobotId{1})->tracking->provenance);
    EXPECT_EQ(world.robot(RobotId{1})->tracking->provenance->sourceId,"camera-a");
    const auto generation = f.vision->inputGeneration();
    LocalizationQualityGates gates;
    gates.minimumEdgePixels = 21;
    f.vision->setQualityGates(gates);
    EXPECT_EQ(f.vision->inputGeneration(), generation);
    EXPECT_TRUE(world.robot(RobotId{1})->pose);
    EXPECT_EQ(f.vision->localizationReport(MonotonicClock::now()).robots[0].accepted, 1U);
    const auto snapshot=world.snapshot();
    f.vision->setInput("camera-b",true); EXPECT_FALSE(world.robot(RobotId{1})->pose);
    EXPECT_TRUE(snapshot.robots.at(RobotId{1}).tracking->provenance); // detached evidence
}

TEST(VisionTimingTest, ToggleDuringBlockedWorkCannotRestoreDisabledOverlayOrPolluteNewStatistics) {
    VisionFixture f; f.vision->receiveFrame(visionFrame(1));
    ASSERT_TRUE(visionUntil([&]{return f.detector->calls==1;}));
    f.vision->setDebugEnabled(false); f.vision->setFrameLoggingEnabled(false); f.unblock();
    ASSERT_TRUE(visionUntil([&]{return !f.vision->busy();}));
    EXPECT_TRUE(f.previews.empty());
    EXPECT_EQ(f.vision->localizationReport(MonotonicClock::now()).detection.samples,0U);
    f.vision->receiveFrame(visionFrame(2));
    ASSERT_TRUE(visionUntil([&]{return f.results.size()==2;}));
    const auto report=f.vision->localizationReport(MonotonicClock::now());
    EXPECT_EQ(report.inputFrames,1U); EXPECT_EQ(report.detection.samples,1U);
    EXPECT_EQ(report.debugPreparation.samples,0U); EXPECT_EQ(report.logging.samples,0U);
}
TEST(VisionTimingTest, ReentrantMetricObserverCannotRestoreTracksOrStatisticsAfterInputChange) {
    VisionFixture f; f.unblock(); f.vision->setMetricConverter(std::make_unique<TrackingConverter>());
    QObject::connect(f.vision.get(),&VisionController::metricObservationsAvailable,f.vision.get(),
        [&](const QString&,MetricObservationBatchPtr b){if(b) f.vision->setInput("replacement",true);});
    WorldModel world; RobotTracker tracker{world,{200ms,1s}}; QObject context;
    connectVisionTracking(*f.vision,tracker,context,[]{});
    f.vision->receiveFrame(trackingFrame(1,MonotonicClock::now()));
    ASSERT_TRUE(visionUntil([&]{return f.results.size()==1;}));
    EXPECT_EQ(world.robotCount(),0U); EXPECT_TRUE(f.vision->localizationReport(MonotonicClock::now()).robots.empty());
}

#include "vision/OpenCvMetricObservation.hpp"
#include "../calibration/HomographyFixtures.hpp"
namespace {
class FixedTagDetector final : public IMarkerDetector {
public:
    MarkerDetections detect(const Frame&) override
    {
        MarkerDetections result;
        result.markers.push_back({MarkerFamily::AprilTag36h11, 0,
            {{{400, 300}, {600, 300}, {600, 500}, {400, 500}}}, {}});
        return result;
    }
};
// A V4L2 camera is accessed by device path but calibrated under its persistent
// identity. Metric conversion must use the calibration identity, or every frame
// is rejected as "Incompatible workspace calibration" and the pose stays unknown.
TEST(VisionTrackingIntegrationTest, PersistentCalibrationIdentityDiffersFromAccessSourceId)
{
    Logger logger;
    auto profile = homographyInput().profile;
    profile.homography = knownHomography();
    profile.intrinsics.distortion = {0, 0, 0, 0, 0};
    profile.intrinsics.sourceId = "v4l2-usb-v1:test-persistent";
    const auto width = profile.intrinsics.width, height = profile.intrinsics.height;
    VisionController vision{std::make_unique<FixedTagDetector>(), logger.channel("vision")};
    vision.setMetricConverter(std::make_unique<OpenCvMetricObservationConverter>());
    vision.setWorkspaceCalibration(profile);
    ManualTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, logger.channel("controller")};
    QObject::connect(&desktop, &DesktopController::cameraInputChanged, &vision, &VisionController::setInput);
    QObject::connect(&desktop, &DesktopController::calibrationInputChanged, &vision,
        [&vision](const QString& identity, bool, bool) { vision.setCalibrationIdentity(identity); });
    QObject::connect(&desktop, &DesktopController::frameAvailable, &vision, &VisionController::receiveFrame);
    RobotTracker tracker{world, {std::chrono::seconds{5}, std::chrono::seconds{10}}};
    QObject trackingContext;
    connectVisionTracking(vision, tracker, trackingContext, [] {});
    std::vector<MetricObservationBatchPtr> batches;
    std::vector<QString> sources;
    QObject::connect(&vision, &VisionController::metricObservationsAvailable, &vision,
        [&](const QString& source, MetricObservationBatchPtr batch) {
            if (batch) { batches.push_back(batch); sources.push_back(source); }
        });
    desktop.initialize(MonotonicClock::now());
    auto camera = std::make_unique<ManualCamera>(CameraInfo{"/dev/video-test", "USB test camera",
                                                            profile.intrinsics.sourceId});
    auto* input = camera.get();
    desktop.setCameraSource(std::move(camera));
    input->publishState(CameraState::Streaming, MonotonicClock::now());
    auto frame = std::make_shared<Frame>();
    frame->sequence = 1;
    frame->capturedAt = MonotonicClock::now();
    frame->width = width;
    frame->height = height;
    frame->strideBytes = width;
    frame->pixelFormat = PixelFormat::Gray8;
    frame->pixels = std::make_shared<const std::vector<std::byte>>(std::size_t{width} * height);
    input->publishFrame(frame);
    ASSERT_TRUE(visionUntil([&] { return !batches.empty(); }));
    EXPECT_EQ(batches.back()->status, MetricObservationStatus::Valid) << batches.back()->error;
    ASSERT_EQ(batches.back()->measurements.size(), 1U);
    // Everything except the calibration check stays scoped by the access source ID.
    EXPECT_EQ(sources.back(), "/dev/video-test");
    EXPECT_EQ(batches.back()->provenance.sourceId, "/dev/video-test");
    ASSERT_TRUE(visionUntil([&] { return world.robot(RobotId{1}) && world.robot(RobotId{1})->pose; }));
    EXPECT_NEAR(world.robot(RobotId{1})->pose->x.value, .5, 1e-9);
    EXPECT_NEAR(world.robot(RobotId{1})->pose->y.value, .3, 1e-9);
    input->publishState(CameraState::Stopped, MonotonicClock::now());
    desktop.shutdown();
    vision.shutdown();
    ASSERT_TRUE(visionUntil([&] { return vision.isStopped(); }));
}
} // namespace
