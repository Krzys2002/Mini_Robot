#include <QTabWidget>
#include "app/LiveVisualController.hpp"
#include "app/ControlTraceWriter.hpp"
#include "app/ObstacleEditorController.hpp"
#include "app/VisionTracking.hpp"
#include "ui/ObstacleEditorPanel.hpp"
#include "ui/VisualControlPanel.hpp"
#include "ui/VisionDebugView.hpp"
#include "../calibration/HomographyFixtures.hpp"
#include "calibration/OpenCvCalibrationUndistorter.hpp"
#include "VisionDebugFixtures.hpp"
#include "ManualBackends.hpp"
#include "simulation/SimulationTransport.hpp"
#include "calibration/TabletopHomography.hpp"

#include <QApplication>
#include <QColor>
#include <QFile>
#include <QHBoxLayout>
#include <QImage>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QTest>
#include <QToolButton>
#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <future>
#include <filesystem>
#include <fstream>
#include <limits>

namespace {
using namespace micro_robot;
using namespace micro_robot::test;
using namespace std::chrono_literals;
void sendFractionalLeftClick(QWidget* target, QPointF position)
{
    const auto global = target->mapToGlobal(position.toPoint());
    QMouseEvent event{QEvent::MouseButtonPress, position, QPointF{global}, Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier};
    QApplication::sendEvent(target, &event);
}
void useIdentityPointUndistorter(LiveVisualController& visual)
{
    visual.setImagePointUndistorter([](ImageCorner point, const IntrinsicCalibration&) {
        return std::optional<ImageCorner>{point};
    });
}
class NoMarkers final : public IMarkerDetector {
public: MarkerDetections detect(const Frame&) override { return {}; }
};
LiveVisualSettings simulationVisualSettings()
{
    auto settings = LiveVisualSettings::fromApplication({});
    settings.motionEnabled = true;
    return settings;
}
TEST(LiveVisualSettingsTest, SharesConfiguredManualSpeedCapsWithPolicyAndLoop)
{
    ApplicationConfig config;
    config.manual.maximumLinearMetersPerSecond = 0.025;
    config.manual.maximumAngularRadiansPerSecond = 0.4;

    const auto settings = LiveVisualSettings::fromApplication(config);
    EXPECT_DOUBLE_EQ(settings.goal.maximumLinearMetersPerSecond, 0.025);
    EXPECT_DOUBLE_EQ(settings.loop.maximumLinearMetersPerSecond, 0.025);
    EXPECT_DOUBLE_EQ(settings.goal.maximumAngularRadiansPerSecond, 0.4);
    EXPECT_DOUBLE_EQ(settings.loop.maximumAngularRadiansPerSecond, 0.4);
    EXPECT_FALSE(settings.followAdvertisedLinearLimit);
    EXPECT_FALSE(settings.followAdvertisedAngularLimit);
}
TEST(LiveVisualSettingsTest, UnsetManualSpeedCapsUseTheFallbackAndFollowTheRobot)
{
    const auto settings = LiveVisualSettings::fromApplication({});
    EXPECT_DOUBLE_EQ(settings.loop.maximumLinearMetersPerSecond, kFallbackMaximumLinearMetersPerSecond);
    EXPECT_DOUBLE_EQ(settings.goal.maximumAngularRadiansPerSecond, kFallbackMaximumAngularRadiansPerSecond);
    EXPECT_TRUE(settings.followAdvertisedLinearLimit);
    EXPECT_TRUE(settings.followAdvertisedAngularLimit);
}
struct LiveVisualControlTest : testing::Test {
    Timestamp now{1s};
    Logger logger;
    WorldModel world;
    test::ManualTransport transport;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, logger.channel("desktop")};
    RobotTracker tracker{world, {250ms, 1s}, {.25, .25}};
    VisionController vision{std::make_unique<NoMarkers>(), logger.channel("vision")};
    std::vector<std::string> traces;
    LiveVisualController visual{desktop, world, robots, simulationVisualSettings(),
        [this](std::string line) { traces.push_back(std::move(line)); }, [this] { return now; }};
    std::uint64_t sequence{};
    LiveVisualControlTest()
    {
        connectVisionTracking(vision, tracker, visual, [this] { desktop.refreshWorld(); }, [this] { return now; },
            [this](const MetricObservationBatchPtr& batch) { visual.receiveMeasurements(batch); });
        desktop.initialize(now);
        EXPECT_TRUE(robots.connect(RobotId{1}));
        transport.publishState(RobotId{1}, ConnectionState::Connected, now);
        world.setWorkspaceFrame(WorkspaceBounds{Meters{2}, Meters{2}}, "metric-frame");
        visual.setInput("camera-a", true);
        sample(0, 0);
        EXPECT_TRUE(visual.setTarget(1, 0, 0));
    }
    void sample(double x, double y, double heading = 0.0)
    {
        auto batch = std::make_shared<MetricObservationBatch>();
        batch->status = MetricObservationStatus::Valid;
        batch->measurements.push_back({RobotId{1}, {Meters{x}, Meters{y}, Radians{heading}}, now, ++sequence, 20, {}});
        emit vision.metricObservationsAvailable("camera-a", batch);
    }
    void run()
    {
        ASSERT_TRUE(visual.start());
        visual.refresh();
        ASSERT_TRUE(visual.running());
        ASSERT_FALSE(transport.commands.empty());
    }
};

WorkspaceCalibrationProfile calibratedPathProfile()
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    return profile;
}

void preparePathCalibration(LiveVisualControlTest& fixture,
                            const WorkspaceCalibrationProfile& profile)
{
    fixture.visual.setImagePointUndistorter(OpenCvCalibrationUndistorter::undistortPoint);
    fixture.visual.setImagePointDistorter(OpenCvCalibrationUndistorter::distortPoint);
    fixture.desktop.setWorkspaceCalibration(profile);
    fixture.visual.refresh();
    fixture.now += 1ms;
    fixture.sample(0, 0);
}

std::optional<ImageCorner> rawPixelForWorld(const WorkspaceCalibrationProfile& profile,
                                            WorldPoint2D point)
{
    if (!profile.homography) return {};
    const auto ideal = unprojectWorkspacePoint(*profile.homography, point);
    if (!ideal) return {};
    return OpenCvCalibrationUndistorter::distortPoint(*ideal, profile.intrinsics);
}

void clickRawPixel(VisionOverlay* overlay, ImageCorner point)
{
    sendFractionalLeftClick(overlay, overlay->imageToView({point.u, point.v}));
}
TEST_F(LiveVisualControlTest, PreviewHoldsMatchedFrameDuringMarkerGapInBothModes)
{
    VisualControlPanel panel{visual};
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* mode = panel.findChild<QCheckBox*>("visualUndistortedPreview");
    ASSERT_TRUE(overlay && mode);

    const auto snapshot = [](bool hasMarkers) {
        auto preview = debugPreview();
        if (!hasMarkers) preview->markers.clear();
        preview->canUndistort = true;
        preview->undistorted = UndistortedVisionPreview{preview->frame, preview->markers};
        return preview;
    };
    for (const bool corrected : {false, true}) {
        const auto good = snapshot(true);
        panel.presentPreview("camera-a", good);
        mode->setChecked(corrected);
        ASSERT_EQ(overlay->isUndistorted(), corrected);
        const auto missed = snapshot(false);
        panel.presentPreview("camera-a", missed);
        EXPECT_EQ(overlay->preview(), good);

        const auto recovered = snapshot(true);
        panel.presentPreview("camera-a", recovered);
        EXPECT_EQ(overlay->preview(), recovered);
        const auto stillMissing = snapshot(false);
        panel.presentPreview("camera-a", stillMissing);
        EXPECT_EQ(overlay->preview(), recovered);
        ASSERT_TRUE(QTest::qWaitFor([&] { return overlay->preview() == stillMissing; }, 500));
    }
    const auto good = snapshot(true);
    panel.presentPreview("camera-a", good);
    panel.presentPreview("camera-a", snapshot(false));
    panel.presentPreview("camera-b", {});
    EXPECT_FALSE(overlay->preview());
}

TEST_F(LiveVisualControlTest, UndistortedPreviewKeepsTargetAndWaypointsInTheDisplayedCoordinateSpace)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    auto preview = debugPreview(PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now);
    class PreviewDetector final : public IMarkerDetector {
    public:
        explicit PreviewDetector(std::vector<MarkerObservation> markers) : markers_(std::move(markers)) {}
        MarkerDetections detect(const Frame&) override
        {
            MarkerDetections result;
            result.markers = markers_;
            return result;
        }
    private:
        std::vector<MarkerObservation> markers_;
    };
    VisionController cameraPreview{std::make_unique<PreviewDetector>(preview->detections->markers),
        logger.channel("control-preview")};
    cameraPreview.setPreviewUndistorter(std::make_unique<OpenCvCalibrationUndistorter>());
    cameraPreview.setInput("camera-a", true);
    cameraPreview.setWorkspaceCalibration(profile);
    cameraPreview.setPreviewCalibration(profile.intrinsics);

    VisualControlPanel panel{visual};
    panel.resize(520, 800);
    panel.show();
    QObject::connect(&cameraPreview, &VisionController::previewAvailable, &panel, &VisualControlPanel::presentPreview);
    QObject::connect(&panel, &VisualControlPanel::undistortedPreviewRequested,
        &cameraPreview, &VisionController::setUndistortedPreviewEnabled);
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* mode = panel.findChild<QCheckBox*>("visualUndistortedPreview");
    auto* clearTarget = panel.findChild<QPushButton*>("cancelVisualControl");
    ASSERT_TRUE(overlay && mode && clearTarget);
    EXPECT_FALSE(mode->isEnabled());
    cameraPreview.receiveFrame(preview->frame);
    ASSERT_TRUE(QTest::qWaitFor([&] { return mode->isEnabled(); }));
    EXPECT_FALSE(overlay->isUndistorted());

    const WorldPoint2D destination{Meters{0.12}, Meters{0.14}};
    const auto corrected = unprojectWorkspacePoint(*profile.homography, destination);
    const auto raw = rawPixelForWorld(profile, destination);
    ASSERT_TRUE(corrected && raw);
    ASSERT_GT(std::hypot(raw->u - corrected->u, raw->v - corrected->v), 1.0);
    const auto hasTargetMarker = [&](const ImageCorner& point) {
        QImage rendered(overlay->size(), QImage::Format_ARGB32);
        overlay->render(&rendered);
        const auto center = overlay->imageToView({point.u, point.v}).toPoint();
        return rendered.valid(center) && rendered.pixelColor(center) == QColor{255, 215, 72};
    };
    ASSERT_TRUE(visual.setTarget(destination.x.value, destination.y.value, 0.0));
    EXPECT_TRUE(hasTargetMarker(*raw));
    const auto commandCount = transport.commands.size();

    mode->click();
    auto next = std::make_shared<Frame>(*preview->frame);
    next->sequence++;
    now += 1ms;
    next->capturedAt = now;
    cameraPreview.receiveFrame(next);
    ASSERT_TRUE(QTest::qWaitFor([&] { return overlay->isUndistorted(); }));
    ASSERT_TRUE(overlay->preview()->undistorted);
    const auto& undistorted = *overlay->preview()->undistorted;
    EXPECT_EQ(undistorted.frame->sequence, next->sequence);
    EXPECT_NE(undistorted.frame->pixels, next->pixels);
    ASSERT_EQ(undistorted.markers.size(), preview->markers.size());
    EXPECT_NE(undistorted.markers.front().marker.corners[0].u, preview->markers.front().marker.corners[0].u);
    EXPECT_TRUE(hasTargetMarker(*corrected));

    clickRawPixel(overlay, *corrected);
    ASSERT_TRUE(visual.targetPose());
    EXPECT_NEAR(visual.targetPose()->x.value, destination.x.value, 1e-12);
    EXPECT_NEAR(visual.targetPose()->y.value, destination.y.value, 1e-12);
    ASSERT_TRUE(panel.beginPathEditing());
    clickRawPixel(overlay, *corrected);
    ASSERT_TRUE(panel.finishPathEditing());
    ASSERT_EQ(panel.finishedPath().size(), 1U);
    EXPECT_NEAR(panel.finishedPath().points().front().x.value, destination.x.value, 1e-12);
    EXPECT_NEAR(panel.finishedPath().points().front().y.value, destination.y.value, 1e-12);
    EXPECT_EQ(transport.commands.size(), commandCount);
    if (const auto path = qEnvironmentVariable("MICRO_ROBOT_CORRECTED_CONTROL_SCREENSHOT"); !path.isEmpty())
        EXPECT_TRUE(panel.grab().save(path));

    mode->click();
    EXPECT_FALSE(overlay->isUndistorted());
    EXPECT_TRUE(hasTargetMarker(*raw));
    clearTarget->click();
    EXPECT_FALSE(hasTargetMarker(*raw));

    cameraPreview.setInput("camera-b", true);
    EXPECT_FALSE(mode->isEnabled());
    EXPECT_FALSE(overlay->hasImage());
}
TEST_F(LiveVisualControlTest, MetricBridgeUsesFilteredPoseAndLogsOriginalProvenanceAndDomainSequence)
{
    now += 50ms; sample(1, 0); // Filtered x=.25, not raw x=1 (which would already be at goal).
    run();
    ASSERT_TRUE(visual.lastCycle()->error);
    EXPECT_NEAR(visual.lastCycle()->error->xMeters, .75, 1e-12);
    ASSERT_TRUE(std::holds_alternative<VelocityCommand>(transport.commands.back().second.payload));
    EXPECT_GT(std::get<VelocityCommand>(transport.commands.back().second.payload).linearMetersPerSecond, 0);
    ASSERT_FALSE(traces.empty());
    const auto trace = QJsonDocument::fromJson(QByteArray::fromStdString(traces.back())).object();
    EXPECT_EQ(trace["frame_sequence"].toString(), QString::number(sequence));
    EXPECT_EQ(trace["camera_time_ns"].toString(), QString::number(std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count()));
    EXPECT_EQ(trace["domain_sequence"].toString().toULongLong(), *transport.commands.back().second.metadata.sequence);
    EXPECT_TRUE(trace["wire_sequence"].isNull());
    EXPECT_TRUE(trace["camera_timestamp_source"].toString().contains("unverified"));
    EXPECT_TRUE(visual.description().contains("Actual: x 0.250"));
    EXPECT_TRUE(visual.description().contains("Target: x 1.000"));
}
TEST_F(LiveVisualControlTest, ChangedAdvertisedLimitsCannotBypassControllerFault)
{
    transport.limits = RobotMotionLimits{.10, 1., 200ms};
    run();
    now -= 1ms;
    visual.refresh();
    ASSERT_FALSE(visual.running());

    transport.limits = RobotMotionLimits{.08, .5, 200ms};
    now = Timestamp{1s} + 1ms;
    sample(0, 0);
    ASSERT_TRUE(visual.canAcknowledgeControllerFault());
    const auto count = transport.commands.size();
    EXPECT_FALSE(visual.start());
    EXPECT_EQ(transport.commands.size(), count);
    EXPECT_TRUE(visual.acknowledgeControllerFault());
    EXPECT_TRUE(visual.start());
}

TEST_F(LiveVisualControlTest, StartBoundsCommandsByTheRobotAdvertisedLimits)
{
    // #336: the robot rejects anything above its Robot Info, so Start bounds the caps.
    transport.limits = RobotMotionLimits{0.02, 0.3, 200ms};
    now += 50ms; sample(1, 0);
    run();
    const auto lowered = std::get<VelocityCommand>(transport.commands.back().second.payload);
    EXPECT_GT(lowered.linearMetersPerSecond, 0);
    EXPECT_LE(lowered.linearMetersPerSecond, 0.02);
}
TEST_F(LiveVisualControlTest, UnsetCapsFollowAHigherRobotLimitAtTheNextStart)
{
    transport.limits = RobotMotionLimits{0.5, 5.0, 200ms};
    now += 50ms; sample(1, 0); // Filtered error 0.75 m: the position gain asks for more than 0.1 m/s.
    run();
    const auto raised = std::get<VelocityCommand>(transport.commands.back().second.payload);
    EXPECT_GT(raised.linearMetersPerSecond, kFallbackMaximumLinearMetersPerSecond);
    EXPECT_LE(raised.linearMetersPerSecond, 0.5);
    // A new session without advertised limits returns to the fallback caps.
    visual.stop();
    transport.limits.reset();
    now += 1ms; sample(0.25, 0);
    ASSERT_TRUE(visual.start()); visual.refresh();
    const auto fallback = std::get<VelocityCommand>(transport.commands.back().second.payload);
    EXPECT_LE(fallback.linearMetersPerSecond, kFallbackMaximumLinearMetersPerSecond);
}
TEST_F(LiveVisualControlTest, StaleLostAndCameraInvalidationStopAndNeverAutoResume)
{
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Ready);
    run(); EXPECT_EQ(visual.operationalState(), ControlOperationalState::Running);
    now += 250ms; visual.refresh();
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::LostTracking);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    now += 1ms; sample(0, 0);
    EXPECT_FALSE(visual.running());
    EXPECT_TRUE(visual.start()); visual.refresh();
    visual.setInput("camera-b", true);
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
    now += 1ms; sample(0, 0);
    EXPECT_TRUE(visual.start());
    tracker.invalidate(now); visual.refresh();
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
}
TEST_F(LiveVisualControlTest, DisconnectAndReconnectRequireNewStart)
{
    run(); now += 1ms;
    transport.publishState(RobotId{1}, ConnectionState::Disconnected, now);
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::LostConnection);
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
    EXPECT_TRUE(robots.connect(RobotId{1}));
    now += 1ms; transport.publishState(RobotId{1}, ConnectionState::Connected, now);
    EXPECT_FALSE(visual.running()); EXPECT_TRUE(visual.start());
}
TEST_F(LiveVisualControlTest, ManualInputAndStopTakeExclusiveMotionAuthority)
{
    run();
    desktop.beginManualDrive(-.05, 0);
    EXPECT_FALSE(visual.running());
    EXPECT_DOUBLE_EQ(std::get<VelocityCommand>(transport.commands.back().second.payload).linearMetersPerSecond, -.05);
    ASSERT_TRUE(visual.start()); visual.refresh();
    desktop.stopManualDrive(); EXPECT_FALSE(visual.running());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Paused);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
}
TEST_F(LiveVisualControlTest, SelectionAmbiguityFaultEstopAndShutdownInterruptVisualCommands)
{
    run();
    desktop.setDiscoveredRobots({{RobotId{1}, "conflict", now, true}});
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
    desktop.setDiscoveredRobots({{RobotId{1}, "one", now, false}, {RobotId{2}, "two", now, false}});
    ASSERT_TRUE(visual.start()); visual.refresh();
    desktop.selectRobot(2);
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::LostConnection);
    desktop.selectRobot(1); ASSERT_TRUE(visual.setTarget(1, 0, 0));
    now += 1ms; sample(0, 0); ASSERT_TRUE(visual.start());
    desktop.emergencyStop(); EXPECT_FALSE(visual.running());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::EStop);
    EXPECT_FALSE(visual.start());
    desktop.shutdown(); EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
}
TEST_F(LiveVisualControlTest, EmergencyStopLatchesManagerBeforeInterruptingVisualControl)
{
    run();
    bool latchObservedAtInterrupt = false;
    QObject::connect(&desktop, &DesktopController::motionInterruptRequested, &desktop, [&] {
        const auto session = robots.session(RobotId{1});
        latchObservedAtInterrupt = session && session->emergencyStopRequested;
    }, Qt::DirectConnection);
    desktop.emergencyStop();
    EXPECT_TRUE(latchObservedAtInterrupt);
    EXPECT_FALSE(visual.running());
    const auto commandCountAfterEmergencyStop = transport.commands.size();
    EXPECT_FALSE(visual.start());
    visual.refresh();
    EXPECT_EQ(transport.commands.size(), commandCountAfterEmergencyStop);
}
TEST_F(LiveVisualControlTest, FrameReplacementClearsTargetAndInvalidCoordinatesCannotArm)
{
    EXPECT_FALSE(visual.setTarget(-1, 0, 0));
    EXPECT_FALSE(visual.setTarget(std::numeric_limits<double>::infinity(), 0, 0));
    run();
    world.setWorkspaceFrame(WorkspaceBounds{Meters{2}, Meters{2}}, "new-frame");
    now += 1ms; sample(0, 0);
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
    ASSERT_TRUE(visual.setTarget(1, 0, 0));
    EXPECT_TRUE(visual.start());
}
TEST_F(LiveVisualControlTest, ReportedRobotFaultImmediatelyStopsAndCannotRearm)
{
    run();
    transport.publishTelemetry({RobotId{1}, now, {}, {}, {}, {}, RobotOperatingState::Fault});
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Fault);
    EXPECT_FALSE(visual.running()); EXPECT_FALSE(visual.start());
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
}
TEST_F(LiveVisualControlTest, UnacceptedAndDuplicateMetadataCannotAuthorizeOrReplaceProvenance)
{
    tracker.clearMeasurements(now); visual.setInput("camera-a", false); visual.setInput("camera-a", true);
    auto batch = std::make_shared<MetricObservationBatch>();
    batch->status = MetricObservationStatus::Valid;
    batch->measurements.push_back({RobotId{1}, {}, now, 999, 20, {}});
    visual.receiveMeasurements(batch); // Not accepted by tracker.
    EXPECT_FALSE(visual.start());
    now += 1ms; sample(0, 0);
    run();
    batch->measurements[0].capturedAt = now;
    visual.receiveMeasurements(batch);
    now += 50ms; visual.refresh();
    const auto trace = QJsonDocument::fromJson(QByteArray::fromStdString(traces.back())).object();
    EXPECT_EQ(trace["frame_sequence"].toString(), QString::number(sequence));
}
TEST_F(LiveVisualControlTest, RejectedDuplicateCannotRestoreProvenanceAfterSourceChange)
{
    run(); visual.setInput("camera-b", true);
    auto duplicate = std::make_shared<MetricObservationBatch>();
    duplicate->status = MetricObservationStatus::Valid;
    duplicate->measurements.push_back({RobotId{1}, {}, now, 999, 20, {}});
    emit vision.metricObservationsAvailable("camera-b", duplicate);
    EXPECT_FALSE(visual.start());
    now += 1ms; sample(0, 0);
    EXPECT_TRUE(visual.start());
}
TEST_F(LiveVisualControlTest, TargetPanelAppliesCoordinatesStartsStopsAndRendersAtScale)
{
    VisualControlPanel panel{visual}; panel.resize(760, 320); panel.show();
    auto* x = panel.findChild<QLineEdit*>("visualTargetX");
    auto* y = panel.findChild<QLineEdit*>("visualTargetY");
    auto* h = panel.findChild<QLineEdit*>("visualTargetHeading");
    auto* acknowledge = panel.findChild<QPushButton*>("acknowledgeVisualFault");
    auto* pause = panel.findChild<QPushButton*>("pauseVisualControl");
    auto* cancel = panel.findChild<QPushButton*>("cancelVisualControl");
    auto* apply = panel.findChild<QPushButton*>("applyVisualTarget");
    const auto* commandStatus = panel.findChild<QLabel*>("visualCommandStatus");
    ASSERT_TRUE(x && y && h && acknowledge && pause && cancel && apply && commandStatus);
    EXPECT_FALSE(pause->isEnabled());
    EXPECT_TRUE(cancel->isEnabled());
    EXPECT_FALSE(acknowledge->isEnabled());
    x->setText("-");
    EXPECT_FALSE(apply->isEnabled());
    panel.activateWindow();
    QApplication::processEvents();
    x->setFocus();
    ASSERT_TRUE(x->hasFocus());
    x->selectAll();
    QTest::keyClicks(x, "01.2500");
    y->setFocus();
    ASSERT_TRUE(y->hasFocus());
    EXPECT_EQ(x->text(), QStringLiteral("1.25"));
    y->setText(".5"); h->setText("1.0");
    apply->click();
    EXPECT_EQ(y->text(), QStringLiteral("0.5"));
    EXPECT_EQ(h->text(), QStringLiteral("1"));
    auto* start = panel.findChild<QPushButton*>("startVisualControl"); ASSERT_TRUE(start->isEnabled()); start->click();
    visual.refresh(); EXPECT_TRUE(visual.running()); EXPECT_FALSE(x->isEnabled());
    EXPECT_TRUE(pause->isEnabled()); EXPECT_TRUE(cancel->isEnabled());
    const auto* status = panel.findChild<QLabel*>("visualControlStatus");
    ASSERT_TRUE(status);
    EXPECT_TRUE(status->text().contains("Target: x 1.250"));
    EXPECT_TRUE(status->text().contains("Position error: 1346.3 mm · heading error: 57.3°"));
    EXPECT_TRUE(status->text().contains("RUNNING"));
    EXPECT_TRUE(commandStatus->text().contains("Controller output   0.064 m/s · 1.000 rad/s"));
    EXPECT_TRUE(commandStatus->text().contains("Velocity submission   #1 · submitted · delivery unconfirmed"));
    if (const auto path = qEnvironmentVariable("MICRO_ROBOT_VISUAL_CONTROL_SCREENSHOT"); !path.isEmpty()) EXPECT_TRUE(panel.grab().save(path));
    pause->click();
    EXPECT_FALSE(visual.running()); EXPECT_TRUE(x->isEnabled());
    EXPECT_TRUE(commandStatus->text().contains("Controller output   —"));
    EXPECT_TRUE(commandStatus->text().contains("Stop submission   #2 · submitted · delivery unconfirmed"));
    EXPECT_TRUE(visual.description().contains("Target: x 1.250"));
    EXPECT_TRUE(start->isEnabled()); EXPECT_FALSE(pause->isEnabled()); EXPECT_TRUE(cancel->isEnabled());
    start->click(); visual.refresh(); EXPECT_TRUE(visual.running());
    cancel->click();
    EXPECT_FALSE(visual.running()); EXPECT_TRUE(x->isEnabled());
    EXPECT_FALSE(visual.description().contains("Target:"));
    EXPECT_FALSE(start->isEnabled());
}
TEST_F(LiveVisualControlTest, ImageTargetUsesCalibratedPerspectiveTransformWithoutSubmittingMotion)
{
    auto profile = test::homographyInput().profile;
    constexpr double radialK1 = 0.2;
    profile.intrinsics.distortion = {radialK1, 0, 0, 0, 0};
    // This non-affine synthetic transform exercises the projective denominator.
    profile.homography = WorkspaceHomography{{1.0 / 600, 1.0 / 5400, -5.0 / 27,
                                               0, 1.0 / 450, -2.0 / 9,
                                               0, -1.0 / 900, 10.0 / 9}};
    visual.setImagePointUndistorter(OpenCvCalibrationUndistorter::undistortPoint);
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    now += 1ms;
    sample(0, 0);

    const WorldPoint2D expected{Meters{0.625}, Meters{0.375}};
    const auto imagePoint = unprojectWorkspacePoint(*profile.homography, expected);
    ASSERT_TRUE(imagePoint);
    const double normalizedX = (imagePoint->u - 500.0) / 800.0;
    const double normalizedY = (imagePoint->v - 400.0) / 810.0;
    const double radiusSquared = normalizedX * normalizedX + normalizedY * normalizedY;
    const double radialScale = 1 + radialK1 * radiusSquared;
    const ImageCorner distortedPixel{
        500.0 + 800.0 * normalizedX * radialScale,
        400.0 + 810.0 * normalizedY * radialScale};
    EXPECT_GT(std::hypot(distortedPixel.u - imagePoint->u, distortedPixel.v - imagePoint->v), 1.0);
    const auto commandCountBeforeClick = transport.commands.size();
    EXPECT_TRUE(visual.setTargetFromImage(QStringLiteral("camera-a"), 1000, 800,
        distortedPixel.u, distortedPixel.v, 0.0, now, visual.workspaceCalibrationRevision()));
    const auto target = visual.targetPose();
    ASSERT_TRUE(target);
    EXPECT_NEAR(target->x.value, expected.x.value, 1e-8);
    EXPECT_NEAR(target->y.value, expected.y.value, 1e-8);
    EXPECT_NEAR(target->heading.value, 0.0, 1e-12);
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(transport.commands.size(), commandCountBeforeClick);
}
TEST_F(LiveVisualControlTest, ImageTargetRejectsMismatchedCameraResolutionFrameAndStaleCapture)
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    useIdentityPointUndistorter(visual);
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    now += 1ms;
    sample(0, 0);
    const auto revision = visual.workspaceCalibrationRevision();
    const auto commandsBeforeRejectedClicks = transport.commands.size();

    EXPECT_FALSE(visual.setTargetFromImage(QStringLiteral("camera-b"), 1000, 800, 500, 400, 0.0, now, revision));
    EXPECT_FALSE(visual.setTargetFromImage(QStringLiteral("camera-a"), 999, 800, 500, 400, 0.0, now, revision));
    EXPECT_FALSE(visual.setTargetFromImage(QStringLiteral("camera-a"), 1000, 799, 500, 400, 0.0, now, revision));
    EXPECT_FALSE(visual.setTargetFromImage(QStringLiteral("camera-a"), 1000, 800, 500, 400, 0.0, now,
        QStringLiteral("another-workspace-frame")));
    EXPECT_FALSE(visual.setTargetFromImage(QStringLiteral("camera-a"), 1000, 800, 500, 400, 0.0,
        now - 1s, revision));
    EXPECT_FALSE(visual.description().contains("Target:"));
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(transport.commands.size(), commandsBeforeRejectedClicks);
}
// A V4L2 camera is accessed by device path ("camera-a" here) but calibrated
// under its persistent identity: image mapping must compare that identity.
TEST_F(LiveVisualControlTest, ImageTargetUsesPersistentCalibrationIdentityNotAccessSource)
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    profile.intrinsics.sourceId = "v4l2-usb-v1:test-persistent";
    useIdentityPointUndistorter(visual);
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    now += 1ms;
    sample(0, 0);
    const auto revision = visual.workspaceCalibrationRevision();
    const WorldPoint2D point{Meters{0.5}, Meters{0.3}};

    // Without the identity the access source is assumed to be it, and it is not.
    EXPECT_FALSE(visual.canMapImage(QStringLiteral("camera-a"), 1000, 800, now, revision));
    EXPECT_FALSE(visual.mapWorldPointToImage(point, VisualImageSpace::Undistorted));

    emit desktop.calibrationInputChanged(QStringLiteral("v4l2-usb-v1:test-persistent"), true, true);
    EXPECT_TRUE(visual.canMapImage(QStringLiteral("camera-a"), 1000, 800, now, revision));
    // The preview still has to come from the active access source.
    EXPECT_FALSE(visual.canMapImage(QStringLiteral("camera-b"), 1000, 800, now, revision));
    const auto pixel = visual.mapWorldPointToImage(point, VisualImageSpace::Undistorted);
    ASSERT_TRUE(pixel);
    EXPECT_NEAR(pixel->u, 500, 1e-8);
    EXPECT_NEAR(pixel->v, 400, 1e-8);
    EXPECT_TRUE(visual.setTargetFromImage(QStringLiteral("camera-a"), 1000, 800, 500, 400, 0.0, now, revision));
    ASSERT_TRUE(visual.targetPose());
    EXPECT_NEAR(visual.targetPose()->x.value, 0.5, 1e-8);
    EXPECT_NEAR(visual.targetPose()->y.value, 0.3, 1e-8);

    // A new access source drops the identity until the desktop republishes it.
    visual.setInput("camera-b", true);
    EXPECT_FALSE(visual.canMapImage(QStringLiteral("camera-b"), 1000, 800, now, revision));
}
TEST_F(LiveVisualControlTest, ImageTargetRequiresActiveCalibrationAndNeverFallsBackToPixelCoordinates)
{
    auto profile = test::homographyInput().profile;
    profile.homography.reset();
    useIdentityPointUndistorter(visual);
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    now += 1ms;
    sample(0, 0);
    const auto commandCountBeforeRejectedClick = transport.commands.size();

    EXPECT_FALSE(visual.setTargetFromImage(QStringLiteral("camera-a"), 1000, 800, 500, 400, 0.0,
        now, visual.workspaceCalibrationRevision()));
    EXPECT_FALSE(visual.description().contains("Target:"));
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(transport.commands.size(), commandCountBeforeRejectedClick);
}
TEST_F(LiveVisualControlTest, QWidgetImageClicksKeepMetricTargetAcrossResize)
{
    auto profile = test::homographyInput().profile;
    profile.intrinsics.distortion = {0, 0, 0, 0, 0};
    profile.homography = test::knownHomography();
    useIdentityPointUndistorter(visual);
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    now += 1ms;
    sample(0, 0);

    VisualControlPanel panel{visual};
    panel.resize(430, 900);
    panel.show();
    QApplication::processEvents();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* start = panel.findChild<QPushButton*>("startVisualControl");
    auto* x = panel.findChild<QLineEdit*>("visualTargetX");
    auto* y = panel.findChild<QLineEdit*>("visualTargetY");
    ASSERT_TRUE(overlay && start && x && y);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();

    constexpr double pixelU = 350.25;
    constexpr double pixelV = 250.75;
    const double expectedX = 0.00125 * pixelU - 0.125;
    const double expectedY = -0.001 * pixelV + 0.7;
    const auto commandCountBeforeStaging = transport.commands.size();
    for (const QSize size : {QSize{430, 900}, QSize{1000, 600}}) {
        panel.resize(size);
        QApplication::processEvents();
        const auto imageRect = overlay->imageRect();
        ASSERT_FALSE(imageRect.isEmpty());
        EXPECT_NEAR(imageRect.width(), overlay->width(), 1);
        EXPECT_NEAR(imageRect.height(), overlay->height(), 1);

        const auto click = overlay->imageToView({pixelU, pixelV});
        ASSERT_TRUE(imageRect.contains(click));
        sendFractionalLeftClick(overlay, click);
        const auto target = visual.targetPose();
        ASSERT_TRUE(target);
        EXPECT_NEAR(target->x.value, expectedX, 1e-12);
        EXPECT_NEAR(target->y.value, expectedY, 1e-12);
        EXPECT_NEAR(QLocale::c().toDouble(x->text()), expectedX, 1e-8);
        EXPECT_NEAR(QLocale::c().toDouble(y->text()), expectedY, 1e-8);
        EXPECT_TRUE(start->isEnabled());
        EXPECT_TRUE(transport.commands.empty());

        EXPECT_EQ(transport.commands.size(), commandCountBeforeStaging);
    }

    auto* zoom = panel.findChild<QPushButton*>("workspaceImageZoomIn");
    auto* pan = panel.findChild<QPushButton*>("workspaceImagePan");
    ASSERT_TRUE(zoom && zoom->isEnabled() && pan && pan->isEnabled());
    zoom->click();
    const auto zoomedClick = overlay->imageToView({pixelU + 20, pixelV + 20});
    pan->click();
    sendFractionalLeftClick(overlay, zoomedClick);
    QTest::mouseRelease(overlay, Qt::LeftButton, {}, zoomedClick.toPoint());
    ASSERT_TRUE(visual.targetPose());
    EXPECT_NEAR(visual.targetPose()->x.value, expectedX, 1e-12);
    pan->click();
    sendFractionalLeftClick(overlay, zoomedClick);
    ASSERT_TRUE(visual.targetPose());
    EXPECT_NEAR(visual.targetPose()->x.value, expectedX + 0.025, 1e-12);
    EXPECT_NEAR(visual.targetPose()->y.value, expectedY - 0.020, 1e-12);
    EXPECT_EQ(transport.commands.size(), commandCountBeforeStaging);

    auto changedProfile = profile;
    changedProfile.frameId = "table-B";
    desktop.setWorkspaceCalibration(changedProfile);
    visual.refresh();
    EXPECT_FALSE(visual.targetPose());
    const auto oldRevisionClick = overlay->imageToView({pixelU, pixelV});
    sendFractionalLeftClick(overlay, oldRevisionClick);
    EXPECT_FALSE(visual.targetPose());
    EXPECT_EQ(transport.commands.size(), commandCountBeforeStaging);

    now += 1ms;
    sample(0, 0);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, changedProfile.intrinsics.width, changedProfile.intrinsics.height, now));
    QApplication::processEvents();
    sendFractionalLeftClick(overlay, overlay->imageToView({pixelU, pixelV}));
    ASSERT_TRUE(visual.targetPose());
    EXPECT_TRUE(transport.commands.empty());
    start->click();
    visual.refresh();
    EXPECT_TRUE(visual.running());
    ASSERT_FALSE(transport.commands.empty());
}

TEST_F(LiveVisualControlTest, PathEditorLifecycleKeepsMetricDraftSeparateFromGoalsAndMotion)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    ASSERT_TRUE(visual.setTarget(0.25, 0.2, 0.3));
    const auto initialTarget = visual.targetPose();
    ASSERT_TRUE(initialTarget);
    const auto commandCount = transport.commands.size();

    VisualControlPanel panel{visual};
    panel.resize(900, 520);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* begin = panel.findChild<QPushButton*>("pathEditorBegin");
    auto* undo = panel.findChild<QPushButton*>("pathEditorUndo");
    auto* clear = panel.findChild<QPushButton*>("pathEditorClear");
    auto* finish = panel.findChild<QPushButton*>("pathEditorFinish");
    auto* cancel = panel.findChild<QPushButton*>("pathEditorCancel");
    ASSERT_TRUE(overlay && begin && undo && clear && finish && cancel);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();

    const WorldPoint2D first{Meters{0.24}, Meters{0.18}};
    const WorldPoint2D second{Meters{0.73}, Meters{0.42}};
    const auto firstRaw = rawPixelForWorld(profile, first);
    const auto secondRaw = rawPixelForWorld(profile, second);
    ASSERT_TRUE(firstRaw && secondRaw);

    begin->click();
    ASSERT_TRUE(panel.pathEditing());
    clickRawPixel(overlay, *firstRaw);
    clickRawPixel(overlay, *secondRaw);
    ASSERT_EQ(panel.draftPath().size(), 2U);
    EXPECT_TRUE(panel.finishedPath().empty());
    EXPECT_NEAR(panel.draftPath().points()[0].x.value, first.x.value, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[0].y.value, first.y.value, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[1].x.value, second.x.value, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[1].y.value, second.y.value, 1e-6);
    EXPECT_TRUE(undo->isEnabled());
    EXPECT_TRUE(finish->isEnabled());
    EXPECT_EQ(transport.commands.size(), commandCount);

    undo->click();
    ASSERT_EQ(panel.draftPath().size(), 1U);
    EXPECT_NEAR(panel.draftPath().points().front().x.value, first.x.value, 1e-6);
    clear->click();
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_FALSE(finish->isEnabled());

    clickRawPixel(overlay, *firstRaw);
    finish->click();
    EXPECT_FALSE(panel.pathEditing());
    EXPECT_TRUE(panel.draftPath().empty());
    ASSERT_EQ(panel.finishedPath().size(), 1U);
    EXPECT_NEAR(panel.finishedPath().points().front().x.value, first.x.value, 1e-6);

    begin->click();
    EXPECT_TRUE(panel.pathEditing());
    ASSERT_EQ(panel.draftPath().size(), 1U);
    ASSERT_EQ(panel.finishedPath().size(), 1U);
    clickRawPixel(overlay, *secondRaw);
    ASSERT_EQ(panel.draftPath().size(), 2U);
    cancel->click();
    EXPECT_FALSE(panel.pathEditing());
    EXPECT_TRUE(panel.draftPath().empty());
    ASSERT_EQ(panel.finishedPath().size(), 1U);
    clear->click();
    EXPECT_TRUE(panel.finishedPath().empty());

    begin->click();
    ASSERT_TRUE(panel.pathEditing());
    clickRawPixel(overlay, *secondRaw);
    ASSERT_EQ(panel.draftPath().size(), 1U);
    cancel->click();
    EXPECT_FALSE(panel.pathEditing());
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_TRUE(panel.finishedPath().empty());
    ASSERT_TRUE(visual.targetPose());
    EXPECT_DOUBLE_EQ(visual.targetPose()->x.value, initialTarget->x.value);
    EXPECT_DOUBLE_EQ(visual.targetPose()->y.value, initialTarget->y.value);
    EXPECT_DOUBLE_EQ(visual.targetPose()->heading.value, initialTarget->heading.value);
    EXPECT_EQ(transport.commands.size(), commandCount);
}

TEST_F(LiveVisualControlTest, ObstacleMapIsReadOnlyDuringPathDrawingAndMotion)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    ObstacleEditorController obstacles{world, nullptr};
    VisualControlPanel controls{visual, nullptr, &obstacles};
    ObstacleEditorPanel editor{obstacles};
    auto* map = editor.worldView();
    controls.show();
    editor.show();
    controls.presentPreview("camera-a", debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();

    const auto point = map->workspaceRect().center();
    ASSERT_TRUE(controls.beginPathEditing());
    controls.setObstacleWorkspaceActive(true);
    EXPECT_FALSE(map->isEnabled());
    sendFractionalLeftClick(map, point);
    EXPECT_TRUE(obstacles.draft()->pendingPoints().empty());
    EXPECT_TRUE(controls.draftPath().empty());
    controls.cancelPathEditing();
    EXPECT_TRUE(map->isEnabled());

    ASSERT_TRUE(visual.setTarget(0.25, 0.2, 0.3));
    ASSERT_TRUE(visual.start());
    EXPECT_FALSE(map->isEnabled());
    sendFractionalLeftClick(map, point);
    EXPECT_TRUE(obstacles.draft()->pendingPoints().empty());
    EXPECT_EQ(world.obstacleCount(), 0U);
    visual.pause();
    ASSERT_TRUE(map->isEnabled());
    ASSERT_TRUE(obstacles.setTool(ObstacleTool::Rectangle));
    sendFractionalLeftClick(map, point);
    EXPECT_EQ(obstacles.draft()->pendingPoints().size(), 1U);
}

TEST_F(LiveVisualControlTest, ObstacleToolOwnsPreviewClicksAndExcludesPathEditingAndStart)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    // Created after the fixture's initial frame was replaced, so its draft starts
    // on the calibrated frame instead of keeping one for the old frame.
    ObstacleEditorController obstacles{world, nullptr};
    QObject::connect(&desktop, &DesktopController::workspaceFrameChanged,
                     &obstacles, &ObstacleEditorController::syncWithWorld);
    ASSERT_TRUE(obstacles.draftActive());
    ASSERT_TRUE(visual.setTarget(0.25, 0.2, 0.3));
    const auto initialTarget = *visual.targetPose();
    const auto commandCount = transport.commands.size();

    VisualControlPanel panel{visual, nullptr, &obstacles};
    panel.resize(900, 520);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* begin = panel.findChild<QPushButton*>("pathEditorBegin");
    auto* cancelPath = panel.findChild<QPushButton*>("pathEditorCancel");
    auto* start = panel.findChild<QPushButton*>("startVisualControl");
    ASSERT_TRUE(overlay && begin && cancelPath && start);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    EXPECT_TRUE(begin->isEnabled());
    const bool startBefore = start->isEnabled();

    ASSERT_TRUE(obstacles.setTool(ObstacleTool::Rectangle));
    EXPECT_FALSE(begin->isEnabled());
    EXPECT_FALSE(start->isEnabled());
    EXPECT_FALSE(panel.beginPathEditing());
    const WorldPoint2D first{Meters{0.24}, Meters{0.18}};
    const WorldPoint2D second{Meters{0.73}, Meters{0.42}};
    const auto firstRaw = rawPixelForWorld(profile, first);
    const auto secondRaw = rawPixelForWorld(profile, second);
    ASSERT_TRUE(firstRaw && secondRaw);
    for (const QSize size : {QSize{900, 520}, QSize{500, 900}}) {
        panel.resize(size);
        QApplication::processEvents();
        clickRawPixel(overlay, size.width() == 900 ? *firstRaw : *secondRaw);
    }
    ASSERT_EQ(world.obstacleCount(), 1U);
    const auto stored = world.obstacle(ObstacleId{1});
    ASSERT_TRUE(stored);
    const auto& vertices = stored->polygon.vertices();
    EXPECT_NEAR(vertices[0].x.value, first.x.value, 1e-6);
    EXPECT_NEAR(vertices[0].y.value, first.y.value, 1e-6);
    EXPECT_NEAR(vertices[2].x.value, second.x.value, 1e-6);
    EXPECT_NEAR(vertices[2].y.value, second.y.value, 1e-6);
    // The clicks never reached the goal target, the path editor or motion.
    ASSERT_TRUE(visual.targetPose());
    EXPECT_DOUBLE_EQ(visual.targetPose()->x.value, initialTarget.x.value);
    EXPECT_DOUBLE_EQ(visual.targetPose()->y.value, initialTarget.y.value);
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_EQ(transport.commands.size(), commandCount);
    ASSERT_EQ(overlay->obstacleOverlay().size(), 1U);
    EXPECT_TRUE(overlay->obstacleOverlay().front().closed);
    EXPECT_GE(overlay->obstacleOverlay().front().outline.size(), 4U);

    // Tool off: target/path interaction returns, and path editing blocks obstacle tools.
    ASSERT_TRUE(obstacles.setTool(ObstacleTool::None));
    EXPECT_TRUE(begin->isEnabled());
    EXPECT_EQ(start->isEnabled(), startBefore);
    begin->click();
    ASSERT_TRUE(panel.pathEditing());
    EXPECT_TRUE(obstacles.interactionBlocked());
    EXPECT_FALSE(obstacles.setTool(ObstacleTool::Rectangle));
    clickRawPixel(overlay, *firstRaw);
    EXPECT_EQ(panel.draftPath().size(), 1U);
    EXPECT_EQ(world.obstacleCount(), 1U);
    cancelPath->click();
    EXPECT_FALSE(obstacles.interactionBlocked());

    // Calibration invalidation drops the frame: the model empties, the draft and its
    // IDs survive, and the overlay is withdrawn until the same frame returns.
    desktop.setWorkspaceCalibration(std::nullopt);
    visual.refresh();
    EXPECT_EQ(world.obstacleCount(), 0U);
    ASSERT_TRUE(obstacles.draft());
    EXPECT_FALSE(obstacles.draftActive());
    EXPECT_EQ(obstacles.draft()->map().obstacles.size(), 1U);
    EXPECT_TRUE(overlay->obstacleOverlay().empty());
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    ASSERT_EQ(world.obstacleCount(), 1U);
    EXPECT_TRUE(world.obstacle(ObstacleId{1}));
    now += 1ms;
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    EXPECT_EQ(overlay->obstacleOverlay().size(), 1U);

    // A different frame never shows or receives the draft.
    auto changed = profile;
    changed.frameId = "table-B";
    desktop.setWorkspaceCalibration(changed);
    visual.refresh();
    EXPECT_TRUE(obstacles.draftForOtherFrame());
    EXPECT_EQ(world.obstacleCount(), 0U);
    EXPECT_TRUE(overlay->obstacleOverlay().empty());
    obstacles.shutdown();
    (void)QTest::qWaitFor([&] { return obstacles.isStopped(); });
}

TEST_F(LiveVisualControlTest, TuningPanelAppliesGainsAndCapsToTheNextRun)
{
    VisualControlPanel panel{visual};
    panel.resize(550, 850);
    panel.show();
    auto* toggle = panel.findChild<QToolButton*>("visualTuningToggle");
    auto* bearing = panel.findChild<QLineEdit*>("visualBearingGain");
    auto* cap = panel.findChild<QLineEdit*>("visualAngularCap");
    auto* apply = panel.findChild<QPushButton*>("applyVisualTuning");
    auto* restore = panel.findChild<QPushButton*>("restoreVisualTuning");
    const auto* feedback = panel.findChild<QLabel*>("visualTuningStatus");
    ASSERT_TRUE(toggle && bearing && cap && apply && restore && feedback);
    toggle->click();
    EXPECT_TRUE(bearing->isVisible());
    EXPECT_EQ(bearing->text(), QStringLiteral("3"));
    ASSERT_TRUE(visual.setTarget(.30, .05, 0));
    run();
    const double originalTurn = visual.lastCycle()->bounded->angularRadiansPerSecond;
    EXPECT_FALSE(bearing->isEnabled());
    EXPECT_FALSE(apply->isEnabled());
    auto draft = visual.tuning(VisualControlMode::Target);
    draft.bearingGainPerSecond = 1.5;
    EXPECT_FALSE(visual.applyTuning(draft, VisualControlMode::Target).isEmpty());
    visual.pause();
    ASSERT_TRUE(bearing->isEnabled());

    const auto stoppedCommands = transport.commands.size();
    bearing->setText("0.5");
    apply->click();
    EXPECT_TRUE(feedback->text().contains("greater than forward gain"));
    EXPECT_DOUBLE_EQ(visual.tuning(VisualControlMode::Target).bearingGainPerSecond, 3.0);
    bearing->setText("1.5");
    cap->setText("0.3");
    apply->click();
    EXPECT_TRUE(feedback->text().contains("Tuning applied"));
    EXPECT_EQ(transport.commands.size(), stoppedCommands);
    EXPECT_FALSE(visual.running());
    if (const auto path = qEnvironmentVariable("MICRO_ROBOT_VISUAL_TUNING_SCREENSHOT"); !path.isEmpty())
        EXPECT_TRUE(panel.grab().save(path));
    run();
    EXPECT_NEAR(visual.lastCycle()->bounded->angularRadiansPerSecond, originalTurn / 2.0, 1e-12);
    visual.pause();

    transport.limits = RobotMotionLimits{0.1, 0.2, 200ms};
    cap->setText("0.15");
    apply->click();
    run();
    EXPECT_NEAR(visual.lastCycle()->bounded->angularRadiansPerSecond, .15, 1e-12);
    visual.pause();
    restore->click();
    EXPECT_EQ(bearing->text(), QStringLiteral("3"));
    EXPECT_TRUE(cap->text().isEmpty());
    run();
    EXPECT_NEAR(visual.lastCycle()->bounded->angularRadiansPerSecond, .2, 1e-12);
}

TEST_F(LiveVisualControlTest, TargetToleranceControlsArrivalAndPathTuningIsIndependent)
{
    VisualControlPanel panel{visual};
    auto* distance = panel.findChild<QLineEdit*>("visualDistanceTolerance");
    auto* angle = panel.findChild<QLineEdit*>("visualAngleTolerance");
    auto* apply = panel.findChild<QPushButton*>("applyVisualTuning");
    auto* restore = panel.findChild<QPushButton*>("restoreVisualTuning");
    auto* pathDistance = panel.findChild<QLineEdit*>("visualDistanceTolerancePath");
    auto* pathApply = panel.findChild<QPushButton*>("applyVisualTuningPath");
    ASSERT_TRUE(distance && angle && apply && restore && pathDistance && pathApply);
    pathDistance->setText("8");
    pathApply->click();
    EXPECT_DOUBLE_EQ(visual.tuning(VisualControlMode::Path).distanceToleranceMeters, .008);
    const auto initial = visual.tuning(VisualControlMode::Target);
    distance->setText("25");
    angle->setText("181");
    apply->click();
    EXPECT_EQ(visual.tuning(VisualControlMode::Target).distanceToleranceMeters, initial.distanceToleranceMeters);
    const auto* feedback = panel.findChild<QLabel*>("visualTuningStatus");
    ASSERT_NE(feedback, nullptr);
    EXPECT_TRUE(feedback->text().contains("180°"));
    angle->setText("15");
    distance->setText("101");
    apply->click();
    EXPECT_TRUE(feedback->text().contains("100 mm"));
    distance->setText("25");
    apply->click();
    ASSERT_TRUE(visual.setTarget(.020, 0, .20));
    ASSERT_TRUE(visual.start());
    visual.refresh();
    EXPECT_FALSE(visual.running());
    EXPECT_TRUE(visual.description().contains("Arrived"));
    restore->click();
    EXPECT_DOUBLE_EQ(visual.tuning(VisualControlMode::Path).distanceToleranceMeters, .008);
    run();
}

TEST_F(LiveVisualControlTest, BenchTuningCanDisableAndRestoreTheInPlaceMinimum)
{
    auto settings = simulationVisualSettings();
    settings.loop.linearVelocityMinimum = LinearVelocityMinimum{.01, .06};
    settings.loop.inPlaceAngularMinimumRadiansPerSecond = 2.5;
    transport.limits = RobotMotionLimits{.2, 5.0, 200ms};
    LiveVisualController bench{desktop, world, robots, settings, {}, [&] { return now; }};
    bench.setInput("camera-a", true);
    auto batch = std::make_shared<MetricObservationBatch>();
    batch->status = MetricObservationStatus::Valid;
    batch->measurements.push_back({RobotId{1}, {}, now, sequence, 20, {}});
    bench.receiveMeasurements(batch);
    ASSERT_TRUE(bench.setTarget(0, 0, .8));
    ASSERT_TRUE(bench.start());
    ASSERT_TRUE(bench.lastCycle()->bounded);
    EXPECT_DOUBLE_EQ(bench.lastCycle()->bounded->angularRadiansPerSecond, 2.5);
    bench.pause();

    VisualControlPanel panel{bench};
    auto* linear = panel.findChild<QLineEdit*>("visualBenchLinearMinimum");
    auto* angular = panel.findChild<QLineEdit*>("visualBenchAngularMinimum");
    auto* apply = panel.findChild<QPushButton*>("applyVisualTuning");
    auto* restore = panel.findChild<QPushButton*>("restoreVisualTuning");
    ASSERT_TRUE(linear && angular && apply && restore);
    EXPECT_EQ(linear->text(), QStringLiteral("0.06"));
    EXPECT_EQ(angular->text(), QStringLiteral("2.5"));
    angular->setText("0");
    apply->click();
    ASSERT_TRUE(bench.start());
    ASSERT_TRUE(bench.lastCycle()->bounded);
    EXPECT_NEAR(bench.lastCycle()->bounded->angularRadiansPerSecond, 1.6, 1e-12);
    bench.pause();
    restore->click();
    ASSERT_TRUE(bench.start());
    ASSERT_TRUE(bench.lastCycle()->bounded);
    EXPECT_DOUBLE_EQ(bench.lastCycle()->bounded->angularRadiansPerSecond, 2.5);
}

TEST_F(LiveVisualControlTest, FollowPathRunsWithoutAPointTargetAndStopsOnTrackingLossOrArrival)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    ASSERT_FALSE(visual.targetPose());

    VisualControlPanel panel{visual};
    panel.resize(620, 900);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* follow = panel.findChild<QPushButton*>("followVisualPath");
    auto* pause = panel.findChild<QPushButton*>("pauseVisualControl");
    auto* cancel = panel.findChild<QPushButton*>("cancelVisualControl");
    ASSERT_NE(cancel, nullptr);
    auto* start = panel.findChild<QPushButton*>("startVisualControl");
    auto* tuning = panel.findChild<QToolButton*>("visualTuningToggle");
    auto* lookahead = panel.findChild<QLineEdit*>("visualLookaheadPath");
    auto* apply = panel.findChild<QPushButton*>("applyVisualTuningPath");
    ASSERT_TRUE(overlay && follow && pause && start && tuning && lookahead && apply);
    tuning->click();
    auto* modes = panel.findChild<QTabWidget*>("visualTuningModes");
    ASSERT_NE(modes, nullptr);
    modes->setCurrentIndex(1);
    auto* pathCap = panel.findChild<QLineEdit*>("visualLinearCapPath");
    ASSERT_NE(pathCap, nullptr);
    auto* pathDistance = panel.findChild<QLineEdit*>("visualDistanceTolerancePath");
    ASSERT_NE(pathDistance, nullptr);
    pathDistance->setText("20");
    pathCap->setText("0.015");
    lookahead->setText("0.03");
    apply->click();
    auto target = visual.tuning(VisualControlMode::Target);
    target.distanceToleranceMeters = .002;
    ASSERT_TRUE(visual.applyTuning(target, VisualControlMode::Target).isEmpty());
    tuning->click();
    panel.presentPreview("camera-a", debugPreview(PixelFormat::Gray8,
        profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();

    // Tracking can publish a newer sample before the corrected preview arrives.
    now += 20ms;
    sample(0, 0);
    auto* draw = panel.findChild<QPushButton*>("pathEditorBegin");
    ASSERT_TRUE(draw);
    EXPECT_TRUE(draw->isEnabled());

    const auto commandCount = transport.commands.size();
    EXPECT_FALSE(follow->isEnabled());
    ASSERT_TRUE(panel.beginPathEditing());
    for (const auto point : {WorldPoint2D{Meters{.10}, Meters{.05}}, WorldPoint2D{Meters{.25}, Meters{.12}}}) {
        const auto pixel = rawPixelForWorld(profile, point);
        ASSERT_TRUE(pixel);
        clickRawPixel(overlay, *pixel);
    }
    EXPECT_FALSE(follow->isEnabled());
    ASSERT_TRUE(panel.finishPathEditing());
    EXPECT_EQ(transport.commands.size(), commandCount);
    ASSERT_TRUE(follow->isEnabled());
    EXPECT_FALSE(start->isEnabled());
    follow->click();
    ASSERT_TRUE(visual.followingPath());
    ASSERT_TRUE(visual.lastCycle()->requested);
    EXPECT_GT(visual.lastCycle()->requested->linearMetersPerSecond, 0.0);
    EXPECT_GT(visual.lastCycle()->requested->angularRadiansPerSecond, 0.0);
    EXPECT_LE(visual.lastCycle()->requested->linearMetersPerSecond, .015);
    EXPECT_TRUE(visual.description().contains("Approaching the first waypoint"));
    EXPECT_FALSE(follow->isEnabled());

    ASSERT_TRUE(cancel->isEnabled());
    EXPECT_EQ(cancel->text(), "Cancel path");
    cancel->click();
    EXPECT_FALSE(visual.running());
    EXPECT_TRUE(visual.description().contains("Path cancelled"));
    EXPECT_FALSE(cancel->isEnabled());
    EXPECT_EQ(panel.finishedPath().size(), 2U);
    ASSERT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    ASSERT_TRUE(follow->isEnabled());
    follow->click();
    ASSERT_TRUE(visual.followingPath());

    pause->click();
    EXPECT_FALSE(visual.running());
    ASSERT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    ASSERT_TRUE(follow->isEnabled());
    follow->click();
    ASSERT_TRUE(visual.followingPath());
    now += 250ms;
    visual.refresh();
    EXPECT_FALSE(visual.running());
    EXPECT_FALSE(follow->isEnabled());
    ASSERT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    const auto afterStop = transport.commands.size();
    now += 1ms;
    sample(0, 0);
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(transport.commands.size(), afterStop);
    EXPECT_EQ(panel.finishedPath().size(), 2U);

    panel.presentPreview("camera-a", debugPreview(PixelFormat::Gray8,
        profile.intrinsics.width, profile.intrinsics.height, now));
    ASSERT_TRUE(follow->isEnabled());
    follow->click();
    ASSERT_TRUE(visual.followingPath());
    for (int step = 0; step < 20; ++step) {
        now += 50ms;
        sample(.10, .05);
    }
    ASSERT_TRUE(visual.followingPath());
    EXPECT_TRUE(visual.description().contains("Path progress"));
    ASSERT_TRUE(visual.pathAimPoint());
    EXPECT_NEAR(std::hypot(visual.pathAimPoint()->x.value - .10, visual.pathAimPoint()->y.value - .05), .03, 1e-5);
    for (int step = 0; step < 25 && visual.running(); ++step) {
        now += 50ms;
        sample(.235, .12, 1.2); // 15 mm from the endpoint, inside only the path tolerance.
    }
    EXPECT_FALSE(visual.running());
    EXPECT_TRUE(visual.description().contains("Path complete"));
    ASSERT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    ASSERT_GE(transport.commands.size(), 2U);
    const auto* terminal = std::get_if<VelocityCommand>(&transport.commands[transport.commands.size() - 2].second.payload);
    ASSERT_TRUE(terminal);
    EXPECT_DOUBLE_EQ(terminal->linearMetersPerSecond, 0.0);
    EXPECT_DOUBLE_EQ(terminal->angularRadiansPerSecond, 0.0);
}

TEST_F(LiveVisualControlTest, PathGeometryAndRawOverlayProjectionSurviveResize)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);

    VisualControlPanel panel{visual};
    panel.resize(430, 900);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* begin = panel.findChild<QPushButton*>("pathEditorBegin");
    ASSERT_TRUE(overlay && begin);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    begin->click();
    ASSERT_TRUE(panel.pathEditing());

    const WorldPoint2D first{Meters{0.2475}, Meters{0.3125}};
    const WorldPoint2D second{Meters{0.7125}, Meters{0.4875}};
    const auto firstRaw = rawPixelForWorld(profile, first);
    const auto secondRaw = rawPixelForWorld(profile, second);
    ASSERT_TRUE(firstRaw && secondRaw);
    const auto commandCount = transport.commands.size();

    for (const auto& [size, point] : std::array<std::pair<QSize, ImageCorner>, 2>{
             std::pair{QSize{430, 900}, *firstRaw}, std::pair{QSize{1000, 600}, *secondRaw}}) {
        panel.resize(size);
        QApplication::processEvents();
        const auto imageRect = overlay->imageRect();
        ASSERT_FALSE(imageRect.isEmpty());
        EXPECT_NEAR(imageRect.width(), overlay->width(), 1);
        EXPECT_NEAR(imageRect.height(), overlay->height(), 1);

        clickRawPixel(overlay, point);
        const auto expected = point.u == firstRaw->u ? first : second;
        ASSERT_EQ(panel.draftPath().size(), point.u == firstRaw->u ? 1U : 2U);
        EXPECT_NEAR(panel.draftPath().points().back().x.value, expected.x.value, 1e-6);
        EXPECT_NEAR(panel.draftPath().points().back().y.value, expected.y.value, 1e-6);

        QImage rendered(overlay->size(), QImage::Format_ARGB32);
        rendered.fill(Qt::transparent);
        overlay->render(&rendered);
        const auto mappedPoint = overlay->imageToView({point.u, point.v}).toPoint();
        EXPECT_EQ(rendered.pixelColor(mappedPoint), QColor(255, 40, 220));
    }

    ASSERT_EQ(panel.draftPath().size(), 2U);
    EXPECT_NEAR(panel.draftPath().points()[0].x.value, first.x.value, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[0].y.value, first.y.value, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[1].x.value, second.x.value, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[1].y.value, second.y.value, 1e-6);
    EXPECT_EQ(transport.commands.size(), commandCount);
}

TEST_F(LiveVisualControlTest, EmbeddedPreviewHeightFollowsWindowWidthAndFrameAspectInScrollArea)
{
    QScrollArea scroll;
    scroll.setWidgetResizable(true);
    auto* panel = new VisualControlPanel(visual);
    scroll.setWidget(panel);
    auto* overlay = panel->findChild<VisionOverlay*>("visionOverlay");
    ASSERT_TRUE(overlay);
    scroll.resize(740, 460);
    scroll.show();

    const auto showFrame = [&](int width, int height) {
        panel->presentPreview(QStringLiteral("camera-a"), debugPreview(PixelFormat::Gray8, width, height, now));
        QApplication::processEvents();
        EXPECT_NEAR(overlay->height(), static_cast<double>(overlay->width()) * height / width, 0.5);
    };
    showFrame(640, 480);
    const int narrowHeight = overlay->height();
    scroll.resize(1100, 460);
    QApplication::processEvents();
    EXPECT_GT(overlay->height(), narrowHeight);
    EXPECT_NEAR(overlay->height(), overlay->width() * 0.75, 0.5);
    const int standardHeight = overlay->height();
    showFrame(640, 360);
    EXPECT_LT(overlay->height(), standardHeight);
    showFrame(480, 640);
    EXPECT_GT(overlay->height(), standardHeight);
}

TEST_F(LiveVisualControlTest, WorkspacePreviewStaysInTheSameWindowAndChangesToolsWithContext)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    QWidget window;
    auto* layout = new QHBoxLayout(&window);
    auto* controls = new VisualControlPanel(visual, &window);
    auto* preview = controls->takePreviewPanel();
    layout->addWidget(controls);
    layout->addWidget(preview, 1);
    window.resize(980, 620);
    window.show();
    controls->presentPreview("camera-a", debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();

    ASSERT_TRUE(preview->isVisible());
    EXPECT_EQ(controls->previewView()->window(), &window);
    EXPECT_EQ(controls->findChild<VisionOverlay*>(), nullptr);
    auto* expand = preview->findChild<QPushButton*>("controlPreviewFullScreen");
    auto* draw = preview->findChild<QPushButton*>("pathEditorBegin");
    ASSERT_TRUE(expand && draw);
    EXPECT_FALSE(expand->isVisible());
    expand->click();
    EXPECT_EQ(window.findChild<QDialog*>("controlPreviewFullScreenWindow"), nullptr);
    EXPECT_TRUE(draw->isVisible());
    EXPECT_TRUE(draw->isEnabled());
    EXPECT_NEAR(controls->previewView()->imageRect().width() / controls->previewView()->imageRect().height(),
        static_cast<double>(profile.intrinsics.width) / profile.intrinsics.height, 1e-9);

    controls->setObstacleWorkspaceActive(true);
    EXPECT_FALSE(draw->isVisible());
    EXPECT_FALSE(controls->beginPathEditing());
    controls->setObstacleWorkspaceActive(false);
    EXPECT_TRUE(draw->isVisible());
    ASSERT_TRUE(controls->beginPathEditing());
    controls->setObstacleWorkspaceActive(true);
    auto* cancel = preview->findChild<QPushButton*>("pathEditorCancel");
    ASSERT_TRUE(cancel && cancel->isVisible() && cancel->isEnabled());
    cancel->click();
    EXPECT_FALSE(cancel->isVisible());
    EXPECT_FALSE(draw->isVisible());
}

TEST_F(LiveVisualControlTest, FullScreenPreviewKeepsAspectAndSharesSmoothedDragWithEmbeddedEditor)
{
    const auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    const auto commandCount = transport.commands.size();
    VisualControlPanel panel{visual};
    panel.resize(900, 600);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* fullScreen = panel.findChild<QPushButton*>("controlPreviewFullScreen");
    ASSERT_TRUE(overlay && fullScreen);
    EXPECT_FALSE(fullScreen->isEnabled());
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    ASSERT_TRUE(fullScreen->isEnabled());
    fullScreen->click();
    auto* dialog = panel.findChild<QDialog*>("controlPreviewFullScreenWindow");
    ASSERT_TRUE(dialog);
    QApplication::processEvents();
    EXPECT_TRUE(dialog->isFullScreen());
    EXPECT_EQ(dialog->findChild<VisionOverlay*>(), overlay);
    const auto imageRect = overlay->imageRect();
    ASSERT_FALSE(imageRect.isEmpty());
    EXPECT_NEAR(imageRect.width() / imageRect.height(),
        static_cast<double>(profile.intrinsics.width) / profile.intrinsics.height, 1e-9);

    const auto first = rawPixelForWorld(profile, {Meters{0.2}, Meters{0.2}});
    const auto middle = rawPixelForWorld(profile, {Meters{0.45}, Meters{0.5}});
    const auto end = rawPixelForWorld(profile, {Meters{0.7}, Meters{0.2}});
    ASSERT_TRUE(first && middle && end);
    ASSERT_TRUE(panel.beginPathEditing());
    if (imageRect.left() > 1.0 || imageRect.top() > 1.0) {
        const auto margin = imageRect.left() > 1.0
            ? QPointF{imageRect.left() / 2, imageRect.center().y()}
            : QPointF{imageRect.center().x(), imageRect.top() / 2};
        ASSERT_TRUE(overlay->rect().contains(margin.toPoint()));
        sendFractionalLeftClick(overlay, margin);
        EXPECT_TRUE(panel.draftPath().empty());
    }
    clickRawPixel(overlay, *first);
    const auto sendStrokeEvent = [overlay](QEvent::Type type, ImageCorner image,
                                         Qt::MouseButton button, Qt::MouseButtons held) {
        const auto local = overlay->imageToView({image.u, image.v});
        const auto global = overlay->mapToGlobal(local.toPoint());
        QMouseEvent event{type, local, QPointF{global}, button, held, Qt::NoModifier};
        QApplication::sendEvent(overlay, &event);
    };
    sendStrokeEvent(QEvent::MouseMove, *middle, Qt::NoButton, Qt::LeftButton);
    ASSERT_EQ(panel.draftPath().size(), 1U);
    sendStrokeEvent(QEvent::MouseButtonRelease, *end, Qt::LeftButton, Qt::NoButton);
    ASSERT_EQ(panel.draftPath().size(), 3U);
    EXPECT_NEAR(panel.draftPath().points()[1].x.value, 0.45, 1e-6);
    EXPECT_NEAR(panel.draftPath().points()[1].y.value, 0.35, 1e-6);
    EXPECT_NEAR(panel.draftPath().points().back().x.value, 0.7, 1e-6);
    EXPECT_NEAR(panel.draftPath().points().back().y.value, 0.2, 1e-6);

    QTest::keyClick(dialog, Qt::Key_Escape);
    EXPECT_EQ(fullScreen->text(), QStringLiteral("Full screen"));
    EXPECT_EQ(overlay->window(), &panel);
    QApplication::processEvents();
    EXPECT_NEAR(overlay->height(), static_cast<double>(overlay->width()) * profile.intrinsics.height
        / profile.intrinsics.width, 0.5);
    ASSERT_TRUE(panel.finishPathEditing());
    EXPECT_EQ(panel.finishedPath().size(), 3U);
    EXPECT_EQ(transport.commands.size(), commandCount);
}

TEST_F(LiveVisualControlTest, PathEditorRejectsStaleWrongSourceAndInvalidWorkspaceClicks)
{
    auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    VisualControlPanel panel{visual};
    panel.resize(900, 520);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* begin = panel.findChild<QPushButton*>("pathEditorBegin");
    ASSERT_TRUE(overlay && begin);
    const WorldPoint2D expected{Meters{0.45}, Meters{0.3}};
    const auto raw = rawPixelForWorld(profile, expected);
    ASSERT_TRUE(raw);
    const auto outsideWorkspace = OpenCvCalibrationUndistorter::distortPoint(
        {99.0, 700.0}, profile.intrinsics);
    ASSERT_TRUE(outsideWorkspace);
    const auto commandCount = transport.commands.size();

    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    begin->click();
    ASSERT_TRUE(panel.pathEditing());
    clickRawPixel(overlay, *outsideWorkspace);
    EXPECT_TRUE(panel.draftPath().empty());
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now - 1s));
    QApplication::processEvents();
    clickRawPixel(overlay, *raw);
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_TRUE(panel.pathEditing());

    panel.presentPreview(QStringLiteral("camera-b"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    EXPECT_FALSE(panel.pathEditing());
    EXPECT_TRUE(panel.draftPath().empty());
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    begin->click();
    ASSERT_TRUE(panel.pathEditing());
    panel.presentPreview(QStringLiteral("camera-b"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    clickRawPixel(overlay, *raw);
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_EQ(transport.commands.size(), commandCount);

    panel.cancelPathEditing();
    profile.homography.reset();
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    EXPECT_FALSE(panel.beginPathEditing());
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_EQ(transport.commands.size(), commandCount);
}

TEST_F(LiveVisualControlTest, PathEditingScopeChangeDiscardsDraftAndFinishedGeometry)
{
    auto profile = calibratedPathProfile();
    preparePathCalibration(*this, profile);
    VisualControlPanel panel{visual};
    panel.resize(900, 520);
    panel.show();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    auto* begin = panel.findChild<QPushButton*>("pathEditorBegin");
    ASSERT_TRUE(overlay && begin);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    const auto raw = rawPixelForWorld(profile, {Meters{0.5}, Meters{0.3}});
    ASSERT_TRUE(raw);
    begin->click();
    clickRawPixel(overlay, *raw);
    ASSERT_EQ(panel.draftPath().size(), 1U);
    ASSERT_TRUE(panel.finishPathEditing());
    ASSERT_EQ(panel.finishedPath().size(), 1U);

    auto changedProfile = profile;
    changedProfile.frameId = "table-B";
    desktop.setWorkspaceCalibration(changedProfile);
    visual.refresh();
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, changedProfile.intrinsics.width, changedProfile.intrinsics.height, now));
    EXPECT_FALSE(panel.pathEditing());
    EXPECT_TRUE(panel.draftPath().empty());
    EXPECT_TRUE(panel.finishedPath().empty());
}

TEST_F(LiveVisualControlTest, ImagePreviewMatchingLiveSourceStillRejectsDifferentProfileCamera)
{
    auto profile = test::homographyInput().profile;
    profile.intrinsics.sourceId = "camera-b";
    profile.homography = test::knownHomography();
    useIdentityPointUndistorter(visual);
    desktop.setWorkspaceCalibration(profile);
    visual.refresh();
    now += 1ms;
    sample(0, 0);

    VisualControlPanel panel{visual};
    panel.resize(760, 640);
    panel.show();
    QApplication::processEvents();
    auto* overlay = panel.findChild<VisionOverlay*>("visionOverlay");
    ASSERT_TRUE(overlay);
    panel.presentPreview(QStringLiteral("camera-a"), debugPreview(
        PixelFormat::Gray8, profile.intrinsics.width, profile.intrinsics.height, now));
    QApplication::processEvents();
    const auto click = overlay->imageToView({500.25, 400.25});
    sendFractionalLeftClick(overlay, click);

    EXPECT_FALSE(visual.targetPose());
    EXPECT_FALSE(visual.running());
    EXPECT_TRUE(transport.commands.empty());
}
TEST_F(LiveVisualControlTest, PauseStopsAndRetainsTargetUntilExplicitRestart)
{
    run();
    const auto submittedBeforePause = transport.commands.size();

    visual.pause();

    EXPECT_FALSE(visual.running());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Paused);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    EXPECT_TRUE(visual.description().contains("Target: x 1.000"));
    const auto submittedAfterPause = transport.commands.size();
    EXPECT_GT(submittedAfterPause, submittedBeforePause);

    now += 1ms;
    visual.refresh();
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(transport.commands.size(), submittedAfterPause);

    ASSERT_TRUE(visual.start());
    visual.refresh();
    ASSERT_TRUE(visual.running());
    ASSERT_TRUE(visual.lastCycle()->targetPose);
    EXPECT_DOUBLE_EQ(visual.lastCycle()->targetPose->x.value, 1.0);
    ASSERT_TRUE(visual.lastCycle()->error);
    EXPECT_DOUBLE_EQ(visual.lastCycle()->error->xMeters, 1.0);
}
TEST_F(LiveVisualControlTest, CancelStopsAndClearsTargetBeforeRestartCanBeAccepted)
{
    run();
    visual.cancel();

    EXPECT_FALSE(visual.running());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Paused);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    EXPECT_FALSE(visual.description().contains("Target:"));
    EXPECT_FALSE(visual.start());

    const auto submittedAfterCancel = transport.commands.size();
    visual.refresh();
    EXPECT_EQ(transport.commands.size(), submittedAfterCancel);

    ASSERT_TRUE(visual.setTarget(0.75, 0.5, 0.25));
    EXPECT_TRUE(visual.start());
    visual.refresh();
    ASSERT_TRUE(visual.running());
    ASSERT_TRUE(visual.lastCycle()->targetPose);
    EXPECT_DOUBLE_EQ(visual.lastCycle()->targetPose->x.value, 0.75);
    EXPECT_DOUBLE_EQ(visual.lastCycle()->targetPose->y.value, 0.5);
}
TEST_F(LiveVisualControlTest, ControllerFaultNeedsExplicitAcknowledgementBeforeRearm)
{
    VisualControlPanel panel{visual};
    auto* acknowledge = panel.findChild<QPushButton*>("acknowledgeVisualFault");
    ASSERT_TRUE(acknowledge);
    run();
    now -= 1ms;
    visual.refresh();
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Fault);
    auto tuning = visual.tuning(VisualControlMode::Target);
    tuning.maximumAngularRadiansPerSecond = .2;
    EXPECT_TRUE(visual.applyTuning(tuning, VisualControlMode::Target).isEmpty());
    EXPECT_FALSE(visual.start());
    EXPECT_FALSE(panel.findChild<QPushButton*>("startVisualControl")->isEnabled());
    EXPECT_FALSE(acknowledge->isEnabled());

    now = Timestamp{1s} + 1ms;
    sample(0, 0);
    EXPECT_TRUE(acknowledge->isEnabled());
    acknowledge->click();
    EXPECT_EQ(visual.operationalState(), ControlOperationalState::Ready);
    EXPECT_TRUE(visual.start());
}
TEST_F(LiveVisualControlTest, ArrivalSubmitsZeroThenStopAndDoesNotResume)
{
    ASSERT_TRUE(visual.setTarget(0, 0, 0));
    ASSERT_TRUE(visual.start()); visual.refresh();
    EXPECT_FALSE(visual.running());
    ASSERT_GE(transport.commands.size(), 2u);
    const auto& velocity = std::get<VelocityCommand>(transport.commands[transport.commands.size()-2].second.payload);
    EXPECT_DOUBLE_EQ(velocity.linearMetersPerSecond, 0); EXPECT_DOUBLE_EQ(velocity.angularRadiansPerSecond, 0);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    EXPECT_TRUE(visual.description().contains("Arrived"));
}
TEST_F(LiveVisualControlTest, HeadingArrivalUsesTheControllerExitTolerance)
{
    ASSERT_TRUE(visual.setTarget(0, 0, .2));
    ASSERT_TRUE(visual.start());
    ASSERT_TRUE(visual.running());
    now += LiveVisualSettings::period;
    // The fixture filters with alpha 0.25, yielding x=-0.014 m and heading=0.2 rad.
    sample(-.056, 0, .8);
    EXPECT_FALSE(visual.running());
    ASSERT_TRUE(std::holds_alternative<StopCommand>(transport.commands.back().second.payload));
    EXPECT_TRUE(visual.description().contains("Arrived"));
}
class BlockingSink final : public ILogSink {
public:
    std::promise<void> entered, release;
    std::shared_future<void> gate{release.get_future().share()};
    bool first{true}; std::size_t count{};
    void write(const LogRecord&) override { if (first) { first=false; entered.set_value(); gate.wait(); } ++count; }
};
TEST_F(LiveVisualControlTest, ExperimentRunExportsReconstructableJsonLinesAndConfiguration)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    Logger exportLogger;
    {
        ControlTraceWriter exportWriter{exportLogger.channel("experiment"),
            std::filesystem::path{directory.path().toStdString()}};
        {
            LiveVisualController recorded{desktop, world, robots, simulationVisualSettings(), {},
                [this] { return now; }, nullptr, &exportWriter};
            recorded.setInput("camera-a", true);
            auto metadata = std::make_shared<MetricObservationBatch>();
            metadata->status = MetricObservationStatus::Valid;
            metadata->measurements.push_back({RobotId{1}, {}, now, 1, 20, {}});
            recorded.receiveMeasurements(metadata);
            auto tuned = recorded.tuning(VisualControlMode::Target);
            tuned.distanceToleranceMeters = .002;
            ASSERT_TRUE(recorded.applyTuning(tuned, VisualControlMode::Target).isEmpty());
            ASSERT_TRUE(recorded.setTarget(1, 0, 0));
            ASSERT_TRUE(recorded.start());
            recorded.refresh();
            EXPECT_TRUE(recorded.description().contains("Experiment export"));
            recorded.stop();
        }
    }

    const auto files = QDir(directory.path()).entryList({QStringLiteral("*.jsonl")}, QDir::Files);
    ASSERT_EQ(files.size(), 1);
    QFile file(QDir(directory.path()).filePath(files.front()));
    ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    const auto lines = file.readAll().split('\n');
    ASSERT_GE(lines.size(), 4);
    const auto header = QJsonDocument::fromJson(lines[0]).object();
    EXPECT_EQ(header["type"].toString(), QStringLiteral("run_start"));
    EXPECT_EQ(header["schema_version"].toInt(), 1);
    EXPECT_EQ(header["coordinate_units"].toString(), QStringLiteral("metres; radians"));
    EXPECT_EQ(header["position_gain_per_s"].toDouble(), simulationVisualSettings().goal.positionGainPerSecond);
    EXPECT_DOUBLE_EQ(header["position_exit_tolerance_m"].toDouble(), .004);
    EXPECT_EQ(header["target_x_m"].toDouble(), 1.0);
    const auto sample = QJsonDocument::fromJson(lines[1]).object();
    EXPECT_EQ(sample["type"].toString(), QStringLiteral("sample"));
    EXPECT_EQ(sample["pose_x_m"].toDouble(), 0.0);
    EXPECT_EQ(sample["target_x_m"].toDouble(), 1.0);
    EXPECT_EQ(sample["error_distance_m"].toDouble(), 1.0);
    EXPECT_TRUE(sample.contains("tracking_age_ns"));
    EXPECT_TRUE(sample.contains("tracking_confidence"));
    EXPECT_TRUE(sample.contains("measurement_quality"));
    EXPECT_TRUE(sample.contains("raw_pose_x_m"));
    EXPECT_EQ(sample["frame_id"].toString(), QStringLiteral("metric-frame"));
    EXPECT_TRUE(sample.contains("operational_state"));
    EXPECT_TRUE(sample.contains("skipped_periods"));
    EXPECT_TRUE(sample.contains("control_time_ns"));
    EXPECT_TRUE(sample.contains("submission_time_ns"));
    const auto footer = QJsonDocument::fromJson(lines[lines.size() - 2]).object();
    EXPECT_EQ(footer["type"].toString(), QStringLiteral("run_end"));
    EXPECT_EQ(footer["reason"].toString(), QStringLiteral("operator_stop"));
    EXPECT_TRUE(footer["queue_complete"].toBool());
    EXPECT_EQ(footer["dropped_samples"].toString(), QStringLiteral("0"));
}

TEST_F(LiveVisualControlTest, EmergencyStopRunExportRecordsLatchedStateAndReason)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    Logger exportLogger;
    {
        ControlTraceWriter exportWriter{exportLogger.channel("experiment"),
            std::filesystem::path{directory.path().toStdString()}};
        {
            LiveVisualController recorded{desktop, world, robots, simulationVisualSettings(), {},
                [this] { return now; }, nullptr, &exportWriter};
            recorded.setInput("camera-a", true);
            auto metadata = std::make_shared<MetricObservationBatch>();
            metadata->status = MetricObservationStatus::Valid;
            metadata->measurements.push_back({RobotId{1}, {}, now, 1, 20, {}});
            recorded.receiveMeasurements(metadata);
            ASSERT_TRUE(recorded.setTarget(1, 0, 0));
            ASSERT_TRUE(recorded.start());
            desktop.emergencyStop();
            EXPECT_FALSE(recorded.running());
        }
    }

    const auto files = QDir(directory.path()).entryList({QStringLiteral("*.jsonl")}, QDir::Files);
    ASSERT_EQ(files.size(), 1);
    QFile file(QDir(directory.path()).filePath(files.front()));
    ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    const auto lines = file.readAll().split('\n');
    ASSERT_GE(lines.size(), 3);
    const auto footer = QJsonDocument::fromJson(lines[lines.size() - 2]).object();
    EXPECT_EQ(footer["type"].toString(), QStringLiteral("run_end"));
    EXPECT_EQ(footer["final_state"].toString(), QStringLiteral("ESTOP"));
    EXPECT_EQ(footer["reason"].toString(), QStringLiteral("emergency_stop"));
}

TEST_F(LiveVisualControlTest, ManualTakeoverRunExportRecordsTheInterruptionCause)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    Logger exportLogger;
    {
        ControlTraceWriter exportWriter{exportLogger.channel("experiment"),
            std::filesystem::path{directory.path().toStdString()}};
        {
            LiveVisualController recorded{desktop, world, robots, simulationVisualSettings(), {},
                [this] { return now; }, nullptr, &exportWriter};
            recorded.setInput("camera-a", true);
            auto metadata = std::make_shared<MetricObservationBatch>();
            metadata->status = MetricObservationStatus::Valid;
            metadata->measurements.push_back({RobotId{1}, {}, now, 1, 20, {}});
            recorded.receiveMeasurements(metadata);
            ASSERT_TRUE(recorded.setTarget(1, 0, 0));
            ASSERT_TRUE(recorded.start());
            desktop.beginManualDrive(-.05, 0);
            EXPECT_FALSE(recorded.running());
        }
    }
    const auto files = QDir(directory.path()).entryList({QStringLiteral("*.jsonl")}, QDir::Files);
    ASSERT_EQ(files.size(), 1);
    QFile file(QDir(directory.path()).filePath(files.front()));
    ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    const auto lines = file.readAll().split('\n');
    ASSERT_GE(lines.size(), 3);
    const auto footer = QJsonDocument::fromJson(lines[lines.size() - 2]).object();
    EXPECT_EQ(footer["reason"].toString(), QStringLiteral("manual_takeover"));
    EXPECT_EQ(footer["final_state"].toString(), QStringLiteral("PAUSED"));
}

TEST_F(LiveVisualControlTest, FailedRunExportIsVisibleAndDoesNotShowAUsablePath)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    QFile blocker(QDir(directory.path()).filePath(QStringLiteral("not-a-directory")));
    ASSERT_TRUE(blocker.open(QIODevice::WriteOnly));
    blocker.close();
    Logger exportLogger;
    {
        ControlTraceWriter exportWriter{exportLogger.channel("experiment"),
            std::filesystem::path{blocker.fileName().toStdString()}};
        LiveVisualController recorded{desktop, world, robots, simulationVisualSettings(), {},
            [this] { return now; }, nullptr, &exportWriter};
        recorded.setInput("camera-a", true);
        auto metadata = std::make_shared<MetricObservationBatch>();
        metadata->status = MetricObservationStatus::Valid;
        metadata->measurements.push_back({RobotId{1}, {}, now, 1, 20, {}});
        recorded.receiveMeasurements(metadata);
        ASSERT_TRUE(recorded.setTarget(1, 0, 0));
        ASSERT_TRUE(recorded.start());
        QTRY_VERIFY(recorded.description().contains("Experiment export failed"));
        EXPECT_FALSE(recorded.description().contains(blocker.fileName()));
        recorded.stop();
    }
}

TEST(LiveVisualSimulationTest, AcceptedMetricFeedbackMovesSimulationThenStaleDataStopsIt)
{
    Timestamp now{1s};
    Logger logger;
    WorldModel world;
    SimulationTransport transport;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, logger.channel("desktop")};
    desktop.initialize(now);
    ASSERT_TRUE(robots.connect(RobotId{1})); transport.advanceTo(now);
    world.setWorkspaceFrame(WorkspaceBounds{Meters{2}, Meters{2}}, "metric-frame");
    RobotTracker tracker{world, {250ms, 1s}};
    LiveVisualController visual{desktop, world, robots, simulationVisualSettings(), {}, [&] { return now; }};
    visual.setInput("synthetic-camera", true);
    auto batch = std::make_shared<MetricObservationBatch>();
    batch->status = MetricObservationStatus::Valid;
    batch->measurements.push_back({RobotId{1}, {}, now, 1, 20, {}});
    visual.receiveMeasurements(ingestMetricBatch(tracker, batch, now));
    ASSERT_TRUE(visual.setTarget(1, 0, 0)); ASSERT_TRUE(visual.start()); visual.refresh(); transport.advanceTo(now);
    ASSERT_TRUE(transport.lastSentCommand(RobotId{1}));
    EXPECT_GT(std::get<VelocityCommand>(transport.lastSentCommand(RobotId{1})->payload).linearMetersPerSecond, 0);
    EXPECT_EQ(transport.robotStatus(RobotId{1})->state, SimulationRobotState::Moving);
    now += 250ms; visual.refresh(); transport.advanceTo(now);
    EXPECT_FALSE(visual.running());
    EXPECT_EQ(transport.robotStatus(RobotId{1})->state, SimulationRobotState::Idle);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.lastSentCommand(RobotId{1})->payload));
    now += 1ms; batch->measurements[0].capturedAt=now; batch->measurements[0].frameSequence=2;
    visual.receiveMeasurements(ingestMetricBatch(tracker, batch, now));
    EXPECT_FALSE(visual.running());
}
TEST(ControlTraceWriterTest, RunFooterSlotSurvivesSamplePressureAndExportIsJsonLines)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    Logger logger;
    auto sink = std::make_shared<BlockingSink>();
    logger.addSink(sink);
    std::filesystem::path outputPath;
    {
        ControlTraceWriter writer{logger.channel("trace"), std::filesystem::path{directory.path().toStdString()}};
        const auto path = writer.beginRun("bounded.jsonl", R"({"type":"run_start"})");
        ASSERT_TRUE(path);
        outputPath = *path;
        EXPECT_TRUE(writer.enqueue(R"({"type":"sample","index":0})"));
        const auto status = sink->entered.get_future().wait_for(2s);
        if (status != std::future_status::ready) {
            sink->release.set_value();
            FAIL() << "Worker did not enter sink";
        }
        for (std::size_t i=0; i<ControlTraceWriter::capacity-2; ++i)
            EXPECT_TRUE(writer.enqueueSample(R"({"type":"sample","index":1})"));
        EXPECT_FALSE(writer.enqueueSample(R"({"type":"sample","index":"overflow"})"));
        EXPECT_EQ(writer.dropped(), 1u);
        EXPECT_TRUE(writer.finishRun(R"({"type":"run_end","queue_complete":false})"));
        sink->release.set_value();
    }
    std::ifstream exported(outputPath);
    ASSERT_TRUE(exported.is_open());
    std::string line;
    std::size_t lines{};
    while (std::getline(exported, line)) {
        EXPECT_TRUE(QJsonDocument::fromJson(QByteArray::fromStdString(line)).isObject());
        ++lines;
    }
    EXPECT_EQ(lines, ControlTraceWriter::capacity);
}

TEST(ControlTraceWriterTest, BlockedSinkCannotBlockProducerAndQueueAndBytesAreBounded)
{
    Logger logger; auto sink = std::make_shared<BlockingSink>(); logger.addSink(sink);
    {
        ControlTraceWriter writer{logger.channel("trace")};
        EXPECT_TRUE(writer.enqueue("first"));
        const auto status = sink->entered.get_future().wait_for(2s);
        if (status != std::future_status::ready) { sink->release.set_value(); FAIL() << "Worker did not enter sink"; }
        for (std::size_t i=0; i<ControlTraceWriter::capacity; ++i) EXPECT_TRUE(writer.enqueue("queued"));
        EXPECT_FALSE(writer.enqueue("overflow"));
        EXPECT_FALSE(writer.enqueue(std::string(ControlTraceWriter::maximumLineBytes+1, 'x')));
        EXPECT_EQ(writer.dropped(), 2u);
        sink->release.set_value();
    }
    EXPECT_EQ(sink->count, ControlTraceWriter::capacity+1);
}
} // namespace
