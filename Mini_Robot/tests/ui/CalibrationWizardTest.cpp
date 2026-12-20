#include "ui/WorkspaceDialog.hpp"
#include "app/CalibrationController.hpp"
#include "calibration/QtCalibrationProfileStore.hpp"
#include "app/DesktopController.hpp"
#include "ui/CalibrationWizard.hpp"
#include "ui/CalibrationImageView.hpp"
#include "ui/MainWindow.hpp"
#include "ui/WorkspaceCalibrationDialog.hpp"
#include "app/WorkspaceCalibrationController.hpp"
#include "calibration/OpenCvWorkspaceHomographySolver.hpp"
#include "calibration/QtWorkspaceProfileStore.hpp"
#include "infrastructure/logging/Logger.hpp"
#include "simulation/SimulationTransport.hpp"
#include "ManualBackends.hpp"
#include "../calibration/CaptureFixtures.hpp"
#include "../calibration/IntrinsicFixtures.hpp"
#include "../calibration/HomographyFixtures.hpp"
#include "../calibration/ReferenceFixtures.hpp"

#include <QApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QTemporaryDir>
#include <QElapsedTimer>
#include <QLabel>
#include <QLineEdit>
#include <QTabBar>
#include <QTabWidget>
#include <QTest>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QImage>
#include <QPixmap>
#include <QPushButton>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <QScrollArea>
#include <QScrollBar>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <optional>

namespace {
using namespace micro_robot;
using namespace micro_robot::test;
using namespace std::chrono_literals;

bool processUntil(const std::function<bool()>& predicate)
{
    QElapsedTimer timer;
    timer.start();
    while (!predicate() && timer.elapsed() < 5000) {
        QApplication::processEvents();
        QThread::yieldCurrentThread();
    }
    return predicate();
}
QMessageBox* visibleCalibrationConfirmation()
{
    if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) return box;
    for (auto* window : QApplication::topLevelWidgets()) {
        for (auto* box : window->findChildren<QMessageBox*>()) {
            if (box->isVisible()) return box;
        }
    }
    return nullptr;
}

template<typename Action>
void answerCalibrationWarning(Action action, QMessageBox::StandardButton answer = QMessageBox::Ok,
                              const QString& expectedText = {})
{
    bool handled = false;
    QTimer timer;
    timer.setSingleShot(true);
    QObject::connect(&timer, &QTimer::timeout, &timer, [&] {
        auto* box = visibleCalibrationConfirmation();
        if (!box) return;
        EXPECT_EQ(box->icon(), QMessageBox::Warning);
        if (!expectedText.isEmpty()) {
            EXPECT_TRUE(box->text().contains(expectedText)) << box->text().toStdString();
        }
        if (auto* button = box->button(answer)) {
            handled = true;
            button->click();
        } else {
            box->reject();
        }
    });
    timer.start(0);
    action();
    EXPECT_TRUE(handled) << "Expected a calibration confirmation";
}
class DeterministicDetector final : public ICalibrationDetector {
public:
    CalibrationDetection detect(const Frame& frame, const CalibrationTarget&) override
    {
        onWorker = QThread::currentThread() != QApplication::instance()->thread();
        ++calls;
        if (gate.valid()) gate.wait();
        if (throws) throw std::runtime_error("Synthetic detector failure");
        if (missing) return {};
        auto result = captureDetection(250 + (frame.sequence % 3) * 250, 400, 40,
            distinctFourth && frame.sequence == 4 ? 0.4 : 0.0);
        if (blurry) result.sharpness = 0;
        return result;
    }
    bool throws{};
    bool blurry{};
    bool distinctFourth{};
    bool missing{};
    std::shared_future<void> gate;
    std::atomic<int> calls{};
    std::atomic<bool> onWorker{};
};
class DeterministicSolver final : public IIntrinsicCalibrationSolver {
public:
    IntrinsicCalibrationOutcome solve(const IntrinsicCalibrationInput& input,
                                      const IntrinsicCalibrationConfig&) override
    {
        onWorker = QThread::currentThread() != QApplication::instance()->thread();
        ++calls;
        if (gate.valid()) gate.wait();
        if (throws) throw std::runtime_error("Synthetic solver failure");
        if (fails) return {{}, "Synthetic invalid observations"};
        auto result = validIntrinsicCalibration();
        result.sourceId = input.sourceId;
        result.width = input.width;
        result.height = input.height;
        result.perViewErrors.clear();
        for (const auto& view : input.observations)
            result.perViewErrors.push_back({view.frameSequence, view.corners.size(), rms});
        result.rmsPixels = rms;
        if (invalid) result.cameraMatrix[0] = -1;
        if (wrongCamera) result.sourceId = "wrong-camera";
        return {std::move(result), {}};
    }
    std::shared_future<void> gate;
    std::atomic<int> calls{};
    std::atomic<bool> onWorker{};
    double rms{0.5};
    bool fails{}, throws{}, invalid{}, wrongCamera{};
};
CalibrationCaptureConfig uiConfig()
{
    CalibrationCaptureConfig config;
    config.minimumViews = 3;
    config.minimumLocationCells = 1;
    config.minimumScaleSpread = config.minimumAngleSpreadRadians = 0;
    return config;
}
class DeterministicUndistorter final : public ICalibrationUndistorter {
public:
    UndistortedPreviewOutcome undistort(const Frame& input, const IntrinsicCalibration&) override
    {
        onWorker = QThread::currentThread() != QApplication::instance()->thread();
        ++calls;
        if (gate.valid()) gate.wait();
        if (fails) throw std::runtime_error("Synthetic remap failure");
        auto result = std::make_shared<Frame>(input);
        auto pixels = std::make_shared<std::vector<std::byte>>(*input.pixels);
        (*pixels)[0] = std::byte{127};
        result->pixels = pixels;
        return {result, {}};
    }
    std::shared_future<void> gate;
    std::atomic<int> calls{};
    std::atomic<bool> onWorker{};
    bool fails{};
};
class ControlledProfileStore final : public ICalibrationProfileStore {
public:
    ProfileLoadOutcome load(std::string_view id, std::uint32_t width, std::uint32_t height) override
    {
        ++calls;
        onWorker = QThread::currentThread() != QApplication::instance()->thread();
        if (gate.valid()) gate.wait();
        if (throws) throw std::runtime_error("Synthetic read error");
        auto c = validIntrinsicCalibration();
        c.sourceId = wrongCamera ? "wrong-camera" : std::string{id};
        c.width = width; c.height = height;
        return {ProfileLoadState::Loaded, c, {}};
    }
    std::string save(const IntrinsicCalibration&) override { return "Synthetic write error"; }
    std::shared_future<void> gate;
    std::atomic<int> calls{};
    std::atomic<bool> onWorker{};
    bool wrongCamera{}, throws{};
};
struct CaptureFixture {
    Logger logger;
    DeterministicDetector* detector{};
    DeterministicSolver* solver{};
    DeterministicUndistorter* undistorter{};
    std::unique_ptr<CalibrationController> controller;
    std::unique_ptr<CalibrationWizard> wizard;
    explicit CaptureFixture(IntrinsicCalibrationConfig intrinsicConfig = {}, QString profileDirectory = {},
                            std::unique_ptr<ICalibrationProfileStore> storeOverride = {},
                            std::unique_ptr<ICalibrationCornerTracker> trackerOverride = {},
                            std::function<Timestamp()> clock = [] { return MonotonicClock::now(); },
                            CalibrationReviewFrameFactory prepare = prepareCalibrationReviewFrame)
    {
        auto implementation = std::make_unique<DeterministicDetector>();
        detector = implementation.get();
        auto solverImplementation = std::make_unique<DeterministicSolver>();
        solver = solverImplementation.get();
        controller = std::make_unique<CalibrationController>(std::move(implementation),
            std::move(solverImplementation),
            logger.channel("calibration"), uiConfig(), intrinsicConfig, nullptr, std::move(clock), std::move(prepare));
        if (!profileDirectory.isEmpty() || storeOverride) {
            auto remapper = std::make_unique<DeterministicUndistorter>();
            undistorter = remapper.get();
            if (!storeOverride) storeOverride = std::make_unique<QtCalibrationProfileStore>(profileDirectory);
            controller->setProfileServices(std::move(storeOverride), std::move(remapper));
        }
        if (trackerOverride) controller->setLiveTracker(std::move(trackerOverride));
        wizard = std::make_unique<CalibrationWizard>(*controller);
        controller->setInput(QStringLiteral("camera-a"), true, true);
    }
    ~CaptureFixture()
    {
        controller->shutdown();
        (void)processUntil([&] { return controller->isStopped(); });
    }
    void frame(std::uint64_t sequence, std::uint32_t width = 1000)
    {
        auto input = std::make_shared<Frame>(*captureFrame(sequence, width));
        input->capturedAt = MonotonicClock::now();
        controller->receiveFrame(input);
    }
    QPushButton* button(const char* name) { return wizard->findChild<QPushButton*>(QString::fromLatin1(name)); }
    void capture(std::uint64_t sequence)
    {
        frame(sequence);
        controller->showLive();
        ASSERT_TRUE(processUntil([&] { return !controller->profileBusy(); }));
        button("calibrationCapture")->click();
        ASSERT_TRUE(processUntil([&] { return !controller->busy(); }));
    }
};
TEST(CalibrationProfileUiTest, UnidentifiedCameraCannotReloadOrSaveButCanCalibrateInSession)
{
    auto store = std::make_unique<ControlledProfileStore>();
    auto* observed = store.get();
    CaptureFixture f{{}, {}, std::move(store)};
    f.controller->setInput("/dev/video0", true, false);
    f.frame(1); QApplication::processEvents();
    f.controller->reloadProfile();
    EXPECT_EQ(observed->calls, 0);
    EXPECT_FALSE(f.controller->canReloadProfile());
    f.controller->restart();
    f.capture(1); f.capture(2); f.capture(3);
    f.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_TRUE(f.controller->result());
    EXPECT_FALSE(f.controller->canSaveProfile());
    EXPECT_TRUE(f.controller->canUndistort());
    f.controller->setInput("v4l2-usb:camera-a", true, true);
    f.frame(4);
    ASSERT_TRUE(processUntil([&] { return !f.controller->profileBusy(); }));
    ASSERT_TRUE(f.controller->profile());
    EXPECT_EQ(f.controller->profile()->sourceId, "v4l2-usb:camera-a");
    f.controller->setInput("v4l2-usb:camera-b", true, true);
    EXPECT_FALSE(f.controller->profile());
    f.frame(5);
    ASSERT_TRUE(processUntil([&] { return !f.controller->profileBusy(); }));
    ASSERT_TRUE(f.controller->profile());
    EXPECT_EQ(f.controller->profile()->sourceId, "v4l2-usb:camera-b");
}
TEST(CalibrationWizardTest, RemovingSolvedViewKeepsOtherCapturesAndRequiresRecalculation)
{
    QTemporaryDir directory;
    CaptureFixture f{{}, directory.path()};
    f.controller->restart();
    f.detector->distinctFourth = true;
    f.capture(1); f.capture(2); f.capture(3); f.capture(4);
    f.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_TRUE(f.controller->result());
    ASSERT_TRUE(f.controller->canSaveProfile());
    EXPECT_TRUE(f.button("calibrationRemove")->isEnabled());
    const auto keptFrame = f.controller->session().views()[1].frame;
    auto* views = f.wizard->findChild<QComboBox*>("calibrationViews");
    ASSERT_NE(views, nullptr);
    views->setCurrentIndex(0);
    QTimer::singleShot(0, [] {
        auto* warning = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        ASSERT_NE(warning, nullptr);
        EXPECT_TRUE(warning->text().contains("1 captured view"));
        EXPECT_TRUE(warning->text().contains("dependent calibrations"));
        warning->button(QMessageBox::Cancel)->click();
    });
    f.button("calibrationRemove")->click();
    EXPECT_EQ(f.controller->session().views().size(), 4U);
    ASSERT_TRUE(f.controller->profile());
    answerCalibrationWarning([&] { f.button("calibrationRemove")->click(); });
    EXPECT_EQ(f.controller->session().state(), CalibrationCaptureState::Collecting);
    ASSERT_EQ(f.controller->session().views().size(), 3U);
    EXPECT_EQ(f.controller->session().views()[0].frame, keptFrame);
    EXPECT_FALSE(f.controller->result());
    EXPECT_FALSE(f.controller->profile());
    EXPECT_FALSE(f.controller->canSaveProfile());
    EXPECT_FALSE(f.controller->canUndistort());
    f.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_TRUE(f.controller->result());
    EXPECT_EQ(f.controller->result()->perViewErrors.size(), 3U);
    EXPECT_EQ(f.solver->calls, 2);
}
TEST(CalibrationWizardTest, CompletesCaptureAndReviewsAcceptedDetectionsWithoutScripts)
{
    CaptureFixture fixture;
    fixture.wizard->show();
    EXPECT_FALSE(fixture.button("calibrationCapture")->isEnabled());
    fixture.button("calibrationRestart")->click();
    fixture.capture(1);
    fixture.capture(2);
    fixture.capture(3);
    EXPECT_TRUE(fixture.detector->onWorker);
    EXPECT_EQ(fixture.controller->session().views().size(), 3U);
    EXPECT_TRUE(fixture.button("calibrationFinish")->isEnabled());
    auto* views = fixture.wizard->findChild<QComboBox*>(QStringLiteral("calibrationViews"));
    ASSERT_EQ(views->count(), 3);
    FramePtr reviewed;
    std::size_t cornerCount = 0;
    QObject::connect(fixture.controller.get(), &CalibrationController::previewChanged,
        fixture.wizard.get(), [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool accepted) {
            if (accepted) { reviewed = std::move(frame); cornerCount = corners.size(); }
        });
    fixture.controller->reviewView(0);
    ASSERT_TRUE(reviewed);
    EXPECT_EQ(reviewed->sequence, 1U);
    EXPECT_EQ(cornerCount, 54U);
    auto* preview = fixture.wizard->findChild<CameraImageView*>(QStringLiteral("calibrationPreview"));
    ASSERT_TRUE(preview && preview->hasImage());
    const auto fit = preview->imageRect();
    auto* zoom = fixture.button("workspaceImageZoomIn");
    ASSERT_TRUE(zoom && zoom->isEnabled());
    zoom->click();
    EXPECT_GT(preview->imageRect().width(), fit.width());
    const auto rendered = preview->grab().toImage();
    int greenPixels = 0;
    for (int y = 0; y < rendered.height(); ++y) {
        for (int x = 0; x < rendered.width(); ++x) {
            const auto color = rendered.pixelColor(x, y);
            if (color.green() > 150 && color.red() < 80 && color.blue() < 80) ++greenPixels;
        }
    }
    EXPECT_GT(greenPixels, 50); // Accepted corners reach the actual rendered preview.
    fixture.button("calibrationFinish")->click();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_TRUE(fixture.controller->result());
    EXPECT_TRUE(fixture.solver->onWorker);
    EXPECT_TRUE(fixture.wizard->findChild<QLabel*>(QStringLiteral("calibrationQuality"))->text()
        .contains(QStringLiteral("Aggregate RMS: 0.5000 px")));
    EXPECT_TRUE(views->itemText(0).contains(QStringLiteral("RMS 0.5000 px")));
    QApplication::processEvents(); // Apply the changed multi-line quality label's layout.
    const auto* quality = fixture.wizard->findChild<QLabel*>(QStringLiteral("calibrationQuality"));
    EXPECT_GE(quality->height(), quality->heightForWidth(quality->width()));
    const auto screenshot = qEnvironmentVariable("MICRO_ROBOT_CALIBRATION_SCREENSHOT");
    if (!screenshot.isEmpty()) {
        EXPECT_TRUE(fixture.wizard->grab().save(screenshot));
    }
    EXPECT_EQ(fixture.controller->session().state(), CalibrationCaptureState::Complete);
    fixture.wizard->close();
    EXPECT_EQ(fixture.controller->session().views().size(), 3U);
}
TEST(CalibrationWizardTest, ShowsWarningAndClearsComputedModelOnInputChanges)
{
    IntrinsicCalibrationConfig config;
    config.warningRmsPixels = 1.25;
    CaptureFixture fixture{config};
    fixture.solver->rms = 1.5;
    fixture.controller->restart();
    fixture.capture(1); fixture.capture(2); fixture.capture(3);
    fixture.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_TRUE(fixture.controller->result());
    const auto text = fixture.wizard->findChild<QLabel*>(QStringLiteral("calibrationQuality"))->text();
    EXPECT_TRUE(text.contains(QStringLiteral("threshold: 1.25 px")));
    EXPECT_TRUE(text.contains(QStringLiteral("WARNING")));
    EXPECT_TRUE(fixture.wizard->findChild<QComboBox*>(QStringLiteral("calibrationViews"))->itemText(0)
        .contains(QStringLiteral("WARNING")));
    fixture.controller->restart();
    EXPECT_FALSE(fixture.controller->result());
    fixture.capture(4); fixture.capture(5); fixture.capture(6);
    fixture.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_TRUE(fixture.controller->result());
    fixture.frame(7, 5000); // Unsupported new resolution must also invalidate the model.
    EXPECT_FALSE(fixture.controller->result());
    EXPECT_FALSE(fixture.wizard->findChild<QLabel*>(QStringLiteral("calibrationQuality"))->text()
        .contains(QStringLiteral("Aggregate RMS")));
}
TEST(CalibrationWizardTest, RejectsSolverFailuresInvalidModelsAndMismatchedMetadata)
{
    for (int mode = 0; mode < 4; ++mode) {
        CaptureFixture fixture;
        fixture.solver->fails = mode == 0;
        fixture.solver->throws = mode == 1;
        fixture.solver->invalid = mode == 2;
        fixture.solver->wrongCamera = mode == 3;
        fixture.controller->restart();
        fixture.capture(1); fixture.capture(2); fixture.capture(3);
        fixture.controller->finish();
        ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
        EXPECT_FALSE(fixture.controller->result());
        EXPECT_TRUE(fixture.controller->message().contains(QStringLiteral("rejected")));
        EXPECT_TRUE(fixture.button("calibrationFinish")->isEnabled()); // Retry or restart.
    }
}
TEST(CalibrationWizardTest, SolvingIsBoundedAndInvalidatedWithoutBlockingTheGui)
{
    for (int mode = 0; mode < 5; ++mode) {
        CaptureFixture fixture;
        fixture.controller->restart();
        fixture.capture(1); fixture.capture(2); fixture.capture(3);
        std::promise<void> release;
        fixture.solver->gate = release.get_future().share();
        fixture.controller->finish();
        fixture.controller->finish(); // No second job.
        if (mode == 0) fixture.controller->cancel();
        if (mode == 1) fixture.controller->restart();
        if (mode == 2) fixture.controller->setInput(QStringLiteral("camera-b"), true, true);
        if (mode == 3) fixture.controller->setInput(QStringLiteral("camera-a"), false, true);
        if (mode == 4) fixture.controller->shutdown();
        EXPECT_TRUE(fixture.controller->busy());
        EXPECT_FALSE(fixture.controller->result());
        release.set_value();
        ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
        EXPECT_EQ(fixture.solver->calls, 1);
        EXPECT_FALSE(fixture.controller->result());
    }
}
TEST(CalibrationWizardTest, RemovalRecaptureRestartAndCancelUpdateProgress)
{
    CaptureFixture fixture;
    fixture.button("calibrationRestart")->click();
    fixture.capture(1);
    answerCalibrationWarning([&] { fixture.button("calibrationRemove")->click(); }, QMessageBox::Cancel);
    ASSERT_EQ(fixture.controller->session().views().size(), 1U);
    answerCalibrationWarning([&] { fixture.button("calibrationRemove")->click(); });
    EXPECT_TRUE(fixture.controller->session().views().empty());
    fixture.capture(2);
    EXPECT_EQ(fixture.controller->session().views().size(), 1U);
    answerCalibrationWarning([&] { fixture.button("calibrationRestart")->click(); });
    EXPECT_TRUE(fixture.controller->session().views().empty());
    fixture.capture(3);
    fixture.wizard->show();
    answerCalibrationWarning([&] { fixture.wizard->close(); });
    EXPECT_EQ(fixture.controller->session().state(), CalibrationCaptureState::Cancelled);
    EXPECT_TRUE(fixture.controller->session().views().empty());
}
TEST(CalibrationWizardTest, SourceStopChangeAndResolutionChangeClearSession)
{
    CaptureFixture fixture;
    fixture.controller->restart();
    fixture.capture(1);
    fixture.controller->setInput(QStringLiteral("camera-a"), false, true);
    EXPECT_TRUE(fixture.controller->session().views().empty());
    EXPECT_FALSE(fixture.controller->canCapture());
    fixture.controller->setInput(QStringLiteral("camera-b"), true, true);
    fixture.controller->restart();
    fixture.capture(2);
    EXPECT_EQ(fixture.controller->session().sourceId(), "camera-b");
    fixture.frame(3, 1200);
    EXPECT_TRUE(fixture.controller->session().views().empty());
    EXPECT_EQ(fixture.controller->session().state(), CalibrationCaptureState::Cancelled);
}
TEST(CalibrationWizardTest, PendingWorkIsBoundedAndCancelledResultIsDiscarded)
{
    CaptureFixture fixture;
    std::promise<void> release;
    fixture.detector->gate = release.get_future().share();
    fixture.controller->restart();
    fixture.frame(1);
    fixture.controller->capture();
    EXPECT_TRUE(fixture.controller->busy());
    fixture.controller->capture(); // Must not queue another job.
    fixture.frame(2); // Latest camera frame can advance while worker is busy.
    fixture.controller->cancel();
    release.set_value();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    EXPECT_EQ(fixture.detector->calls, 1);
    EXPECT_TRUE(fixture.controller->session().views().empty());
    EXPECT_EQ(fixture.controller->session().state(), CalibrationCaptureState::Cancelled);
}
TEST(CalibrationWizardTest, ShutdownDoesNotWaitForInFlightDetection)
{
    CaptureFixture fixture;
    std::promise<void> release;
    fixture.detector->gate = release.get_future().share();
    fixture.controller->restart();
    fixture.frame(1);
    fixture.controller->capture();
    const bool began = processUntil([&] { return fixture.detector->calls.load() == 1; });
    // Release even on failure so the fixture can always join its worker.
    if (!began) { release.set_value(); FAIL() << "Worker did not start"; }
    fixture.controller->shutdown();
    EXPECT_FALSE(fixture.controller->isStopped());
    EXPECT_FALSE(fixture.controller->canCapture());
    release.set_value();
    ASSERT_TRUE(processUntil([&] { return fixture.controller->isStopped(); }));
    EXPECT_TRUE(fixture.controller->session().views().empty());
}
TEST(CalibrationWizardTest, EmbeddedConfirmationCancelsOnEscapeOutsideTheOverlay)
{
    QWidget window;
    QWidget host(&window);
    host.setObjectName("workspaceDialogHost");
    QPushButton covered(&host);
    QPushButton safety(&window);
    window.show();
    QTimer::singleShot(0, &window, [&] {
        auto* message = window.findChild<QMessageBox*>();
        EXPECT_TRUE(message && message->isVisible());
        EXPECT_FALSE(covered.isEnabled());
        EXPECT_TRUE(safety.isEnabled());
        safety.setFocus();
        QTest::keyClick(&safety, Qt::Key_Escape);
        if (message) {
            EXPECT_FALSE(message->isVisible());
            if (message->isVisible()) message->reject();
        }
    });
    const auto answer = workspaceMessage(&window, QMessageBox::Warning, "Change length unit",
        "Recalculate the typed values?", QMessageBox::Yes | QMessageBox::No | QMessageBox::Cancel, QMessageBox::Yes);
    EXPECT_EQ(answer, QMessageBox::Cancel);
    EXPECT_TRUE(covered.isEnabled());
}

TEST(CalibrationWizardTest, EmbeddedEditorCanConfirmWithoutReopeningCoveredControls)
{
    QWidget window;
    QWidget host(&window);
    host.setObjectName("workspaceDialogHost");
    QPushButton covered(&host);
    QDialog editor(&covered);
    window.show();

    QTimer::singleShot(0, &editor, [&] {
        QDialog unrelated(&covered);
        QTimer::singleShot(0, &unrelated, &QDialog::accept);
        EXPECT_EQ(runWorkspaceDialog(unrelated), QDialog::Rejected);

        bool sawConfirmation = false;
        QTimer answer;
        answer.setSingleShot(true);
        QObject::connect(&answer, &QTimer::timeout, &editor, [&] {
            auto* message = window.findChild<QMessageBox*>();
            if (!message) return;
            sawConfirmation = message->isVisible() && message->isEnabled();
            EXPECT_EQ(message->window(), &window);
            EXPECT_FALSE(editor.isEnabled());
            EXPECT_FALSE(covered.isEnabled());
            message->button(QMessageBox::Ok)->click();
        });
        answer.start(0);
        const auto result = workspaceMessage(&editor, QMessageBox::Warning, "Replace marker entries?",
            "Importing replaces the current markers.", QMessageBox::Ok | QMessageBox::Cancel, QMessageBox::Cancel);
        EXPECT_TRUE(sawConfirmation);
        EXPECT_EQ(result, QMessageBox::Ok);
        EXPECT_TRUE(editor.isEnabled());
        EXPECT_FALSE(covered.isEnabled());
        editor.accept();
    });
    EXPECT_EQ(runWorkspaceDialog(editor), QDialog::Accepted);
    EXPECT_TRUE(covered.isEnabled());
    EXPECT_FALSE(window.findChild<QWidget*>("workspaceDialogOverlay"));
}

TEST(CalibrationWizardTest, EmbeddedCalibrationDismissesItsPickerAndCancelsOnClose)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    CaptureFixture fixture{{}, directory.path()};
    SimulationTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, fixture.logger.channel("controller")};
    MainWindow window{desktop};
    window.bindCalibration(*fixture.controller);
    window.show();
    auto* open = window.findChild<QPushButton*>(QStringLiteral("openCalibration"));
    ASSERT_NE(open, nullptr);
    open->click();
    auto* choose = window.findChild<QPushButton*>("chooseCameraCalibration");
    ASSERT_TRUE(choose && choose->isVisible());
    choose->click();
    auto* dialog = window.findChild<CalibrationWizard*>();
    ASSERT_NE(dialog, nullptr);
    EXPECT_TRUE(dialog->isVisible());
    EXPECT_EQ(dialog->window(), &window);

    fixture.frame(1);
    auto* load = dialog->findChild<QPushButton*>("calibrationLoadFile");
    ASSERT_NE(load, nullptr);
    ASSERT_TRUE(processUntil([&] { return load->isEnabled(); }));
    bool dismissed = false;
    QTimer dismiss;
    dismiss.setSingleShot(true);
    QObject::connect(&dismiss, &QTimer::timeout, &dismiss, [&] {
        auto* picker = window.findChild<QFileDialog*>();
        if (!picker) picker = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        ASSERT_NE(picker, nullptr);
        EXPECT_EQ(picker->window(), &window);
        EXPECT_FALSE(picker->isWindow());
        EXPECT_TRUE(picker->isVisible());
        dismissed = true;
        QTest::keyClick(picker, Qt::Key_Escape);
        EXPECT_FALSE(picker->isVisible());
        if (picker->isVisible()) picker->reject();
    });
    dismiss.start(0);
    load->click();
    EXPECT_TRUE(dismissed);
    EXPECT_EQ(window.findChild<QWidget*>("workspaceDialogOverlay"), nullptr);
    EXPECT_TRUE(dialog->isVisible());
    auto* back = window.findChild<QPushButton*>("workspaceBack");
    ASSERT_TRUE(back && back->isVisible());
    back->click();
    EXPECT_FALSE(dialog->isVisible());
    ASSERT_TRUE(choose->isVisible());
    choose->click();
    ASSERT_TRUE(dialog->isVisible());

    window.close();
    EXPECT_FALSE(dialog->isVisible());
    EXPECT_EQ(fixture.controller->session().state(), CalibrationCaptureState::Cancelled);
}
TEST(GuidedCalibrationTest, StagePreviewIsDebugOnlyAndDoesNotCreateCalibration)
{
    CaptureFixture fixture;
    fixture.controller->setInput("camera-a", false, true);
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    WorkspaceCalibrationController workspace{std::make_unique<OpenCvWorkspaceHomographySolver>(),
        std::make_unique<DeterministicUndistorter>(), std::make_unique<QtWorkspaceProfileStore>(directory.path()),
        fixture.logger.channel("workspace")};
    SimulationTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, fixture.logger.channel("desktop")};
    MainWindow window{desktop};
    window.bindCalibration(*fixture.controller);
    window.bindWorkspaceCalibration(workspace);
    window.show();

    EXPECT_FALSE(window.findChild<QPushButton*>("openCalibration")->isEnabled());
    auto* action = window.findChild<QPushButton*>("openCalibrationUiPreview");
#ifdef MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW
    ASSERT_NE(action, nullptr);
    action->click();
    auto* preview = window.findChild<QDialog*>("calibrationUiPreview");
    ASSERT_NE(preview, nullptr);
    ASSERT_TRUE(preview->isVisible());
    EXPECT_EQ(preview->window(), &window);
    auto* tabs = preview->findChild<QTabWidget*>("calibrationPreviewStages");
    ASSERT_NE(tabs, nullptr);
    const auto stages = {"Camera", "Workspace", "Tabletop", "Robot", "Surveyed references"};
    const auto controls = {"calibrationRestart", "workspaceFreeze", "workspaceCalculate",
                           "estimateExtrinsics", "applyReferenceRegistry"};
    ASSERT_EQ(tabs->count(), static_cast<int>(stages.size()));
    for (int index = 0; index < tabs->count(); ++index) {
        tabs->setCurrentIndex(index);
        EXPECT_EQ(tabs->tabText(index), QString::fromLatin1(*(stages.begin() + index)));
        auto* page = tabs->currentWidget();
        ASSERT_TRUE(page->isVisible());
        auto* button = page->findChild<QPushButton*>(*(controls.begin() + index));
        ASSERT_NE(button, nullptr);
        EXPECT_FALSE(button->isEnabled());
        button->click();
    }
    for (int index : {1, 2}) {
        tabs->setCurrentIndex(index);
        auto* page = tabs->currentWidget();
        auto* transform = page->findChild<QWidget*>("workspaceScroll");
        ASSERT_NE(transform, nullptr);
        auto* editor = page->findChild<QWidget*>("workspaceImageEditor");
        ASSERT_NE(editor, nullptr);
        auto* image = editor->findChild<WorkspaceImageView*>("workspaceImage");
        ASSERT_TRUE(image && image->isVisible());
        EXPECT_LT(transform->mapTo(&window, transform->rect().topRight()).x(), image->mapTo(&window, QPoint{}).x());
        auto* zoom = editor->findChild<QPushButton*>("workspaceImageZoomIn");
        ASSERT_NE(zoom, nullptr);
        ASSERT_TRUE(zoom->isEnabled());
        zoom->click();
        QApplication::processEvents();
        QTest::mouseClick(image, Qt::LeftButton, {}, image->rect().center());
        EXPECT_EQ(image->corners.size(), index == 1 ? 1U : 0U);
        EXPECT_EQ(image->markers.size(), index == 2 ? 1U : 0U);

        auto* fullScreen = editor->findChild<QPushButton*>("workspaceImageFullScreen");
        ASSERT_NE(fullScreen, nullptr);
        const auto expandText = fullScreen->text();
        fullScreen->click();
        EXPECT_EQ(page->findChild<QDialog*>("workspaceImageFullScreenWindow"), nullptr);
        EXPECT_EQ(image->window(), &window);
        EXPECT_NE(fullScreen->text(), expandText);
        fullScreen->click();
        EXPECT_EQ(fullScreen->text(), expandText);

        auto* clear = editor->findChild<QPushButton*>("workspaceImageSampleReset");
        ASSERT_NE(clear, nullptr);
        QTimer::singleShot(0, [&window] {
            auto* confirmation = visibleCalibrationConfirmation();
            ASSERT_NE(confirmation, nullptr);
            EXPECT_EQ(confirmation->window(), &window);
            EXPECT_FALSE(confirmation->isWindow());
            EXPECT_TRUE(confirmation->text().contains("1 practice point"));
            confirmation->button(QMessageBox::Ok)->click();
        });
        clear->click();
        EXPECT_TRUE(image->corners.empty());
        EXPECT_TRUE(image->markers.empty());
    }
    EXPECT_TRUE(tabs->widget(1)->findChild<QLineEdit*>("workspaceWidth")->isReadOnly());
    auto* workspaceTabs = tabs->widget(1)->findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(workspaceTabs, nullptr);
    EXPECT_FALSE(workspaceTabs->isTabVisible(1));
    auto* tabletopTabs = tabs->widget(2)->findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(tabletopTabs, nullptr);
    ASSERT_TRUE(tabletopTabs->tabBar()->isVisible());
    ASSERT_TRUE(tabletopTabs->isTabVisible(1));
    EXPECT_EQ(tabletopTabs->tabText(1), "Chessboard capture");
    ASSERT_TRUE(tabletopTabs->isTabVisible(2));
    EXPECT_EQ(tabletopTabs->tabText(2), "Camera survey");
    QTest::mouseClick(tabletopTabs->tabBar(), Qt::LeftButton, {}, tabletopTabs->tabBar()->tabRect(2).center());
    ASSERT_EQ(tabletopTabs->currentIndex(), 2);
    auto* survey = tabletopTabs->currentWidget()->findChild<QWidget*>("tabletopCameraSurvey");
    ASSERT_NE(survey, nullptr);
    EXPECT_TRUE(survey->isVisible());
    EXPECT_FALSE(survey->findChild<QPushButton*>("applyCameraSurvey")->isEnabled());
    EXPECT_TRUE(survey->findChild<QLineEdit*>("extrinsicSurveyMethod")->isReadOnly());

    const auto checkLayout = [&window, tabs](std::optional<int> preferredWidth) {
        constexpr std::array sectionsByStage{"", "tabletopCalibrationTabs", "tabletopCalibrationTabs",
                                              "robotCalibrationTabs", "referenceCalibrationTabs"};
        for (int stage = 0; stage < tabs->count(); ++stage) {
            tabs->setCurrentIndex(stage);
            SCOPED_TRACE(tabs->tabText(stage).toStdString());
            auto* page = tabs->currentWidget();
            const auto* name = sectionsByStage.at(static_cast<std::size_t>(stage));
            auto* sections = *name ? page->findChild<QTabWidget*>(name) : nullptr;
            const int sectionCount = sections ? sections->count() : 1;
            for (int section = 0; section < sectionCount; ++section) {
                if (sections) {
                    if (!sections->isTabVisible(section)) continue;
                    sections->setCurrentIndex(section);
                }
                QApplication::processEvents();
                SCOPED_TRACE(sections ? sections->tabText(section).toStdString() : "");
                const int width = std::max(preferredWidth.value_or(0), window.minimumWidth());
                window.resize(width, 640);
                QApplication::processEvents();
                EXPECT_EQ(window.width(), std::max(width, window.minimumWidth()));
                for (auto* scroll : page->findChildren<QScrollArea*>()) {
                    if (!scroll->isVisible()) continue;
                    auto* horizontal = scroll->horizontalScrollBar();
                    if (preferredWidth) {
                        EXPECT_EQ(horizontal->maximum(), 0);
                    }
                    if (horizontal->maximum() == 0) continue;
                    EXPECT_TRUE(horizontal->isVisible());
                    horizontal->setValue(horizontal->maximum());
                    const QPoint edge = scroll->widget()->rect().topRight();
                    EXPECT_LT(scroll->widget()->mapTo(scroll->viewport(), edge).x(), scroll->viewport()->width());
                    horizontal->setValue(0);
                }
            }
        }
    };
    checkLayout(940);
    auto largeFont = preview->font();
    largeFont.setPointSize(16);
    preview->setFont(largeFont);
    checkLayout(std::nullopt);

    EXPECT_FALSE(fixture.controller->profile());
    EXPECT_TRUE(fixture.controller->session().views().empty());
    EXPECT_FALSE(workspace.draftProfile());
    EXPECT_FALSE(workspace.draftBounds());
    preview->close();
    EXPECT_FALSE(window.findChild<QPushButton*>("openCalibration")->isEnabled());
#else
    EXPECT_EQ(action, nullptr);
#endif
}
TEST(GuidedCalibrationTest, PrerequisitesAndAcceptanceAdvanceCameraWorkspaceTabletopAndRobot)
{
    CaptureFixture fixture;
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    WorkspaceCalibrationController workspace{std::make_unique<OpenCvWorkspaceHomographySolver>(),
        std::make_unique<DeterministicUndistorter>(), std::make_unique<QtWorkspaceProfileStore>(directory.path()),
        fixture.logger.channel("workspace")};
    QObject::connect(fixture.controller.get(), &CalibrationController::changed, &workspace, [&] {
        workspace.setInput(fixture.controller->profile(), true);
    });
    SimulationTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, fixture.logger.channel("desktop")};
    MainWindow window{desktop};
    window.bindCalibration(*fixture.controller);
    window.bindWorkspaceCalibration(workspace);
    window.show();
    const auto button = [&window](const char* name) { return window.findChild<QPushButton*>(name); };
    button("openCalibration")->click();
    auto* chooser = window.findChild<QDialog*>("calibrationChooser");
    ASSERT_TRUE(chooser && chooser->isVisible());
    ASSERT_EQ(chooser->window(), &window);
    button("chooseCameraCalibration")->click();
    auto* camera = window.findChild<CalibrationWizard*>();
    auto* dialog = window.findChild<WorkspaceCalibrationDialog*>();
    ASSERT_NE(camera, nullptr);
    ASSERT_NE(dialog, nullptr);
    EXPECT_FALSE(chooser->isVisible());
    EXPECT_FALSE(dialog->isVisible());
    EXPECT_FALSE(button("cameraCalibrationNext")->isEnabled());

    fixture.controller->restart();
    fixture.capture(1); fixture.capture(2); fixture.capture(3);
    fixture.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_TRUE(fixture.controller->pendingResult());
    EXPECT_FALSE(fixture.controller->profile());
    ASSERT_TRUE(button("cameraCalibrationNext")->isEnabled());
    button("cameraCalibrationNext")->click();
    EXPECT_FALSE(camera->isVisible());
    ASSERT_TRUE(fixture.controller->profile());
    ASSERT_TRUE(dialog->isVisible());
    EXPECT_EQ(dialog->stage(), WorkspaceCalibrationDialog::Stage::Workspace);
    EXPECT_FALSE(button("workspaceCalibrationNext")->isEnabled());
    auto* workspaceFeed = dialog->findChild<CameraImageView*>("workspaceLivePreview");
    ASSERT_TRUE(workspaceFeed && workspaceFeed->isVisible());
    EXPECT_EQ(workspaceFeed->window(), &window);

    dialog->close();
    ASSERT_TRUE(chooser->isVisible());
    EXPECT_TRUE(button("chooseCameraCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseTabletopCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseRobotCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseOtherCalibration")->isEnabled());
    button("chooseWorkspaceCalibration")->click();

    workspace.configure("table-A", 1, 0.6, 0.4, 0.2);
    auto frame = std::make_shared<Frame>(*captureFrame(10));
    frame->capturedAt = MonotonicClock::now();
    workspace.receiveFrame(frame);
    button("workspaceFreeze")->click();
    ASSERT_TRUE(processUntil([&] { return !workspace.busy(); }));
    for (const auto& point : homographyInput().fitPoints) workspace.selectCorner(point.image);
    ASSERT_TRUE(button("workspaceCalibrationNext")->isEnabled());
    const auto screenshot = qEnvironmentVariable("MICRO_ROBOT_GUIDED_CALIBRATION_SCREENSHOT");
    if (!screenshot.isEmpty()) {
        EXPECT_TRUE(dialog->grab().save(screenshot + "-workspace.png"));
    }
    button("workspaceCalibrationNext")->click();
    ASSERT_TRUE(dialog->isVisible());
    EXPECT_EQ(dialog->stage(), WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* viewTabs = dialog->findChild<QTabWidget*>("tabletopVisualTabs");
    ASSERT_TRUE(viewTabs && viewTabs->isVisible());
    ASSERT_EQ(viewTabs->count(), 2);
    EXPECT_EQ(viewTabs->tabText(0), "All points");
    EXPECT_EQ(viewTabs->tabText(1), "Detected board");
    EXPECT_EQ(viewTabs->currentIndex(), 0);
    EXPECT_EQ(viewTabs->window(), &window);
    QTest::mouseClick(viewTabs->tabBar(), Qt::LeftButton, {}, viewTabs->tabBar()->tabRect(1).center());
    EXPECT_EQ(viewTabs->currentIndex(), 1);
    auto* boardCheck = dialog->findChild<QCheckBox*>("workspaceBoardCheck");
    ASSERT_NE(boardCheck, nullptr);
    EXPECT_TRUE(boardCheck->isVisible());
    QTest::mouseClick(viewTabs->tabBar(), Qt::LeftButton, {}, viewTabs->tabBar()->tabRect(0).center());
    EXPECT_EQ(viewTabs->currentIndex(), 0);
    ASSERT_TRUE(workspace.boundaryConfirmed());
    EXPECT_FALSE(workspace.profile());
    EXPECT_FALSE(button("workspaceCalibrationNext")->isEnabled());
    button("workspaceCalculate")->click();
    ASSERT_TRUE(processUntil([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.draftProfile()) << workspace.message().toStdString();
    const auto* review = dialog->findChild<QLabel*>("workspaceMessage");
    ASSERT_NE(review, nullptr);
    ASSERT_TRUE(processUntil([&] { return review->height() >= review->heightForWidth(review->width()); }));
    if (!screenshot.isEmpty()) {
        EXPECT_TRUE(dialog->grab().save(screenshot + "-tabletop.png"));
    }
    EXPECT_FALSE(workspace.profile());
    ASSERT_TRUE(button("workspaceCalibrationNext")->isEnabled());
    button("workspaceCalibrationNext")->click();
    ASSERT_TRUE(workspace.profile());
    EXPECT_FALSE(dialog->isVisible());
    auto* robot = window.findChild<QDialog*>("robotCalibration");
    ASSERT_NE(robot, nullptr);
    EXPECT_TRUE(robot->isVisible());
    EXPECT_FALSE(button("robotCalibrationNext")->isEnabled());
    auto* robotFeed = robot->findChild<CameraImageView*>("robotCalibrationLivePreview");
    ASSERT_TRUE(robotFeed && robotFeed->isVisible());
    EXPECT_EQ(robotFeed->window(), &window);
    EXPECT_EQ(window.findChild<QDialog*>("otherCalibration"), nullptr);

    robot->close();
    ASSERT_TRUE(chooser->isVisible());
    EXPECT_TRUE(button("chooseTabletopCalibration")->isEnabled());
    EXPECT_TRUE(button("chooseRobotCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseOtherCalibration")->isEnabled());
    fixture.controller->setInput("camera-b", true, true);
    EXPECT_FALSE(button("chooseWorkspaceCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseTabletopCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseRobotCalibration")->isEnabled());
}
TEST(GuidedCalibrationTest, SurveyedReferencesFinishAndGeometryEditResetStageAccess)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    const auto profile = commissionedReferenceProfile();
    ASSERT_TRUE(QtCalibrationProfileStore{directory.path()}.save(profile.intrinsics).empty());
    ASSERT_TRUE(QtWorkspaceProfileStore{directory.path()}.save(profile).empty());

    CaptureFixture fixture{{}, directory.path()};
    auto frame = std::make_shared<Frame>(*captureFrame(1, profile.intrinsics.width, profile.intrinsics.height));
    frame->capturedAt = MonotonicClock::now();
    fixture.controller->receiveFrame(frame);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    ASSERT_TRUE(fixture.controller->profile());
    WorkspaceCalibrationController workspace{std::make_unique<OpenCvWorkspaceHomographySolver>(),
        std::make_unique<DeterministicUndistorter>(), std::make_unique<QtWorkspaceProfileStore>(directory.path()),
        fixture.logger.channel("workspace")};
    workspace.setInput(fixture.controller->profile(), true);
    workspace.configure(QString::fromStdString(profile.workspaceId), 1, .5, .5, .25);
    workspace.load();
    ASSERT_TRUE(processUntil([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.draftProfile() && workspace.draftProfile()->references)
        << workspace.message().toStdString();

    SimulationTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, fixture.logger.channel("desktop")};
    MainWindow window{desktop};
    window.bindCalibration(*fixture.controller);
    window.bindWorkspaceCalibration(workspace);
    window.show();
    const auto button = [&window](const char* name) { return window.findChild<QPushButton*>(name); };

    button("openCalibration")->click();
    ASSERT_TRUE(button("chooseWorkspaceCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseOtherCalibration")->isEnabled());
    button("chooseWorkspaceCalibration")->click();
    auto* advance = button("workspaceCalibrationNext");
    ASSERT_TRUE(advance && advance->isEnabled());
    advance->click();
    ASSERT_TRUE(advance->isEnabled());
    answerCalibrationWarning([&] { advance->click(); }, QMessageBox::Ok, "also activates its Robot and surveyed reference calibrations");
    auto* acceptRobot = button("robotCalibrationNext");
    ASSERT_TRUE(acceptRobot && acceptRobot->isEnabled());
    acceptRobot->click();
    auto* references = window.findChild<QDialog*>("otherCalibration");
    ASSERT_TRUE(references && references->isVisible());
    auto* finish = references->findChild<QPushButton*>("otherCalibrationFinish");
    ASSERT_TRUE(finish && finish->isEnabled());
    finish->click();
    EXPECT_FALSE(references->isVisible());
    ASSERT_TRUE(workspace.profile() && workspace.profile()->references);

    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    ASSERT_TRUE(button("chooseOtherCalibration")->isEnabled());
    workspace.configure(QString::fromStdString(profile.workspaceId), 1.1, .5, .5, .25);
    EXPECT_FALSE(button("chooseTabletopCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseRobotCalibration")->isEnabled());
    EXPECT_FALSE(button("chooseOtherCalibration")->isEnabled());

    button("chooseCameraCalibration")->click();
    auto* wizard = window.findChild<CalibrationWizard*>();
    ASSERT_TRUE(wizard && wizard->isVisible());
    bool rejected = false;
    QObject::connect(wizard, &QDialog::rejected, &window, [&] { rejected = true; });

    answerCalibrationWarning([&] { window.close(); }, QMessageBox::Cancel, "calibration work that has not been saved");
    EXPECT_TRUE(window.isVisible());
    EXPECT_FALSE(rejected);
    answerCalibrationWarning([&] { window.close(); }, QMessageBox::Ok, "calibration work that has not been saved");
    EXPECT_FALSE(window.isVisible());
    EXPECT_TRUE(rejected);
    EXPECT_TRUE(fixture.controller->message().contains("Capture discarded"));
}

TEST(CalibrationWizardTest, StaleAndOutOfOrderFramesCannotBeCaptured)
{
    CaptureFixture fixture;
    fixture.controller->restart();
    auto stale = std::make_shared<Frame>(*captureFrame());
    stale->capturedAt = MonotonicClock::now() - 3s;
    fixture.controller->receiveFrame(stale);
    fixture.controller->capture();
    EXPECT_FALSE(fixture.controller->busy());
    EXPECT_TRUE(fixture.controller->message().contains(QStringLiteral("stale")));
    fixture.frame(2);
    fixture.controller->receiveFrame(stale);
    fixture.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_EQ(fixture.controller->session().views().size(), 1U);
    EXPECT_EQ(fixture.controller->session().views()[0].frame->sequence, 2U);
}
TEST(CalibrationWizardTest, DesktopRoutesActualFramesAndStopInvalidatesCalibration)
{
    CaptureFixture fixture;
    SimulationTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController desktop{robots, world, RobotId{1}, fixture.logger.channel("controller")};
    QObject::connect(&desktop, &DesktopController::frameAvailable,
                     fixture.controller.get(), &CalibrationController::receiveFrame);
    QObject::connect(&desktop, &DesktopController::calibrationInputChanged,
                     fixture.controller.get(), &CalibrationController::setInput);
    auto source = std::make_unique<ManualCamera>();
    auto* camera = source.get();
    desktop.setCameraSource(std::move(source));
    desktop.initialize(MonotonicClock::now());
    camera->publishState(CameraState::Streaming, MonotonicClock::now());
    fixture.controller->restart();
    auto frame = std::make_shared<Frame>(*captureFrame());
    frame->capturedAt = MonotonicClock::now();
    camera->publishFrame(frame);
    EXPECT_TRUE(fixture.controller->canCapture());
    fixture.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    EXPECT_EQ(fixture.controller->session().views().size(), 1U);
    desktop.stopCamera();
    EXPECT_TRUE(fixture.controller->session().views().empty());
    camera->publishState(CameraState::Stopped, MonotonicClock::now());
    desktop.shutdown();
}

TEST(CalibrationProfileUiTest, NamedFileDialogsSaveAndLoadCameraProfile)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    ASSERT_TRUE(QDir(directory.path()).mkdir("field records"));
    CaptureFixture fixture{{}, directory.filePath("automatic")};
    fixture.controller->restart();
    fixture.capture(1); fixture.capture(2); fixture.capture(3);
    fixture.controller->finish();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_TRUE(fixture.controller->profile());
    const auto calibration = *fixture.controller->profile();
    const auto file = directory.filePath(QStringLiteral("field records/camera żółć.intrinsics"));

    struct UseWidgetFileDialog {
        const bool previous = QCoreApplication::testAttribute(Qt::AA_DontUseNativeDialogs);
        UseWidgetFileDialog() { QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs); }
        ~UseWidgetFileDialog() { QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs, previous); }
    } useWidgetFileDialog;
    auto select = [](const QString& path, QFileDialog::AcceptMode mode) {
        QTimer::singleShot(0, [path, mode] {
            auto* picker = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
            ASSERT_NE(picker, nullptr);
            EXPECT_EQ(picker->acceptMode(), mode);
            picker->setDirectory(QFileInfo(path).absolutePath());
            picker->selectFile(QFileInfo(path).fileName());
            static_cast<QDialog*>(picker)->accept();
        });
    };
    ASSERT_TRUE(fixture.button("calibrationSaveFile")->isEnabled());
    select(directory.filePath(QStringLiteral("field records/camera żółć")), QFileDialog::AcceptSave);
    fixture.button("calibrationSaveFile")->click();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    EXPECT_TRUE(QFileInfo::exists(file));
    EXPECT_TRUE(fixture.controller->profileMessage().contains(file));

    // The explicit export remains separate from the automatic camera lookup.
    fixture.controller->setInput("camera-a", false, true);
    fixture.controller->setInput("camera-a", true, true);
    fixture.frame(4);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    EXPECT_FALSE(fixture.controller->profile());
    select(file, QFileDialog::AcceptOpen);
    fixture.button("calibrationLoadFile")->click();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    ASSERT_TRUE(fixture.controller->profile());
    EXPECT_EQ(fixture.controller->profile()->cameraMatrix, calibration.cameraMatrix);

    auto different = calibration;
    different.sourceId = "another-camera";
    QtCalibrationProfileStore store(directory.path());
    const auto incompatible = directory.filePath("incompatible.intrinsics");
    ASSERT_TRUE(store.saveFile(incompatible.toStdString(), different).empty());
    fixture.controller->reloadProfile(incompatible);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    EXPECT_TRUE(fixture.controller->profileMessage().contains("rejected"));
    ASSERT_TRUE(fixture.controller->profile());
    EXPECT_EQ(fixture.controller->profile()->sourceId, calibration.sourceId);
}
TEST(CalibrationProfileUiTest, SavesCalculatedProfileAndReloadsAfterControllerRestart)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    {
        CaptureFixture fixture{{}, directory.path()};
        fixture.controller->restart();
        fixture.capture(1); fixture.capture(2); fixture.capture(3);
        fixture.controller->finish();
        ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
        ASSERT_TRUE(fixture.controller->result());
        ASSERT_TRUE(fixture.button("calibrationSaveProfile")->isEnabled());
        answerCalibrationWarning([&] { fixture.button("calibrationSaveProfile")->click(); });
        ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
        EXPECT_TRUE(fixture.controller->profileMessage().contains(QStringLiteral("saved")));
    }
    CaptureFixture restarted{{}, directory.path()};
    auto* toggle = restarted.wizard->findChild<QCheckBox*>(QStringLiteral("calibrationUndistorted"));
    EXPECT_FALSE(toggle->isEnabled()); // Delivered size is not known until first frame.
    restarted.frame(1);
    ASSERT_TRUE(processUntil([&] { return !restarted.controller->profileBusy(); }));
    ASSERT_TRUE(restarted.controller->profile());
    EXPECT_FALSE(restarted.controller->result()); // Loading does not fabricate a capture session.
    EXPECT_EQ(restarted.controller->profile()->cameraMatrix, validIntrinsicCalibration().cameraMatrix);
    EXPECT_TRUE(toggle->isEnabled());
    EXPECT_FALSE(toggle->isChecked());
    EXPECT_TRUE(restarted.controller->profileMessage().contains(QStringLiteral("loaded")));
    restarted.controller->setInput(QStringLiteral("camera-b"), true, true);
    EXPECT_FALSE(restarted.controller->profile());
    restarted.frame(1);
    ASSERT_TRUE(processUntil([&] { return !restarted.controller->profileBusy(); }));
    EXPECT_FALSE(restarted.controller->profile());
    EXPECT_FALSE(toggle->isEnabled());
    restarted.controller->setInput(QStringLiteral("camera-a"), true, true);
    restarted.frame(1, 1200);
    ASSERT_TRUE(processUntil([&] { return !restarted.controller->profileBusy(); }));
    EXPECT_FALSE(restarted.controller->profile()); // No automatic scaling/reuse.
}
TEST(CalibrationProfileUiTest, ToggleRemapsOnlyPreviewAndKeepsReviewInOriginalPixelGeometry)
{
    QTemporaryDir directory;
    QtCalibrationProfileStore store{directory.path()};
    ASSERT_TRUE(store.save(validIntrinsicCalibration()).empty());
    CaptureFixture fixture{{}, directory.path()};
    fixture.controller->restart();
    fixture.frame(1);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    FramePtr presented;
    std::size_t corners = 99;
    QObject observer; // Disconnect before captured locals and fixture shutdown.
    QObject::connect(fixture.controller.get(), &CalibrationController::previewChanged,
        &observer, [&](FramePtr frame, const auto& overlay, bool) { presented = std::move(frame); corners = overlay.size(); });
    auto* toggle = fixture.wizard->findChild<QCheckBox*>(QStringLiteral("calibrationUndistorted"));
    toggle->click();
    ASSERT_TRUE(processUntil([&] { return presented && (*presented->pixels)[0] == std::byte{127}; }));
    EXPECT_TRUE(fixture.undistorter->onWorker);
    EXPECT_EQ(corners, 0U); // Raw corners cannot be overlaid in corrected coordinates.
    fixture.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->busy(); }));
    ASSERT_EQ(fixture.controller->session().views().size(), 1U);
    EXPECT_EQ((*fixture.controller->session().views().front().frame->pixels)[0], std::byte{0});
    toggle->click();
    ASSERT_TRUE(presented);
    EXPECT_EQ((*presented->pixels)[0], std::byte{0});
    EXPECT_EQ(corners, 54U);
}
TEST(CalibrationProfileUiTest, RemapUsesOneActiveAndNewestPendingFrameWithoutBlockingGui)
{
    QTemporaryDir directory;
    QtCalibrationProfileStore store{directory.path()};
    ASSERT_TRUE(store.save(validIntrinsicCalibration()).empty());
    CaptureFixture fixture{{}, directory.path()};
    fixture.frame(1);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    std::promise<void> release;
    fixture.undistorter->gate = release.get_future().share();
    fixture.controller->setUndistortedPreview(true);
    const bool began = processUntil([&] { return fixture.undistorter->calls.load() == 1; });
    if (!began) { release.set_value(); FAIL() << "Remap did not start"; }
    for (std::uint64_t seq = 2; seq <= 20; ++seq) fixture.frame(seq);
    QApplication::processEvents();
    EXPECT_EQ(fixture.undistorter->calls, 1); // GUI events continue with worker blocked.
    std::uint64_t presentedSequence = 0;
    QObject observer;
    QObject::connect(fixture.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const auto&, bool) { if (frame) presentedSequence = frame->sequence; });
    release.set_value();
    ASSERT_TRUE(processUntil([&] { return presentedSequence == 20; }));
    EXPECT_EQ(fixture.undistorter->calls, 2);
}
TEST(CalibrationProfileUiTest, LateRemapsAreDiscardedAfterModeSourceResolutionStopOrShutdown)
{
    for (int mode = 0; mode < 5; ++mode) {
        QTemporaryDir directory;
        QtCalibrationProfileStore store{directory.path()};
        ASSERT_TRUE(store.save(validIntrinsicCalibration()).empty());
        CaptureFixture fixture{{}, directory.path()};
        fixture.frame(1);
        ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
        std::promise<void> release;
        fixture.undistorter->gate = release.get_future().share();
        fixture.controller->setUndistortedPreview(true);
        const bool began = processUntil([&] { return fixture.undistorter->calls.load() == 1; });
        if (!began) { release.set_value(); FAIL() << "Remap did not start"; }
        int corrected = 0;
        QObject observer;
        QObject::connect(fixture.controller.get(), &CalibrationController::previewChanged, &observer,
            [&](FramePtr frame, const auto&, bool) { if (frame && (*frame->pixels)[0] == std::byte{127}) ++corrected; });
        if (mode == 0) fixture.controller->setUndistortedPreview(false);
        if (mode == 1) fixture.controller->setInput(QStringLiteral("camera-b"), true, true);
        if (mode == 2) fixture.frame(2, 1200);
        if (mode == 3) fixture.controller->setInput(QStringLiteral("camera-a"), false, true);
        if (mode == 4) fixture.controller->shutdown();
        EXPECT_FALSE(fixture.controller->undistortedPreview());
        release.set_value();
        // A queued observer runs after the worker remap and its GUI completion.
        fixture.controller->shutdown();
        ASSERT_TRUE(processUntil([&] { return fixture.controller->isStopped(); }));
        QApplication::processEvents();
        EXPECT_EQ(corrected, 0);
    }
}
TEST(CalibrationProfileUiTest, RemapFailureReturnsToRawPreviewAndShowsError)
{
    QTemporaryDir directory;
    QtCalibrationProfileStore store{directory.path()};
    ASSERT_TRUE(store.save(validIntrinsicCalibration()).empty());
    CaptureFixture fixture{{}, directory.path()};
    fixture.frame(1);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    fixture.undistorter->fails = true;
    fixture.controller->setUndistortedPreview(true);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->undistortedPreview(); }));
    EXPECT_TRUE(fixture.controller->profileMessage().contains(QStringLiteral("failed")));
    EXPECT_FALSE(fixture.wizard->findChild<QCheckBox*>(QStringLiteral("calibrationUndistorted"))->isChecked());
    EXPECT_TRUE(fixture.controller->profile()); // A preview failure does not damage the saved model.
}

TEST(CalibrationProfileUiTest, SlowProfileLookupFollowsNewestCameraAndResolution)
{
    auto store = std::make_unique<ControlledProfileStore>();
    auto* backend = store.get();
    std::promise<void> release;
    backend->gate = release.get_future().share();
    CaptureFixture fixture{{}, {}, std::move(store)};
    fixture.frame(1);
    const bool began = processUntil([&] { return backend->calls.load() == 1; });
    if (!began) { release.set_value(); FAIL() << "Profile lookup did not start"; }
    fixture.controller->setInput(QStringLiteral("camera-b"), true, true);
    fixture.frame(1, 1200);
    EXPECT_FALSE(fixture.controller->profile());
    EXPECT_EQ(backend->calls, 1); // At most one lookup plus a coalesced pending request.
    release.set_value();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    ASSERT_TRUE(fixture.controller->profile());
    EXPECT_EQ(fixture.controller->profile()->sourceId, "camera-b");
    EXPECT_EQ(fixture.controller->profile()->width, 1200U);
    EXPECT_EQ(backend->calls, 2);
    EXPECT_TRUE(backend->onWorker);
}
TEST(CalibrationProfileUiTest, CaptureRestartDoesNotInvalidateSameCameraProfileLookup)
{
    auto store = std::make_unique<ControlledProfileStore>();
    auto* backend = store.get();
    std::promise<void> release;
    backend->gate = release.get_future().share();
    CaptureFixture fixture{{}, {}, std::move(store)};
    fixture.frame(1);
    const bool began = processUntil([&] { return backend->calls.load() == 1; });
    if (!began) { release.set_value(); FAIL() << "Profile lookup did not start"; }
    fixture.controller->restart();
    release.set_value();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    ASSERT_TRUE(fixture.controller->profile());
    EXPECT_EQ(fixture.controller->profile()->sourceId, "camera-a");
}
TEST(CalibrationProfileUiTest, RejectsIncompatibleOrThrowingStoresAndReportsSaveFailure)
{
    for (bool throws : {false, true}) {
        auto store = std::make_unique<ControlledProfileStore>();
        store->throws = throws;
        store->wrongCamera = !throws;
        CaptureFixture fixture{{}, {}, std::move(store)};
        fixture.frame(1);
        ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
        EXPECT_FALSE(fixture.controller->profile());
        EXPECT_FALSE(fixture.controller->canUndistort());
        EXPECT_TRUE(fixture.controller->profileMessage().contains(QStringLiteral("rejected")));
    }
    CaptureFixture fixture{{}, {}, std::make_unique<ControlledProfileStore>()};
    fixture.frame(1);
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    ASSERT_TRUE(fixture.controller->profile());
    fixture.controller->saveProfile();
    ASSERT_TRUE(processUntil([&] { return !fixture.controller->profileBusy(); }));
    EXPECT_TRUE(fixture.controller->profileMessage().contains(QStringLiteral("save failed")));
    EXPECT_TRUE(fixture.controller->profile());
}
} // namespace

namespace {
TEST(CalibrationLiveTest, HiddenWizardDoesNotDetectAndCaptureReusesDisplayedSample)
{
    CaptureFixture f;
    f.controller->restart();
    f.frame(1);
    QApplication::processEvents();
    EXPECT_EQ(f.detector->calls, 0);
    FramePtr displayed;
    std::vector<ImageCorner> points;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool) {
            displayed = frame; points = corners;
        });
    f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    ASSERT_TRUE(displayed);
    const auto selected = displayed;
    EXPECT_EQ(selected->sequence, 1U);
    EXPECT_TRUE(f.controller->session().views().empty());
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1U);
    EXPECT_EQ(f.controller->session().views().front().frame, selected);
    EXPECT_EQ(f.detector->calls, 1);
    f.controller->showLive();
    f.frame(2);
    EXPECT_EQ(displayed->sequence, 2U); // Video advances independently of 5 Hz detection.
    EXPECT_TRUE(points.empty());
    f.wizard->hide();
    f.frame(3);
    QApplication::processEvents();
    EXPECT_LE(f.detector->calls, 2); // At most the job started by Show Live; hidden frames add none.
}
TEST(CalibrationLiveTest, SlowLiveWorkIsBoundedAndCancelDiscardsItWithoutBlockingGui)
{
    CaptureFixture f;
    std::promise<void> release;
    f.detector->gate = release.get_future().share();
    f.controller->restart();
    f.frame(1);
    f.wizard->show();
    // Always release even if a test assertion fails, so teardown cannot hang.
    EXPECT_TRUE(processUntil([&] { return f.detector->calls.load() == 1; }));
    int overlays = 0;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) { if (!corners.empty()) ++overlays; });
    for (int i = 2; i < 102; ++i) f.frame(i);
    bool guiRan = false;
    QTimer::singleShot(0, [&] { guiRan = true; });
    EXPECT_TRUE(processUntil([&] { return guiRan; }));
    EXPECT_EQ(f.detector->calls, 1);
    f.controller->cancel();
    f.wizard->hide();
    release.set_value();
    f.controller->shutdown();
    EXPECT_TRUE(processUntil([&] { return f.controller->isStopped(); }));
    EXPECT_EQ(overlays, 0);
    EXPECT_TRUE(f.controller->session().views().empty());
}
TEST(CalibrationLiveTest, CameraChangeRejectsInFlightLiveResult)
{
    CaptureFixture f;
    std::promise<void> release;
    f.detector->gate = release.get_future().share();
    f.frame(1);
    f.wizard->show();
    EXPECT_TRUE(processUntil([&] { return f.detector->calls.load() == 1; }));
    int overlays = 0;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) { if (!corners.empty()) ++overlays; });
    f.controller->setInput(QStringLiteral("camera-b"), true);
    release.set_value();
    f.controller->shutdown();
    EXPECT_TRUE(processUntil([&] { return f.controller->isStopped(); }));
    EXPECT_EQ(overlays, 0);
}
TEST(CalibrationLiveTest, CaptureDuringLiveJobRetainsSelectedFrameAndNoLiveQueue)
{
    CaptureFixture f;
    std::promise<void> release;
    f.detector->gate = release.get_future().share();
    f.controller->restart();
    f.frame(1);
    f.wizard->show();
    EXPECT_TRUE(processUntil([&] { return f.detector->calls.load() == 1; }));
    // Before the first result, raw preview still follows acquisition.
    f.frame(2);
    f.controller->capture();
    EXPECT_TRUE(f.controller->busy());
    for (int i = 3; i < 50; ++i) f.frame(i);
    release.set_value();
    EXPECT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1U);
    EXPECT_EQ(f.controller->session().views().front().frame->sequence, 2U);
    EXPECT_EQ(f.detector->calls, 2); // One running live + one explicit capture only.
}
TEST(CalibrationLiveTest, ResolutionRestartAndDialogDestructionDiscardInFlightResult)
{
    CaptureFixture f;
    std::promise<void> release;
    f.detector->gate = release.get_future().share();
    f.frame(1);
    f.wizard->show();
    EXPECT_TRUE(processUntil([&] { return f.detector->calls.load() == 1; }));
    int overlays = 0;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) { if (!corners.empty()) ++overlays; });
    f.frame(2, 900);
    f.controller->restart();
    f.wizard.reset();
    release.set_value();
    f.controller->shutdown();
    EXPECT_TRUE(processUntil([&] { return f.controller->isStopped(); }));
    EXPECT_EQ(overlays, 0);
}
} // namespace

namespace {
TEST(CalibrationHeldOverlayTest, VideoAdvancesWithFixedPointsUntilNextDetectionCompletes)
{
    CaptureFixture f;
    f.controller->restart();
    FramePtr displayed;
    std::vector<ImageCorner> points;
    bool held = false;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool, bool cached) {
            displayed = frame; points = corners; held = cached;
        });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto oldU = points.front().u;
    std::promise<void> release;
    f.detector->gate = release.get_future().share();
    f.frame(2);
    EXPECT_TRUE(displayed);
    if (displayed) {
        EXPECT_EQ(displayed->sequence, 2U);
    }
    EXPECT_FALSE(points.empty());
    if (!points.empty()) {
        EXPECT_EQ(points.front().u, oldU);
    }
    EXPECT_TRUE(held);
    bool advanced = false;
    QTimer::singleShot(210, &observer, [&] { f.frame(3); advanced = true; });
    EXPECT_TRUE(processUntil([&] { return advanced && f.detector->calls.load() >= 2; }));
    EXPECT_EQ(displayed->sequence, 3U);
    EXPECT_FALSE(points.empty());
    if (!points.empty()) {
        EXPECT_EQ(points.front().u, oldU); // In-flight detection holds the overlay.
    }
    release.set_value();
    EXPECT_TRUE(processUntil([&] { return !points.empty() && points.front().u != oldU; }));
    EXPECT_EQ(displayed->sequence, 3U); // Delayed results update points, never rewind video.
}
TEST(CalibrationHeldOverlayTest, CaptureRedetectsDisplayedFrameInsteadOfSavingHeldPoints)
{
    CaptureFixture f;
    f.controller->restart();
    std::vector<ImageCorner> points;
    bool held = false;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool, bool cached) { points = corners; held = cached; });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto oldU = points.front().u;
    f.frame(2);
    EXPECT_TRUE(held);
    EXPECT_EQ(points.front().u, oldU);
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1U);
    const auto& view = f.controller->session().views().front();
    EXPECT_EQ(view.frame->sequence, 2U);
    EXPECT_NE(view.detection.corners.front().u, oldU);
    EXPECT_FALSE(held);
    EXPECT_GE(f.detector->calls, 2);
}
TEST(CalibrationHeldOverlayTest, CameraChangeClearsHeldPointsAndBothWorkersDrainOnce)
{
    CaptureFixture f;
    std::vector<ImageCorner> points;
    int stops = 0;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) { points = corners; });
    QObject::connect(f.controller.get(), &CalibrationController::stopped, &observer, [&] { ++stops; });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    f.frame(2);
    EXPECT_FALSE(points.empty());
    f.controller->setInput(QStringLiteral("new-camera"), true);
    EXPECT_TRUE(points.empty());
    f.wizard.reset();
    f.controller->shutdown();
    EXPECT_TRUE(processUntil([&] { return stops == 1; }));
    QApplication::processEvents();
    EXPECT_EQ(stops, 1);
}
TEST(CalibrationHeldOverlayTest, NextDetectionWithoutCornersClearsTheHeldOverlay)
{
    CaptureFixture f;
    bool hasCorners = false, advanced = false;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) { hasCorners = !corners.empty(); });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return hasCorners; }));
    f.detector->missing = true;
    QTimer::singleShot(210, &observer, [&] { f.frame(2); advanced = true; });
    EXPECT_TRUE(processUntil([&] { return advanced && !hasCorners; }));
    EXPECT_GE(f.detector->calls, 2);
}
} // namespace

namespace {
class ControlledCornerTracker final : public ICalibrationCornerTracker {
public:
    std::atomic<int> calls{};
    std::shared_future<void> gate;
    bool fails{};
    std::vector<ImageCorner> track(const Frame&, const Frame&, const std::vector<ImageCorner>& corners) override {
        ++calls;
        if (gate.valid()) gate.wait();
        if (fails) return {};
        auto result=corners;
        for (auto& p : result) p.u+=1;
        return result;
    }
};
TEST(CalibrationTrackingUiTest, FullRateVideoPairsTrackedCornersAndCaptureRedetectsSelectedFrame)
{
    auto tracker=std::make_unique<ControlledCornerTracker>(); auto* flow=tracker.get();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    f.controller->restart();
    FramePtr displayed;
    bool tracked=false;
    std::vector<ImageCorner> points;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool, bool estimate) {
            displayed=frame; points=corners; tracked=estimate;
        });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto detectedU=points.front().u;
    f.frame(2);
    EXPECT_EQ(displayed->sequence,2U);
    EXPECT_TRUE(points.empty()); // Never hold old points over new pixels.
    ASSERT_TRUE(processUntil([&] { return tracked; }));
    EXPECT_EQ(displayed->sequence,2U);
    EXPECT_EQ(points.front().u, detectedU+1);
    EXPECT_EQ(flow->calls,1);
    EXPECT_EQ(f.detector->calls,1);
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(),1U);
    EXPECT_EQ(f.controller->session().views().front().frame->sequence,2U);
    EXPECT_EQ(f.detector->calls,2); // Estimated corners never become calibration observations.
    EXPECT_FALSE(tracked);
    EXPECT_NE(points.front().u,detectedU+1);
}
TEST(CalibrationTrackingUiTest, StalledFlowCannotFreezeVideoQueueFramesOrDelayCapture)
{
    auto tracker=std::make_unique<ControlledCornerTracker>(); auto* flow=tracker.get();
    std::promise<void> release;
    flow->gate=release.get_future().share();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    f.controller->restart();
    FramePtr displayed; bool hasCorners=false; int trackingOverlays=0;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& points, bool, bool tracked) {
            displayed=frame; hasCorners=!points.empty(); if (tracked) ++trackingOverlays;
        });
    f.frame(1); f.wizard->show();
    EXPECT_TRUE(processUntil([&] { return hasCorners; }));
    f.frame(2);
    EXPECT_TRUE(processUntil([&] { return flow->calls.load()==1; }));
    for (int i=3; i<=50; ++i) f.frame(i);
    EXPECT_EQ(displayed->sequence,50U);
    EXPECT_FALSE(hasCorners);
    EXPECT_EQ(flow->calls,1);
    f.controller->capture();
    // Capture uses the other worker even while optical flow is blocked.
    EXPECT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    EXPECT_EQ(f.controller->session().views().size(),1U);
    f.wizard->hide();
    release.set_value();
    f.controller->shutdown();
    EXPECT_TRUE(processUntil([&] { return f.controller->isStopped(); }));
    EXPECT_EQ(trackingOverlays,0);
    EXPECT_EQ(flow->calls,1);
}
TEST(CalibrationTrackingUiTest, FailedFlowClearsGridWithoutPaintingStaleCorners)
{
    auto tracker=std::make_unique<ControlledCornerTracker>(); auto* flow=tracker.get(); flow->fails=true;
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    FramePtr displayed; bool hasCorners=false;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool) {
            displayed=frame; hasCorners=!corners.empty();
        });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return hasCorners; }));
    f.frame(2);
    ASSERT_TRUE(processUntil([&] { return flow->calls.load()==1; }));
    ASSERT_TRUE(processUntil([&] { return !f.controller->liveTrackingBusy(); }));
    EXPECT_EQ(displayed->sequence,2U);
    EXPECT_FALSE(hasCorners);
    f.controller->shutdown();
    EXPECT_TRUE(processUntil([&] { return f.controller->isStopped(); }));
    EXPECT_FALSE(hasCorners);
    EXPECT_EQ(flow->calls,1);
}
TEST(CalibrationTrackingUiTest, EstimateExpiresWithoutFreshFullDetection)
{
    auto tracker=std::make_unique<ControlledCornerTracker>(); auto* flow=tracker.get();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    bool hasCorners=false;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) { hasCorners=!corners.empty(); });
    auto seed=std::make_shared<Frame>(*captureFrame(1));
    seed->capturedAt=MonotonicClock::now()-600ms;
    f.controller->receiveFrame(seed); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return hasCorners; }));
    f.frame(2);
    EXPECT_FALSE(hasCorners);
    EXPECT_EQ(flow->calls,0); // The old seed cannot authorize a new estimate.
}
TEST(CalibrationTrackingUiTest, SourceRestartAndDialogTeardownInvalidateFlowAndDrainBothWorkersOnce)
{
    auto tracker=std::make_unique<ControlledCornerTracker>(); auto* flow=tracker.get();
    std::promise<void> release; flow->gate=release.get_future().share();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    bool hasCorners=false; int trackedOverlays=0, stops=0;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool, bool tracked) {
            hasCorners=!corners.empty(); if (tracked) ++trackedOverlays;
        });
    QObject::connect(f.controller.get(), &CalibrationController::stopped, &observer, [&] { ++stops; });
    f.frame(1); f.wizard->show();
    EXPECT_TRUE(processUntil([&] { return hasCorners; }));
    f.frame(2);
    EXPECT_TRUE(processUntil([&] { return flow->calls.load()==1; }));
    f.controller->setInput(QStringLiteral("new-camera"),true);
    f.controller->restart();
    f.wizard.reset();
    f.controller->shutdown();
    EXPECT_FALSE(f.controller->isStopped());
    release.set_value();
    EXPECT_TRUE(processUntil([&] { return stops==1; }));
    QApplication::processEvents();
    EXPECT_EQ(stops,1);
    EXPECT_TRUE(f.controller->isStopped());
    EXPECT_EQ(trackedOverlays,0);
}
} // namespace

namespace {
TEST(CalibrationOverlayModeTest, SelectorSwitchesHoldAndTrackWithoutChangingObservations)
{
    auto tracker = std::make_unique<ControlledCornerTracker>();
    auto* flow = tracker.get();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    auto* selector = f.wizard->findChild<QComboBox*>(QStringLiteral("calibrationOverlayMode"));
    ASSERT_TRUE(selector);
    ASSERT_TRUE(selector->isEnabled());
    EXPECT_EQ(selector->currentIndex(), 0);
    EXPECT_FALSE((f.controller->livePreviewMode() == CalibrationLivePreviewMode::Track));
    FramePtr displayed;
    std::vector<ImageCorner> points;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool) { displayed = frame; points = corners; });
    f.controller->restart();
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto fixedU = points.front().u;
    f.frame(2);
    EXPECT_EQ(points.front().u, fixedU);
    EXPECT_EQ(flow->calls, 0);
    selector->setCurrentIndex(1);
    EXPECT_TRUE((f.controller->livePreviewMode() == CalibrationLivePreviewMode::Track));
    ASSERT_TRUE(processUntil([&] { return !f.controller->liveTrackingBusy() && !points.empty(); }));
    EXPECT_EQ(displayed->sequence, 2U);
    EXPECT_EQ(points.front().u, fixedU + 1);
    EXPECT_TRUE(f.controller->session().views().empty());
    selector->setCurrentIndex(0);
    EXPECT_FALSE((f.controller->livePreviewMode() == CalibrationLivePreviewMode::Track));
    EXPECT_EQ(points.front().u, fixedU);
    f.frame(3);
    EXPECT_EQ(points.front().u, fixedU);
    EXPECT_EQ(displayed->sequence, 3U);
    EXPECT_TRUE(f.controller->session().views().empty());
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1U);
    const auto captured = f.controller->session().views().front().frame;
    selector->setCurrentIndex(1); // A preference change must preserve paused review.
    EXPECT_EQ(f.controller->session().views().size(), 1U);
    EXPECT_EQ(displayed, captured);
    EXPECT_EQ(selector->currentIndex(), 1);
    f.wizard->hide();
    f.wizard->show();
    EXPECT_TRUE((f.controller->livePreviewMode() == CalibrationLivePreviewMode::Track));
    EXPECT_EQ(selector->currentIndex(), 1);
    EXPECT_EQ(f.controller->session().views().size(), 1U);
    EXPECT_EQ(displayed, captured);
}
TEST(CalibrationOverlayModeTest, SwitchingToHoldDiscardsInFlightTrackingResult)
{
    auto tracker = std::make_unique<ControlledCornerTracker>();
    auto* flow = tracker.get();
    std::promise<void> release;
    flow->gate = release.get_future().share();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    std::vector<ImageCorner> points;
    double staleU = -1;
    bool staleEstimatePainted = false;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const std::vector<ImageCorner>& corners, bool) {
            points = corners;
            if (!points.empty() && points.front().u == staleU) staleEstimatePainted = true;
        });
    f.frame(1); f.wizard->show();
    // No flow can start in default Hold mode, so an assertion here cannot strand its gate.
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto fixedU = points.front().u;
    staleU = fixedU + 1;
    f.frame(2);
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    EXPECT_TRUE(processUntil([&] { return flow->calls.load() == 1; }));
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Hold);
    f.frame(3);
    EXPECT_FALSE(points.empty());
    if (!points.empty()) {
        EXPECT_EQ(points.front().u, fixedU);
    }
    release.set_value();
    EXPECT_TRUE(processUntil([&] { return !f.controller->liveTrackingBusy(); }));
    EXPECT_FALSE(staleEstimatePainted);
    EXPECT_FALSE((f.controller->livePreviewMode() == CalibrationLivePreviewMode::Track));
    EXPECT_EQ(flow->calls, 1);
}
} // namespace

namespace {
TEST(CalibrationOverlayModeTest, MatchedModeHoldsImageAndCornersAndCaptureReusesExactSample)
{
    CaptureFixture f;
    auto* selector = f.wizard->findChild<QComboBox*>(QStringLiteral("calibrationOverlayMode"));
    ASSERT_TRUE(selector);
    ASSERT_EQ(selector->count(), 3);
    EXPECT_TRUE(selector->isEnabled()); // Hold and Matched work without optical-flow injection.
    selector->setCurrentIndex(2);
    EXPECT_EQ(f.controller->livePreviewMode(), CalibrationLivePreviewMode::Matched);
    f.controller->restart();
    FramePtr displayed;
    std::vector<ImageCorner> points;
    bool approximate = true;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool, bool cached) {
            displayed = frame; points = corners; approximate = cached;
        });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto sample = displayed;
    const auto firstU = points.front().u;
    f.frame(2);
    EXPECT_EQ(displayed, sample);
    EXPECT_EQ(points.front().u, firstU);
    EXPECT_FALSE(approximate);
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1U);
    EXPECT_EQ(f.controller->session().views().front().frame, sample);
    EXPECT_EQ(f.detector->calls, 1);
    selector->setCurrentIndex(0);
    EXPECT_EQ(displayed, sample); // Switching a paused review does not resume it.
    f.controller->showLive();
    f.frame(3);
    EXPECT_EQ(displayed->sequence, 3U);
}
TEST(CalibrationOverlayModeTest, SwitchingFromRunningFlowToMatchedDiscardsOldEstimate)
{
    auto tracker = std::make_unique<ControlledCornerTracker>();
    auto* flow = tracker.get();
    std::promise<void> release;
    flow->gate = release.get_future().share();
    CaptureFixture f{{}, {}, {}, std::move(tracker)};
    FramePtr displayed;
    std::vector<ImageCorner> points;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr frame, const std::vector<ImageCorner>& corners, bool) { displayed = frame; points = corners; });
    f.frame(1); f.wizard->show();
    ASSERT_TRUE(processUntil([&] { return !points.empty(); }));
    const auto matched = displayed;
    const auto firstU = points.front().u;
    f.frame(2);
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Track);
    EXPECT_TRUE(processUntil([&] { return flow->calls.load() == 1; }));
    f.controller->setLivePreviewMode(CalibrationLivePreviewMode::Matched);
    EXPECT_EQ(displayed, matched);
    release.set_value();
    EXPECT_TRUE(processUntil([&] { return !f.controller->liveTrackingBusy(); }));
    EXPECT_EQ(displayed, matched);
    EXPECT_FALSE(points.empty());
    if (!points.empty()) {
        EXPECT_EQ(points.front().u, firstU);
    }
}
} // namespace

namespace {
struct ReviewFixture {
    Timestamp now{MonotonicClock::now()};
    CaptureFixture f{{}, {}, {}, {}, [this] { return now; }};
    QTimer* timer{f.controller->findChild<QTimer*>("calibrationReviewTimer")};
    FramePtr shown;
    QMetaObject::Connection previewConnection;
    ~ReviewFixture() { QObject::disconnect(previewConnection); }
    ReviewFixture()
    {
        previewConnection = QObject::connect(f.controller.get(), &CalibrationController::previewChanged, f.wizard.get(),
            [this](FramePtr frame, const auto&, bool, bool) { shown = frame; });
        f.controller->restart();
    }
    void tick(std::chrono::milliseconds elapsed)
    {
        now += elapsed;
        ASSERT_TRUE(QMetaObject::invokeMethod(timer, "timeout", Qt::DirectConnection));
    }
    void fresh(std::uint64_t sequence)
    {
        auto frame = std::make_shared<Frame>(*captureFrame(sequence));
        frame->capturedAt = now;
        f.controller->receiveFrame(frame);
    }
};
TEST(CalibrationReviewTest, AcceptedRejectedAndDetectorFailureReviewForFiveSeconds)
{
    for (int outcome = 0; outcome < 3; ++outcome) {
        ReviewFixture r;
        r.f.detector->missing = outcome == 1;
        r.f.detector->throws = outcome == 2;
        r.f.capture(1);
        ASSERT_TRUE(r.timer->isActive());
        const auto feedback = r.f.controller->captureFeedback();
        EXPECT_FALSE(feedback.isEmpty());
        EXPECT_EQ(r.f.controller->session().views().size(), outcome == 0 ? 1u : 0u);
        r.tick(4999ms);
        r.f.frame(2);
        ASSERT_TRUE(r.shown);
        EXPECT_EQ(r.shown->sequence, 1u);
        r.fresh(3);
        r.tick(1ms);
        ASSERT_TRUE(r.shown);
        EXPECT_EQ(r.shown->sequence, 3u);
        EXPECT_FALSE(r.timer->isActive());
        EXPECT_EQ(r.f.controller->captureFeedback(), feedback);
        EXPECT_EQ(r.f.wizard->findChild<QLabel*>("calibrationCaptureFeedback")->text(), feedback);
        EXPECT_EQ(r.f.controller->session().views().size(), outcome == 0 ? 1u : 0u);
    }
}
TEST(CalibrationReviewTest, NewCaptureReplacesDeadlineAndQueuedOldTimeoutCannotExpireIt)
{
    ReviewFixture r;
    r.f.capture(1);
    r.tick(4000ms);
    r.f.capture(2);
    r.tick(1000ms);
    ASSERT_TRUE(r.shown);
    EXPECT_EQ(r.shown->sequence, 2u);
    EXPECT_TRUE(r.timer->isActive());
    r.tick(3999ms);
    EXPECT_TRUE(r.timer->isActive());
    r.fresh(3);
    r.tick(1ms);
    ASSERT_TRUE(r.shown);
    EXPECT_EQ(r.shown->sequence, 3u);
}
TEST(CalibrationReviewTest, UserAndLifecycleActionsCancelObsoleteTimeouts)
{
    for (int action = 0; action < 8; ++action) {
        ReviewFixture r;
        r.f.capture(1);
        ASSERT_TRUE(r.timer->isActive());
        switch (action) {
        case 0: r.f.controller->reviewView(0); break;
        case 1: r.f.controller->showLive(); break;
        case 2: r.f.controller->restart(); break;
        case 3: r.f.controller->cancel(); break;
        case 4: r.f.controller->setInput("other", true); break;
        case 5: r.f.frame(2, 900); break;
        case 6: r.f.controller->setInput("camera-a", false, true); break;
        case 7:
            r.f.controller->setLivePreviewActive(true);
            r.f.controller->setLivePreviewActive(false);
            break;
        }
        EXPECT_FALSE(r.timer->isActive()) << action;
        const auto before = r.shown;
        r.tick(5000ms);
        EXPECT_EQ(r.shown, before) << action;
    }
}
TEST(CalibrationReviewTest, MissingInputClearsImageAndPreservesCaptureFeedback)
{
    ReviewFixture r;
    r.f.capture(1);
    const auto feedback = r.f.controller->captureFeedback();
    r.tick(5000ms);
    EXPECT_FALSE(r.shown);
    EXPECT_TRUE(r.f.controller->message().contains("reconnect"));
    EXPECT_EQ(r.f.controller->captureFeedback(), feedback);
    r.fresh(2);
    ASSERT_TRUE(r.shown);
    EXPECT_EQ(r.shown->sequence, 2u);
}
TEST(CalibrationReviewTest, TeardownCancelsReview)
{
    ReviewFixture r;
    r.f.capture(1);
    r.f.controller->shutdown();
    EXPECT_FALSE(r.timer->isActive());
    r.tick(5000ms);
    EXPECT_FALSE(r.shown);
    EXPECT_TRUE(processUntil([&] { return r.f.controller->isStopped(); }));
}
TEST(CalibrationReviewTest, CorrectionStartsIntervalOnlyWhenResultIsPresented)
{
    auto now = MonotonicClock::now();
    CaptureFixture f{{}, {}, std::make_unique<ControlledProfileStore>(), {}, [&] { return now; }};
    auto* timer = f.controller->findChild<QTimer*>("calibrationReviewTimer");
    f.frame(1);
    ASSERT_TRUE(processUntil([&] { return !f.controller->profileBusy(); }));
    f.controller->restart();
    bool initialPresented = false;
    const auto initialConnection = QObject::connect(f.controller.get(), &CalibrationController::previewChanged,
        f.wizard.get(), [&](FramePtr, const auto&, bool, bool) { initialPresented = true; });
    f.controller->setUndistortedPreview(true);
    const bool ready = processUntil([&] { return initialPresented; });
    QObject::disconnect(initialConnection);
    ASSERT_TRUE(ready);
    std::promise<void> release;
    f.undistorter->gate = release.get_future().share();
    f.controller->capture();
    // Always release the worker even when expectations fail.
    const bool completed = processUntil([&] { return !f.controller->busy(); });
    EXPECT_TRUE(completed);
    EXPECT_FALSE(timer->isActive());
    now += 10s;
    release.set_value();
    ASSERT_TRUE(processUntil([&] { return timer->isActive(); }));
    now += 4999ms;
    ASSERT_TRUE(QMetaObject::invokeMethod(timer, "timeout", Qt::DirectConnection));
    EXPECT_TRUE(timer->isActive());
    now += 1ms;
    ASSERT_TRUE(QMetaObject::invokeMethod(timer, "timeout", Qt::DirectConnection));
    EXPECT_FALSE(timer->isActive());
}
} // namespace

namespace {
TEST(CalibrationReviewTest, PendingCaptureDoesNotOverrideManualReviewOrLiveChoice)
{
    for (bool review : {false, true}) {
        ReviewFixture r;
        r.f.capture(1);
        std::promise<void> release;
        r.f.detector->gate = release.get_future().share();
        r.f.frame(2);
        r.f.controller->capture();
        EXPECT_FALSE(r.timer->isActive());
        if (review) r.f.controller->reviewView(0);
        else r.f.controller->showLive();
        const auto selected = r.shown;
        release.set_value();
        ASSERT_TRUE(processUntil([&] { return !r.f.controller->busy(); }));
        EXPECT_FALSE(r.timer->isActive());
        EXPECT_EQ(r.shown, selected);
        EXPECT_EQ(r.f.controller->session().views().size(), 2u);
    }
}
TEST(CalibrationReviewTest, DestructionRemovesPendingTimerCallback)
{
    {
        ReviewFixture r;
        r.f.capture(1);
        ASSERT_TRUE(r.timer->isActive());
    }
    QApplication::processEvents();
}
} // namespace

namespace {
TEST(CalibrationReviewTest, CachedLiveDetectionAlsoStartsReviewAndEmitsNonModalFeedback)
{
    CaptureFixture f;
    FramePtr presented;
    QString reason;
    bool accepted = false;
    bool cornersVisible = false;
    auto preview = QObject::connect(f.controller.get(), &CalibrationController::previewChanged,
        f.wizard.get(), [&](FramePtr frame, const auto& corners, bool, bool) {
            presented = frame;
            cornersVisible = !corners.empty();
        });
    auto feedback = QObject::connect(f.controller.get(), &CalibrationController::captureFeedbackAvailable,
        f.wizard.get(), [&](const QString& text, bool ok) { reason = text; accepted = ok; });
    f.controller->restart();
    f.controller->setLivePreviewActive(true);
    f.frame(1);
    const bool ready = processUntil([&] { return cornersVisible; });
    const auto calls = f.detector->calls.load();
    if (ready) f.controller->capture();
    EXPECT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    auto* timer = f.controller->findChild<QTimer*>("calibrationReviewTimer");
    EXPECT_TRUE(ready);
    EXPECT_TRUE(timer->isActive());
    EXPECT_EQ(f.detector->calls, calls);
    EXPECT_TRUE(accepted);
    EXPECT_EQ(reason, f.controller->captureFeedback());
    EXPECT_FALSE(reason.isEmpty());
    EXPECT_EQ(f.controller->session().views().size(), 1u);
    QObject::disconnect(preview);
    QObject::disconnect(feedback);
}
} // namespace

namespace {
TEST(CalibrationGuidanceUiTest, HintsFollowMeasurementsWithoutClaimingMeasuredTilt)
{
    CaptureFixture f;
    auto* hint = f.wizard->findChild<QLabel*>("calibrationGuidance");
    ASSERT_TRUE(hint);
    EXPECT_TRUE(hint->text().contains("Start the camera"));
    f.controller->restart();
    EXPECT_TRUE(hint->text().contains("centred"));
    f.capture(1);
    EXPECT_TRUE(hint->text().contains("Tilt is not measured"));
    const auto acceptedHint = hint->text();
    f.detector->missing = true;
    f.capture(2);
    EXPECT_EQ(hint->text(), acceptedHint);
    EXPECT_TRUE(f.controller->captureFeedback().contains("not found"));
    f.controller->reviewView(0);
    EXPECT_EQ(hint->text(), acceptedHint);
    f.controller->showLive();
    EXPECT_EQ(hint->text(), acceptedHint);
    f.controller->cancel();
    EXPECT_TRUE(hint->text().contains("Start the camera"));
    f.controller->restart();
    EXPECT_TRUE(hint->text().contains("centred"));
    f.controller->setInput("different", true);
    EXPECT_TRUE(hint->text().contains("Start the camera"));
}
TEST(CalibrationGuidanceUiTest, HelpExplainsTargetAxesQualityAndMeasurementLimits)
{
    CaptureFixture f;
    auto* toggle = f.wizard->findChild<QToolButton*>("calibrationHelpToggle");
    auto* help = f.wizard->findChild<QLabel*>("calibrationHelp");
    auto* instructions = f.wizard->findChild<QLabel*>("calibrationInstructions");
    ASSERT_TRUE(toggle); ASSERT_TRUE(help); ASSERT_TRUE(instructions);
    EXPECT_TRUE(help->isHidden());
    toggle->click();
    EXPECT_FALSE(help->isHidden());
    const auto text = help->text();
    for (const auto* phrase : {"inner corners", "25 mm", "flat", "focus", "lighting", "exposure",
            "corner regions", "Tilt about X", "Tilt about Y", "Rotate about Z", "edge-on",
            "accepted views only", "Tilt about X/Y is not measured", "redundant", "reprojection"})
        EXPECT_TRUE(text.contains(phrase)) << phrase;
    EXPECT_TRUE(instructions->text().contains("9 × 6 inner corners (10 × 7 squares)"));
    EXPECT_EQ(help->textFormat(), Qt::PlainText);
    toggle->click();
    EXPECT_TRUE(help->isHidden());
}
TEST(CalibrationGuidanceUiTest, SmallWindowKeepsWrappedHelpAndControlsAccessibleByScrolling)
{
    CaptureFixture f;
    f.wizard->show();
    f.wizard->resize(520, 480);
    f.wizard->findChild<QToolButton*>("calibrationHelpToggle")->click();
    QApplication::processEvents();
    auto* scroll = f.wizard->findChild<QScrollArea*>("calibrationScroll");
    auto* instructions = f.wizard->findChild<QLabel*>("calibrationInstructions");
    auto* help = f.wizard->findChild<QLabel*>("calibrationHelp");
    ASSERT_TRUE(scroll && instructions && help);
    EXPECT_GT(scroll->verticalScrollBar()->maximum(), 0);
    for (auto* text : {instructions, help}) {
        EXPECT_TRUE(text->sizePolicy().hasHeightForWidth());
        EXPECT_GE(text->height(), text->heightForWidth(text->width()));
    }
    // Primary actions stay outside the scrolling help/preview content.
    const QPoint position = f.button("calibrationCapture")->mapTo(f.wizard.get(), QPoint{});
    EXPECT_TRUE(f.wizard->rect().contains(QRect{position, f.button("calibrationCapture")->size()}));
    scroll->verticalScrollBar()->setValue(scroll->verticalScrollBar()->maximum());
    QApplication::processEvents();
    EXPECT_EQ(f.button("calibrationCapture")->mapTo(f.wizard.get(), QPoint{}), position);
    const auto path = qEnvironmentVariable("MICRO_ROBOT_GUIDANCE_SCREENSHOT");
    if (!path.isEmpty()) {
        scroll->ensureWidgetVisible(help, 0, 0);
        QApplication::processEvents();
        EXPECT_TRUE(f.wizard->grab().save(path));
    }
}
} // namespace

namespace {
FramePtr colourStorageFrame(std::uint64_t sequence, std::uint32_t width = 1000)
{
    auto frame = std::make_shared<Frame>(*captureFrame(sequence, width));
    frame->capturedAt = MonotonicClock::now();
    frame->pixelFormat = PixelFormat::Rgba8;
    frame->strideBytes = width * 4 + 4096;
    frame->pixels = std::make_shared<const std::vector<std::byte>>(frame->strideBytes * frame->height,
                                                               std::byte{127});
    return frame;
}
TEST(CalibrationStorageUiTest, ColourPaddingIsNotRetainedByStoredOrReviewedViews)
{
    bool detected = false;
    CaptureFixture f;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const auto& corners, bool, bool) { if (!corners.empty()) detected = true; });
    f.controller->restart();
    f.wizard->show();
    auto raw = colourStorageFrame(1);
    std::weak_ptr<const Frame> original = raw;
    f.controller->receiveFrame(raw);
    ASSERT_TRUE(processUntil([&] { return detected; }));
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1u);
    const auto& view = f.controller->session().views().front();
    EXPECT_EQ(view.frame->pixelFormat, PixelFormat::Gray8);
    EXPECT_EQ(view.frame->strideBytes, view.frame->width);
    EXPECT_EQ(view.frame->width, raw->width);
    EXPECT_EQ(view.frame->capturedAt, raw->capturedAt);
    EXPECT_EQ(f.controller->session().storedPixelBytes(), 800000u);
    raw.reset();
    f.frame(2); // Replace the intentional newest-live raw reference.
    QApplication::processEvents();
    EXPECT_TRUE(original.expired());
    f.controller->reviewView(0);
    std::weak_ptr<const Frame> review = view.frame;
    f.controller->removeView(0);
    EXPECT_EQ(f.controller->session().storedPixelBytes(), 0u);
    EXPECT_TRUE(review.expired());
}
TEST(CalibrationStorageUiTest, AllocationFailureStaysOnWorkerAndExistingViewsRemainUsable)
{
    std::atomic<bool> fail{}, onWorker{};
    CaptureFixture f{{}, {}, {}, {}, [] { return MonotonicClock::now(); },
        [&](FramePtr frame) {
            onWorker = QThread::currentThread() != QApplication::instance()->thread();
            if (fail) throw std::bad_alloc{};
            return prepareCalibrationReviewFrame(std::move(frame));
        }};
    f.controller->restart();
    f.capture(1);
    ASSERT_EQ(f.controller->session().views().size(), 1u);
    const auto bytes = f.controller->session().storedPixelBytes();
    fail = true;
    f.capture(2);
    EXPECT_TRUE(onWorker);
    EXPECT_FALSE(f.controller->busy());
    EXPECT_EQ(f.controller->session().views().size(), 1u);
    EXPECT_EQ(f.controller->session().storedPixelBytes(), bytes);
    EXPECT_TRUE(f.controller->captureFeedback().contains("allocation failed"));
    f.controller->reviewView(0);
    fail = false;
    f.capture(3);
    EXPECT_EQ(f.controller->session().views().size(), 2u);
    EXPECT_TRUE(f.wizard->findChild<QLabel*>("calibrationProgress")->text().contains("128.0 MiB"));
}
TEST(CalibrationStorageUiTest, CancelSourceResolutionRestartAndShutdownReleaseCompactReview)
{
    for (int action = 0; action < 5; ++action) {
        CaptureFixture f;
        f.controller->restart();
        f.controller->receiveFrame(colourStorageFrame(1));
        f.controller->capture();
        ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
        ASSERT_EQ(f.controller->session().views().size(), 1u);
        std::weak_ptr<const Frame> frame = f.controller->session().views().front().frame;
        switch (action) {
        case 0: f.controller->cancel(); break;
        case 1: f.controller->setInput("another", true); break;
        case 2: f.controller->receiveFrame(colourStorageFrame(2, 900)); break;
        case 3: f.controller->restart(); break;
        case 4: f.controller->shutdown(); break;
        }
        EXPECT_EQ(f.controller->session().storedPixelBytes(), 0u) << action;
        EXPECT_TRUE(frame.expired()) << action;
    }
}
TEST(CalibrationStorageUiTest, GatedPreparationDoesNotBlockGuiAndInvalidationDiscardsResult)
{
    std::promise<void> release;
    const auto gate = release.get_future().share();
    std::atomic<bool> entered{};
    bool heartbeat = false;
    CaptureFixture f{{}, {}, {}, {}, [] { return MonotonicClock::now(); },
        [&](FramePtr frame) {
            entered = true;
            gate.wait();
            return prepareCalibrationReviewFrame(std::move(frame));
        }};
    f.controller->restart();
    f.controller->receiveFrame(colourStorageFrame(1));
    f.controller->capture();
    const bool running = processUntil([&] { return entered.load(); });
    QTimer::singleShot(0, f.wizard.get(), [&] { heartbeat = true; });
    const bool responsive = processUntil([&] { return heartbeat; });
    f.controller->cancel();
    release.set_value(); // Release even if expectations fail.
    EXPECT_TRUE(running); EXPECT_TRUE(responsive);
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    EXPECT_TRUE(f.controller->session().views().empty());
    EXPECT_EQ(f.controller->session().storedPixelBytes(), 0u);
}
} // namespace

namespace {
TEST(CalibrationStorageUiTest, MissingBoardDoesNotAllocateAReviewImageOrHideTheReason)
{
    std::atomic<bool> prepared{};
    CaptureFixture f{{}, {}, {}, {}, [] { return MonotonicClock::now(); },
        [&](FramePtr frame) { prepared = true; return prepareCalibrationReviewFrame(std::move(frame)); }};
    f.detector->missing = true;
    f.controller->restart();
    f.controller->receiveFrame(colourStorageFrame(1));
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    EXPECT_FALSE(prepared);
    EXPECT_TRUE(f.controller->session().views().empty());
    EXPECT_TRUE(f.controller->captureFeedback().contains("not found"));
}
} // namespace

namespace {
TEST(CalibrationStorageUiTest, RemovedReviewHeldByRemapIsReleasedWhenTheWorkerDrains)
{
    std::promise<void> release;
    CaptureFixture f{{}, {}, std::make_unique<ControlledProfileStore>()};
    f.controller->receiveFrame(colourStorageFrame(1));
    ASSERT_TRUE(processUntil([&] { return !f.controller->profileBusy(); }));
    f.controller->restart();
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_EQ(f.controller->session().views().size(), 1u);
    std::weak_ptr<const Frame> review = f.controller->session().views().front().frame;
    f.undistorter->gate = release.get_future().share();
    f.controller->setUndistortedPreview(true);
    const bool remapping = processUntil([&] { return f.undistorter->calls > 0; });
    f.controller->removeView(0);
    EXPECT_EQ(f.controller->session().storedPixelBytes(), 0u);
    EXPECT_FALSE(review.expired()); // Only the in-flight worker may still own it.
    release.set_value();
    EXPECT_TRUE(remapping);
    EXPECT_TRUE(processUntil([&] { return review.expired(); }));
    EXPECT_TRUE(f.controller->session().views().empty());
    EXPECT_FALSE(f.controller->undistortedPreview());
}
} // namespace

namespace {
TEST(CalibrationStorageUiTest, RetryingARejectedReviewReusesOriginalDetectionWithoutRawImageRetention)
{
    bool detected = false;
    CaptureFixture f;
    QObject observer;
    QObject::connect(f.controller.get(), &CalibrationController::previewChanged, &observer,
        [&](FramePtr, const auto& corners, bool, bool) { if (!corners.empty()) detected = true; });
    f.detector->blurry = true;
    f.controller->restart();
    f.wizard->show();
    f.controller->receiveFrame(colourStorageFrame(1));
    ASSERT_TRUE(processUntil([&] { return detected; }));
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    ASSERT_TRUE(f.controller->captureFeedback().contains("blurry"));
    const auto calls = f.detector->calls.load();
    f.detector->blurry = false; // A fresh detection would now accept the converted review.
    f.controller->capture();
    ASSERT_TRUE(processUntil([&] { return !f.controller->busy(); }));
    EXPECT_EQ(f.detector->calls, calls);
    EXPECT_TRUE(f.controller->captureFeedback().contains("blurry"));
    EXPECT_TRUE(f.controller->session().views().empty());
}
} // namespace
