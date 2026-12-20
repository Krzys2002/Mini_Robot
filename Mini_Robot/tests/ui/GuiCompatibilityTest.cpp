#include "app/CalibrationController.hpp"
#include "app/CameraSelectionController.hpp"
#include "app/DesktopController.hpp"
#include "app/VisionController.hpp"
#include "infrastructure/logging/Logger.hpp"
#include "simulation/FakeCameraSourceFactory.hpp"
#include "simulation/SimulationTransport.hpp"
#include "ui/CalibrationWizard.hpp"
#include "ui/CalibrationImageView.hpp"
#include "ui/MainWindow.hpp"
#include "ManualBackends.hpp"

#include <QApplication>
#include <QComboBox>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
#include <QSet>
#include <QStackedWidget>
#include <QStyleHints>
#include <QTest>
#include <QWindow>
#include <gtest/gtest.h>

#include <chrono>
#include <iostream>
#include <memory>
#include <string>

// Portable Qt GUI checks for #130. They run on the offscreen platform in CI and,
// with MICRO_ROBOT_TEST_QPA_PLATFORM set, on a real platform plugin (xcb, wayland,
// cocoa) inside a desktop session. Input is injected at the QWindow, so platform
// event dispatch and device-pixel scaling apply; it does not pass through the
// display server, which remains a manual check.
namespace {

using namespace micro_robot;
using namespace std::chrono_literals;

// Never finds a target; the wizard only needs to open and close here.
class NoTargetDetector final : public ICalibrationDetector {
public:
    CalibrationDetection detect(const Frame&, const CalibrationTarget&) override { return {}; }
};

class NoMarkerDetector final : public IMarkerDetector {
public:
    MarkerDetections detect(const Frame&) override { return {}; }
};

// Unreachable without detected targets; present only to complete the composition.
class NoSolutionSolver final : public IIntrinsicCalibrationSolver {
public:
    IntrinsicCalibrationOutcome solve(const IntrinsicCalibrationInput&,
                                      const IntrinsicCalibrationConfig&) override
    {
        return {{}, "Not used by the GUI compatibility checks"};
    }
};

QString expectedPlatform()
{
    const auto requested = qEnvironmentVariable("MICRO_ROBOT_TEST_QPA_PLATFORM");
    return requested.isEmpty() ? QStringLiteral("offscreen") : requested.section(u':', 0, 0);
}

// The same composition as main.cpp with fake camera and transport backends.
struct GuiFixture {
    Logger logger;
    test::ManualDiscovery discovery;
    FakeCameraSourceFactory cameras; // Outlives the source owned by the controller.
    SimulationTransport transport;
    WorldModel world;
    RobotManager robots{transport, world};
    DesktopController controller{robots, world, RobotId{1}, logger.channel("controller")};
    CameraSelectionController selection{discovery, cameras, controller, logger.channel("camera")};
    CalibrationController calibration{std::make_unique<NoTargetDetector>(),
                                      std::make_unique<NoSolutionSolver>(),
                                      logger.channel("calibration")};
    VisionController vision{std::make_unique<NoMarkerDetector>(), logger.channel("vision")};
    MainWindow window{controller};
    Timestamp now{1s};

    GuiFixture()
    {
        QObject::connect(&controller, &DesktopController::calibrationInputChanged,
                         &calibration, &CalibrationController::setInput);
        window.bindVision(vision);
        window.bindCalibration(calibration);
        window.bindCameraSelection(selection);
        controller.initialize(now);
        selection.initialize();
        discovery.publish({{"camera-a", "Camera A"}, {"camera-b", "Camera B"}});
        window.show();
    }
    ~GuiFixture()
    {
        window.close();
        calibration.shutdown();
        vision.shutdown();
        controller.shutdown();
        advanceTo(now + 1ms);
        (void)QTest::qWaitFor([this] { return calibration.isStopped() && vision.isStopped(); });
    }
    void advanceTo(Timestamp at)
    {
        now = at;
        cameras.advanceTo(at);
        transport.advanceTo(at);
    }
    template <typename Widget>
    Widget* find(const char* name)
    {
        return window.findChild<Widget*>(QString::fromLatin1(name));
    }
    QLabel* label(const char* name) { return find<QLabel>(name); }
    QPushButton* button(const char* name) { return find<QPushButton>(name); }
    QComboBox* selector() { return find<QComboBox>("cameraSelector"); }
    QWindow* handle() { return window.windowHandle(); }
    // A compositor may fit the window into a smaller work area than the layout
    // minimum (Wayland), which clips the lowest controls.
    [[nodiscard]] bool clippedByScreen() const
    {
        return window.width() < window.minimumWidth() || window.height() < window.minimumHeight();
    }
    [[nodiscard]] std::string clippedReason() const
    {
        return "Platform shrank the window to " + std::to_string(window.width()) + "x"
            + std::to_string(window.height()) + ", below its minimum size "
            + std::to_string(window.minimumWidth()) + "x" + std::to_string(window.minimumHeight())
            + "; see the small-screen limitation in docs/development/gui-compatibility.md";
    }

    // Window-local logical coordinates; Qt maps them to native pixels and back.
    void click(QWidget* widget, QPoint at)
    {
        reveal(widget);
        QTest::mouseClick(handle(), Qt::LeftButton, {}, widget->mapTo(&window, at));
    }
    void key(Qt::Key key) { QTest::keyClick(handle(), key); }

    void reveal(QWidget* widget)
    {
        for (auto* parent = widget->parentWidget(); parent; parent = parent->parentWidget()) {
            if (auto* scroll = qobject_cast<QScrollArea*>(parent)) scroll->ensureWidgetVisible(widget);
        }
        QApplication::processEvents();
    }

    QList<QWidget*> cameraControls()
    {
        QList<QWidget*> widgets;
        for (const char* name : {"applicationStatus", "cameraStatus"}) {
            widgets.push_back(label(name));
        }
        widgets.push_back(selector());
        for (const char* name : {"openCalibration", "openVisionDebug", "openRobotControl",
                                 "startCamera", "stopCamera", "manualStop", "emergencyStop"}) {
            widgets.push_back(button(name));
        }
        return widgets;
    }
};

// Asserts that every control is shown inside the window at no less than the
// minimum size its style and font require.
void expectControlsUsable(GuiFixture& fixture)
{
    const QRect bounds = fixture.window.rect();
    for (QWidget* widget : fixture.cameraControls()) {
        ASSERT_NE(widget, nullptr);
        SCOPED_TRACE(widget->objectName().toStdString());
        EXPECT_TRUE(widget->isVisibleTo(&fixture.window));
        fixture.reveal(widget);
        const QRect geometry{widget->mapTo(&fixture.window, QPoint{}), widget->size()};
        EXPECT_TRUE(bounds.contains(geometry));
        const QSize minimum = widget->minimumSizeHint();
        EXPECT_GE(widget->width(), minimum.width());
        EXPECT_GE(widget->height(), minimum.height());
    }
}

// Counts paints that reach the platform backing store.
class PaintCounter final : public QObject {
public:
    explicit PaintCounter(QWidget& widget) { widget.installEventFilter(this); }
    int paints{};

protected:
    bool eventFilter(QObject*, QEvent* event) override
    {
        if (event->type() == QEvent::Paint) ++paints;
        return false;
    }
};

TEST(GuiCompatibilityTest, MainWindowStartsOnTheRequestedPlatform)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    const QString platform = QGuiApplication::platformName();
    const QScreen* screen = fixture.handle()->screen();
    ASSERT_NE(screen, nullptr);
    std::cout << "[ GUI      ] platform=" << platform.toStdString()
              << " devicePixelRatio=" << fixture.window.devicePixelRatioF()
              << " screen=" << screen->size().width() << 'x' << screen->size().height()
              << " available=" << screen->availableSize().width() << 'x'
              << screen->availableSize().height() << " logicalDpi=" << screen->logicalDotsPerInch()
              << " window=" << fixture.window.width() << 'x' << fixture.window.height()
              << " minimum=" << fixture.window.minimumWidth() << 'x'
              << fixture.window.minimumHeight() << '\n';
    ::testing::Test::RecordProperty("platform", platform.toStdString());
    ::testing::Test::RecordProperty("devicePixelRatio",
                                    std::to_string(fixture.window.devicePixelRatioF()));

    EXPECT_EQ(platform, expectedPlatform());
    EXPECT_TRUE(fixture.label("applicationStatus")->text().contains(QStringLiteral("Ready")));
    EXPECT_TRUE(fixture.selector()->isEnabled());
    EXPECT_EQ(fixture.selector()->count(), 2);
    if (fixture.clippedByScreen()) GTEST_SKIP() << fixture.clippedReason();
    expectControlsUsable(fixture);
}

TEST(GuiCompatibilityTest, SelectingALongCameraNameKeepsTheSidebarAndPreviewWidths)
{
    GuiFixture fixture;
    const auto name = QStringLiteral("High resolution tabletop camera ").repeated(5);
    fixture.discovery.publish({{"camera-wide", name.toStdString()}});
    ASSERT_TRUE(QTest::qWaitFor([&] { return fixture.selector()->findData("camera-wide") >= 0; }));
    auto* sidebar = fixture.find<QWidget>("workspaceSidebar");
    auto* preview = fixture.find<QWidget>("mainCameraPreview");
    ASSERT_TRUE(sidebar && preview);
    const auto sidebarWidth = sidebar->width();
    const auto previewWidth = preview->width();

    fixture.selection.selectCamera(QStringLiteral("camera-wide"));
    ASSERT_TRUE(QTest::qWaitFor([&] { return fixture.label("selectedCamera")->isVisible(); }));
    EXPECT_EQ(sidebar->width(), sidebarWidth);
    EXPECT_EQ(preview->width(), previewWidth);
    EXPECT_LE(fixture.selector()->width(), sidebarWidth);
    for (const char* label : {"selectedCamera", "activeCamera"}) {
        const auto* detail = fixture.label(label);
        ASSERT_TRUE(detail && detail->isVisible());
        EXPECT_GE(detail->height(), detail->heightForWidth(detail->width()));
        EXPECT_LE(detail->width(), sidebarWidth);
    }
}

TEST(GuiCompatibilityTest, ResizedWindowKeepsControlsUsableAndRepaints)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    if (fixture.clippedByScreen()) GTEST_SKIP() << fixture.clippedReason();
    PaintCounter painted{*fixture.window.centralWidget()};
    const QSize minimum = fixture.window.minimumSize();
    ASSERT_FALSE(minimum.isEmpty());
    const QSize available = fixture.handle()->screen()->availableSize() * 0.9;
    const QSize larger = (fixture.window.size() + QSize{240, 180}).boundedTo(available);

    // A request below the layout minimum is clamped instead of compressing controls.
    for (const QSize requested : {larger, QSize{200, 150}, fixture.window.size()}) {
        SCOPED_TRACE(std::to_string(requested.width()) + "x" + std::to_string(requested.height()));
        const QSize expected = requested.expandedTo(minimum);
        const bool resized = fixture.window.size() != expected;
        const int paintsBefore = painted.paints;
        fixture.window.resize(requested);
        EXPECT_TRUE(QTest::qWaitFor([&] { return fixture.window.size() == expected; }));
        if (resized) EXPECT_TRUE(QTest::qWaitFor([&] { return painted.paints > paintsBefore; }));
        EXPECT_TRUE(fixture.handle()->isExposed());
        expectControlsUsable(fixture);

        // Rendering uses the window's device-pixel ratio and produces visible content.
        const QPixmap rendered = fixture.window.grab();
        EXPECT_DOUBLE_EQ(rendered.devicePixelRatio(), fixture.window.devicePixelRatioF());
        EXPECT_EQ(rendered.size(), fixture.window.size() * fixture.window.devicePixelRatioF());
        const QImage image = rendered.toImage();
        QSet<QRgb> colors;
        for (int y = 0; y < image.height(); y += 4) {
            for (int x = 0; x < image.width(); x += 4) colors.insert(image.pixel(x, y));
        }
        EXPECT_GT(colors.size(), 2);
    }
}

TEST(GuiCompatibilityTest, ScrollingAMenuKeepsTheCameraAndSafetyControlsInPlace)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    fixture.window.resize(fixture.window.minimumSize());
    QApplication::processEvents();
    if (fixture.clippedByScreen()) GTEST_SKIP() << fixture.clippedReason();

    auto* sidebar = fixture.find<QStackedWidget>("workspaceSidebar");
    auto* camera = fixture.find<CameraImageView>("mainCameraPreview");
    auto* stop = fixture.button("manualStop");
    auto* emergency = fixture.button("emergencyStop");
    ASSERT_TRUE(sidebar && camera && stop && emergency);
    auto* menu = qobject_cast<QScrollArea*>(sidebar->currentWidget());
    ASSERT_NE(menu, nullptr);
    auto* scrollbar = menu->verticalScrollBar();
    ASSERT_GT(scrollbar->maximum(), 0);

    const auto position = [&fixture](QWidget* widget) { return widget->mapTo(&fixture.window, QPoint{}); };
    const auto before = position(camera);
    const auto stopBefore = position(stop);
    const auto emergencyBefore = position(emergency);
    scrollbar->setValue(scrollbar->maximum());
    QApplication::processEvents();
    EXPECT_EQ(position(camera), before);
    EXPECT_EQ(position(stop), stopBefore);
    EXPECT_EQ(position(emergency), emergencyBefore);
    EXPECT_TRUE(fixture.window.rect().contains(QRect{position(stop), stop->size()}));
    EXPECT_TRUE(fixture.window.rect().contains(QRect{position(emergency), emergency->size()}));
}

TEST(GuiCompatibilityTest, MouseClicksDriveCameraAndRobotControls)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    if (fixture.clippedByScreen()) GTEST_SKIP() << fixture.clippedReason();
    auto* robotPage = fixture.button("openRobotControl");
    auto* back = fixture.button("workspaceBack");
    ASSERT_TRUE(robotPage && back);
    fixture.click(robotPage, robotPage->rect().center());
    auto* connect = fixture.button("connectRobot");
    auto* disconnect = fixture.button("disconnectRobot");
    ASSERT_TRUE(connect && disconnect && connect->isVisible() && disconnect->isVisible());

    // A disabled button ignores clicks.
    fixture.click(disconnect, disconnect->rect().center());
    fixture.advanceTo(Timestamp{1s + 100ms});
    EXPECT_EQ(fixture.label("connectionStatus")->text(), QStringLiteral("Disconnected"));

    // Clicks one logical pixel inside opposite corners still hit the button.
    fixture.click(connect, {1, 1});
    fixture.advanceTo(Timestamp{1s + 200ms});
    EXPECT_EQ(fixture.label("connectionStatus")->text(), QStringLiteral("Connected"));
    EXPECT_FALSE(connect->isEnabled());
    ASSERT_TRUE(disconnect->isEnabled());
    fixture.click(disconnect, {disconnect->width() - 2, disconnect->height() - 2});
    fixture.advanceTo(Timestamp{1s + 300ms});
    EXPECT_EQ(fixture.label("connectionStatus")->text(), QStringLiteral("Disconnected"));

    // Releasing outside the button cancels the press.
    fixture.reveal(connect);
    const QPoint inside = connect->mapTo(&fixture.window, connect->rect().center());
    const QPoint outside = connect->mapTo(&fixture.window, QPoint{connect->width() / 2, -4});
    QTest::mousePress(fixture.handle(), Qt::LeftButton, {}, inside);
    QTest::mouseMove(fixture.handle(), outside);
    QTest::mouseRelease(fixture.handle(), Qt::LeftButton, {}, outside);
    fixture.advanceTo(Timestamp{1s + 400ms});
    EXPECT_EQ(fixture.label("connectionStatus")->text(), QStringLiteral("Disconnected"));

    // A camera chosen by the operator can be started and stopped with the mouse.
    fixture.click(back, back->rect().center());
    fixture.selector()->setFocus(Qt::MouseFocusReason);
    fixture.key(Qt::Key_Down);
    ASSERT_TRUE(fixture.button("startCamera")->isEnabled());
    fixture.click(fixture.button("startCamera"), fixture.button("startCamera")->rect().center());
    fixture.advanceTo(Timestamp{1s + 500ms});
    EXPECT_EQ(fixture.label("cameraStatus")->text(), QStringLiteral("Streaming"));
    EXPECT_TRUE(fixture.label("selectedCamera")->isVisible());
    EXPECT_TRUE(fixture.label("activeCamera")->isVisible());
    EXPECT_TRUE(fixture.label("frameDescription")->isVisible());
    fixture.click(fixture.button("stopCamera"), fixture.button("stopCamera")->rect().center());
    fixture.advanceTo(Timestamp{1s + 600ms});
    EXPECT_EQ(fixture.label("cameraStatus")->text(), QStringLiteral("Stopped"));
}

TEST(GuiCompatibilityTest, KeyboardSelectsCamerasAndActivatesFocusedButtons)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));

    // Arrow keys on the closed drop-down choose cameras without opening a popup.
    fixture.selector()->setFocus(Qt::TabFocusReason);
    fixture.key(Qt::Key_Down);
    EXPECT_EQ(fixture.label("activeCamera")->text(), QStringLiteral("Camera A (simulated feed)"));
    fixture.key(Qt::Key_Down);
    EXPECT_EQ(fixture.label("activeCamera")->text(), QStringLiteral("Camera B (simulated feed)"));
    fixture.key(Qt::Key_Up);
    EXPECT_EQ(fixture.label("activeCamera")->text(), QStringLiteral("Camera A (simulated feed)"));
    EXPECT_EQ(fixture.selector()->currentData().toString(), QStringLiteral("camera-a"));

    // Space activates the focused button.
    fixture.button("startCamera")->setFocus(Qt::TabFocusReason);
    fixture.key(Qt::Key_Space);
    fixture.advanceTo(Timestamp{1s + 100ms});
    EXPECT_EQ(fixture.label("cameraStatus")->text(), QStringLiteral("Streaming"));
    fixture.button("openRobotControl")->setFocus(Qt::TabFocusReason);
    fixture.key(Qt::Key_Space);
    fixture.button("connectRobot")->setFocus(Qt::TabFocusReason);
    fixture.key(Qt::Key_Space);
    fixture.advanceTo(Timestamp{1s + 200ms});
    EXPECT_EQ(fixture.label("connectionStatus")->text(), QStringLiteral("Connected"));
}

TEST(GuiCompatibilityTest, RobotConnectionControlsStayInTheBottomBarAcrossWorkspaces)
{
    GuiFixture fixture;
    auto* bar = fixture.find<QWidget>("workspaceSafetyBar");
    ASSERT_TRUE(bar);
    const auto verify = [&] {
        for (const char* name : {"robotSelector", "scanRobots", "connectRobot", "disconnectRobot",
                                 "connectionStatus", "manualStop", "emergencyStop"}) {
            auto* control = fixture.find<QWidget>(name);
            ASSERT_TRUE(control && control->isVisible());
            EXPECT_TRUE(bar->isAncestorOf(control));
            EXPECT_TRUE(fixture.window.rect().contains(QRect{control->mapTo(&fixture.window, QPoint{}), control->size()}));
        }
    };
    verify();
    fixture.button("openRobotControl")->click();
    QApplication::processEvents();
    verify();
    fixture.button("workspaceBack")->click();
    fixture.button("openVisionDebug")->click();
    QApplication::processEvents();
    verify();
}

TEST(GuiCompatibilityTest, TabStaysWithinVisibleEnabledControlsIncludingBack)
{
    if (QGuiApplication::styleHints()->tabFocusBehavior() != Qt::TabFocusAllControls) {
        // For example macOS without keyboard navigation: buttons take no Tab focus.
        GTEST_SKIP() << "Platform keeps Tab focus on text and list controls";
    }
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    fixture.button("openRobotControl")->click();
    auto* back = fixture.button("workspaceBack");
    auto* connect = fixture.button("connectRobot");
    ASSERT_TRUE(back && back->isVisible() && connect && connect->isEnabled());
    back->setFocus(Qt::TabFocusReason);
    QSet<QWidget*> visited{back};
    QList<QWidget*> focusOrder{back};
    QWidget* previous = nullptr;
    for (;;) {
        previous = fixture.window.focusWidget();
        fixture.key(Qt::Key_Tab);
        auto* current = fixture.window.focusWidget();
        ASSERT_NE(current, nullptr);
        if (current == back) break;
        EXPECT_TRUE(current->isVisibleTo(&fixture.window));
        EXPECT_TRUE(current->isEnabled());
        ASSERT_FALSE(visited.contains(current)) << "Tab focus cycled without returning to Back";
        visited.insert(current);
        focusOrder.push_back(current);
    }
    const auto selectorIndex = focusOrder.indexOf(fixture.find<QComboBox>("robotSelector"));
    const auto scanIndex = focusOrder.indexOf(fixture.button("scanRobots"));
    const auto connectIndex = focusOrder.indexOf(connect);
    EXPECT_GT(selectorIndex, 0);
    EXPECT_GT(scanIndex, selectorIndex);
    EXPECT_GT(connectIndex, scanIndex);
    for (const char* name : {"scanRobots", "connectRobot", "disconnectRobot", "manualForward",
                             "manualBackward", "manualLeft", "manualRight", "clearEmergencyStop"}) {
        auto* button = fixture.button(name);
        ASSERT_TRUE(button && button->isVisibleTo(&fixture.window));
        fixture.reveal(button);
        EXPECT_TRUE(fixture.window.rect().contains(QRect{button->mapTo(&fixture.window, QPoint{}), button->size()}));
        EXPECT_GE(button->width(), button->minimumSizeHint().width());
    }
    QTest::keyClick(fixture.handle(), Qt::Key_Backtab, Qt::ShiftModifier);
    EXPECT_EQ(fixture.window.focusWidget(), previous);
}

TEST(GuiCompatibilityTest, CalibrationUsesTheMainWindowAndBackReturnsToCamera)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    auto* openCalibration = fixture.button("openCalibration");
    auto* wizard = fixture.window.findChild<CalibrationWizard*>();
    ASSERT_NE(wizard, nullptr);
    EXPECT_FALSE(openCalibration->isEnabled());
    openCalibration->click();
    EXPECT_FALSE(wizard->isVisible());

    fixture.selector()->setFocus(Qt::TabFocusReason);
    fixture.key(Qt::Key_Down);
    ASSERT_TRUE(fixture.button("startCamera")->isEnabled());
    fixture.button("startCamera")->click();
    EXPECT_FALSE(openCalibration->isEnabled()); // Still starting.
    fixture.advanceTo(Timestamp{1s + 100ms});
    ASSERT_TRUE(openCalibration->isEnabled());
    fixture.click(openCalibration, openCalibration->rect().center());
    auto* chooseCamera = fixture.button("chooseCameraCalibration");
    ASSERT_TRUE(chooseCamera && chooseCamera->isVisible());
    fixture.click(chooseCamera, chooseCamera->rect().center());
    ASSERT_TRUE(QTest::qWaitFor([&] { return wizard->isVisible(); }));
    EXPECT_FALSE(wizard->isWindow());
    EXPECT_EQ(wizard->window(), &fixture.window);

    auto* restartCapture = wizard->findChild<QPushButton*>("calibrationRestart");
    auto* image = wizard->findChild<CameraImageView*>();
    auto* back = fixture.button("workspaceBack");
    ASSERT_TRUE(restartCapture && image && back && back->isVisible());
    EXPECT_LT(restartCapture->mapTo(&fixture.window, restartCapture->rect().topRight()).x(),
        image->mapTo(&fixture.window, QPoint{}).x());
    EXPECT_TRUE(restartCapture->isEnabled());
    fixture.controller.stopCamera();
    EXPECT_FALSE(openCalibration->isEnabled());
    EXPECT_FALSE(restartCapture->isEnabled());
    fixture.advanceTo(Timestamp{1s + 200ms});
    fixture.controller.startCamera();
    fixture.advanceTo(Timestamp{1s + 300ms});
    EXPECT_TRUE(openCalibration->isEnabled());
    EXPECT_TRUE(restartCapture->isEnabled());

    fixture.click(back, back->rect().center());
    EXPECT_FALSE(wizard->isVisible());
    EXPECT_TRUE(chooseCamera->isVisible());
    auto* preview = fixture.find<CameraImageView>("mainCameraPreview");
    ASSERT_TRUE(preview && preview->isVisible());
    fixture.click(chooseCamera, chooseCamera->rect().center());
    ASSERT_TRUE(wizard->isVisible());

    // Closing through the platform window, as a window-manager close does.
    fixture.handle()->close();
    EXPECT_TRUE(QTest::qWaitFor([&] { return !fixture.window.isVisible(); }));
    EXPECT_FALSE(wizard->isVisible());
}

TEST(GuiCompatibilityTest, ScaleFactorSetsTheDevicePixelRatio)
{
    GuiFixture fixture;
    ASSERT_TRUE(QTest::qWaitForWindowExposed(&fixture.window));
    const qreal ratio = fixture.window.devicePixelRatioF();
    EXPECT_DOUBLE_EQ(ratio, fixture.handle()->devicePixelRatio());
    bool numeric = false;
    const qreal factor = qEnvironmentVariable("QT_SCALE_FACTOR").toDouble(&numeric);
    if (numeric && factor > 0 && expectedPlatform() == QStringLiteral("offscreen")) {
        // The offscreen screen reports a native ratio of 1.
        EXPECT_NEAR(ratio, factor, 1e-9);
    } else {
        EXPECT_GE(ratio, 1.0);
    }
    // Layout is in logical pixels; the pixel buffer follows the ratio.
    const QImage image = fixture.window.grab().toImage();
    EXPECT_EQ(image.size(), fixture.window.size() * ratio);
    if (fixture.clippedByScreen()) GTEST_SKIP() << fixture.clippedReason();
    expectControlsUsable(fixture);
}

} // namespace
