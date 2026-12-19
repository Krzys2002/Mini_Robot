#include "ui/MainWindow.hpp"
#include "ui/RobotControlPanel.hpp"
#include "ui/ObstacleDetectionPanel.hpp"
#include "ui/RobotKeepOutPanel.hpp"
#include "ui/ObstacleEditorPanel.hpp"
#include "ui/VisualControlPanel.hpp"
#include "ui/CalibrationImageView.hpp"
#include <QScrollArea>
#include "ui/CalibrationFlow.hpp"
#include <QCloseEvent>
#include "ui/VisionDebugView.hpp"
#include "ui/TopViewDialog.hpp"
#include "ui/WorldModelCanvas.hpp"
#include "app/CalibrationController.hpp"
#include "app/WorkspaceCalibrationController.hpp"
#include "app/VisionController.hpp"
#include "app/CameraSelectionController.hpp"
#include "app/DesktopController.hpp"

#include <QComboBox>
#include <QCheckBox>
#include <QDialog>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStandardItemModel>
#include <QSplitter>
#include <QStatusBar>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTabBar>
#include <QTimer>
#include <QVBoxLayout>

#include <array>
#include <algorithm>
#include <string_view>

namespace micro_robot {
namespace {
QGroupBox* createWorldModelPanel(DesktopController& controller, QWidget* parent)
{
    auto* worldGroup = new QGroupBox(QStringLiteral("World Model View"), parent);
    worldGroup->setObjectName(QStringLiteral("worldModelView"));
    auto* worldLayout = new QVBoxLayout(worldGroup);
    auto* worldDescription = new QLabel(QStringLiteral("No registered robots"), worldGroup);
    worldDescription->setObjectName(QStringLiteral("worldDescription"));
    worldDescription->setWordWrap(true);
    auto* convention = new QLabel(QStringLiteral(
        "Tabletop frame: explicit calibrated origin (0, 0) m; +X → right, +Y ↑ up in World Model View.\n"
        "Heading: 0 rad along +X; positive counterclockwise (CCW)."), worldGroup);
    convention->setObjectName(QStringLiteral("worldCoordinateConvention"));
    convention->setWordWrap(true);
    auto* workspaceDescription = new QLabel(QStringLiteral("Workspace dimensions not configured"), worldGroup);
    workspaceDescription->setObjectName(QStringLiteral("workspaceDescription"));
    workspaceDescription->setWordWrap(true);
    workspaceDescription->setTextFormat(Qt::PlainText);
    // Wrapped labels must retain their text height when the window is resized.
    for (auto* label : {convention, workspaceDescription, worldDescription}) {
        auto policy = label->sizePolicy();
        policy.setVerticalPolicy(QSizePolicy::Minimum);
        label->setSizePolicy(policy);
    }
    worldLayout->addWidget(convention);
    worldLayout->addWidget(workspaceDescription);
    worldLayout->addWidget(worldDescription);
    QObject::connect(&controller, &DesktopController::worldDescriptionChanged, worldDescription, &QLabel::setText);
    QObject::connect(&controller, &DesktopController::workspaceDescriptionChanged, workspaceDescription, &QLabel::setText);
    return worldGroup;
}
void wrapCameraDetail(QLabel* label)
{
    label->setWordWrap(true);
    auto policy = label->sizePolicy();
    policy.setHorizontalPolicy(QSizePolicy::Ignored);
    policy.setVerticalPolicy(QSizePolicy::Minimum);
    label->setSizePolicy(policy);
}

QScrollArea* scrollableSidebar(QWidget* content, QWidget* parent, bool fill = false)
{
    auto* scroll = new QScrollArea(parent);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setFocusPolicy(Qt::NoFocus);
    if (fill) {
        scroll->setWidget(content);
    } else {
        auto* wrapper = new QWidget(scroll);
        auto* layout = new QVBoxLayout(wrapper);
        layout->setContentsMargins(0, 0, 8, 0);
        layout->addWidget(content);
        layout->addStretch();
        scroll->setWidget(wrapper);
    }
    return scroll;
}
} // namespace

MainWindow::MainWindow(DesktopController& controller, QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle(QStringLiteral("Micro Robot"));
    resize(1180, 800);

    auto* central = new QWidget(this);
    auto* rootLayout = new QVBoxLayout(central);
    rootLayout->setContentsMargins(16, 12, 16, 10);
    rootLayout->setSpacing(10);

    auto* host = new QWidget(central);
    host->setObjectName(QStringLiteral("workspaceDialogHost"));
    auto* hostLayout = new QVBoxLayout(host);
    hostLayout->setContentsMargins(0, 0, 0, 0);
    hostLayout->setSpacing(10);
    rootLayout->addWidget(host, 1);

    auto* header = new QHBoxLayout;
    back_ = new QPushButton(QStringLiteral("← Back"), host);
    back_->setObjectName(QStringLiteral("workspaceBack"));
    back_->setAccessibleName(QStringLiteral("Back"));
    workspaceTitle_ = new QLabel(host);
    workspaceTitle_->setObjectName(QStringLiteral("workspaceTitle"));
    auto titleFont = workspaceTitle_->font();
    titleFont.setPointSizeF(titleFont.pointSizeF() * 1.45);
    titleFont.setBold(true);
    workspaceTitle_->setFont(titleFont);
    header->addWidget(back_);
    header->addWidget(workspaceTitle_, 1);
    hostLayout->addLayout(header);

    workspacePages_ = new QStackedWidget(host);
    hostLayout->addWidget(workspacePages_, 1);
    auto* splitter = new QSplitter(Qt::Horizontal, workspacePages_);
    splitter->setChildrenCollapsible(false);
    splitter->setHandleWidth(12);
    splitWorkspace_ = splitter;
    sidebarPages_ = new QStackedWidget(splitter);
    sidebarPages_->setObjectName(QStringLiteral("workspaceSidebar"));
    sidebarPages_->setMinimumWidth(355);
    sidebarPages_->setMaximumWidth(480);
    splitter->addWidget(sidebarPages_);
    workspaceViews_ = new QStackedWidget(splitter);
    workspaceViews_->setObjectName(QStringLiteral("workspaceViews"));
    splitter->addWidget(workspaceViews_);
    splitter->setStretchFactor(1, 1);
    splitter->setSizes({355, 790});
    workspacePages_->addWidget(splitWorkspace_);

    auto* content = new QWidget;
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(0, 0, 8, 0);
    layout->setSpacing(12);
    auto* applicationStatus = new QLabel(QStringLiteral("Starting…"), content);
    applicationStatus->setObjectName(QStringLiteral("applicationStatus"));
    applicationStatus->setWordWrap(true);
    layout->addWidget(applicationStatus);

    auto* cameraGroup = new QGroupBox(QStringLiteral("Camera"), content);
    auto* cameraLayout = new QVBoxLayout(cameraGroup);
    cameraSelector_ = new QComboBox(cameraGroup);
    cameraSelector_->setObjectName(QStringLiteral("cameraSelector"));
    cameraSelector_->setMinimumContentsLength(18);
    cameraSelector_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    cameraSelector_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    cameraSelector_->setPlaceholderText(QStringLiteral("Looking for cameras…"));
    cameraSelector_->setEnabled(false);
    cameraSelector_->setAccessibleName(QStringLiteral("Camera selection"));
    selectedCamera_ = new QLabel(QStringLiteral("No camera selected"), cameraGroup);
    selectedCamera_->hide();
    selectedCamera_->setObjectName(QStringLiteral("selectedCamera"));
    selectedCamera_->setTextFormat(Qt::PlainText);
    wrapCameraDetail(selectedCamera_);
    cameraLayout->addWidget(cameraSelector_);
    cameraLayout->addWidget(selectedCamera_);
    auto* activeCamera = new QLabel(QStringLiteral("No camera selected"), cameraGroup);
    activeCamera->setObjectName(QStringLiteral("activeCamera"));
    activeCamera->setTextFormat(Qt::PlainText);
    wrapCameraDetail(activeCamera);
    activeCamera->hide();
    auto* cameraStatus = new QLabel(QStringLiteral("No camera selected"), cameraGroup);
    cameraStatus->setObjectName(QStringLiteral("cameraStatus"));
    wrapCameraDetail(cameraStatus);
    auto* frameDescription = new QLabel(QStringLiteral("No frames received"), cameraGroup);
    frameDescription->setObjectName(QStringLiteral("frameDescription"));
    wrapCameraDetail(frameDescription);
    frameDescription->hide();
    auto* cameraButtons = new QHBoxLayout;
    startCamera_ = new QPushButton(QStringLiteral("Start camera"), cameraGroup);
    startCamera_->setObjectName(QStringLiteral("startCamera"));
    stopCamera_ = new QPushButton(QStringLiteral("Stop camera"), cameraGroup);
    stopCamera_->setObjectName(QStringLiteral("stopCamera"));
    startCamera_->setMinimumHeight(startCamera_->sizeHint().height());
    stopCamera_->setMinimumHeight(stopCamera_->sizeHint().height());
    startCamera_->setEnabled(false);
    stopCamera_->setEnabled(false);
    cameraButtons->addWidget(startCamera_);
    cameraButtons->addWidget(stopCamera_);
    cameraLayout->addWidget(activeCamera);
    cameraLayout->addWidget(cameraStatus);
    cameraLayout->addWidget(frameDescription);
    cameraLayout->addLayout(cameraButtons);
    auto* manualExposure = new QCheckBox(QStringLiteral("Manual exposure (15.6 ms)"), cameraGroup);
    manualExposure->setObjectName(QStringLiteral("cameraManualExposure"));
    manualExposure->setToolTip(QStringLiteral("Available while this USB camera is streaming. Clear to restore automatic exposure."));
    manualExposure->hide();
    connect(manualExposure, &QCheckBox::clicked, &controller, &DesktopController::setManualCameraExposure);
    connect(&controller, &DesktopController::cameraExposureChanged, manualExposure,
        [manualExposure](CameraExposureState state, bool canChange) {
            const QSignalBlocker blocker(manualExposure);
            manualExposure->setVisible(state != CameraExposureState::Unsupported);
            manualExposure->setEnabled(canChange);
            manualExposure->setChecked(state == CameraExposureState::Manual || state == CameraExposureState::Unknown);
        });
    layout->addWidget(cameraGroup);

    navigation_ = new QVBoxLayout;
    navigation_->setSpacing(6);
    layout->addLayout(navigation_);
    layout->addStretch();
    homeSidebar_ = scrollableSidebar(content, sidebarPages_, true);
    sidebarPages_->addWidget(homeSidebar_);

    cameraView_ = new QWidget(workspaceViews_);
    auto* cameraViewLayout = new QVBoxLayout(cameraView_);
    cameraViewLayout->setContentsMargins(0, 0, 0, 0);
    auto* image = new CameraImageView(cameraView_);
    image->setObjectName(QStringLiteral("mainCameraPreview"));
    image->setAccessibleName(QStringLiteral("Live camera preview"));
    image->setEmptyMessage(QStringLiteral("Start the camera to see the live feed"));
    image->setImageAppearance(QColor{25, 28, 33}, true);
    cameraViewLayout->addWidget(image->createControls(cameraView_));
    cameraViewLayout->addWidget(image, 1);
    workspaceViews_->addWidget(cameraView_);
    auto* expiry = new QTimer(image);
    expiry->setSingleShot(true);
    expiry->setInterval(CameraFrameTimeout);
    const auto presentLiveFrame = [this, image](const FramePtr& frame) {
        image->setFrame(frame);
        if (calibrationFlow_) calibrationFlow_->receiveLiveFrame(frame);
    };
    connect(expiry, &QTimer::timeout, image, [presentLiveFrame] { presentLiveFrame({}); });
    connect(&controller, &DesktopController::frameAvailable, image, [presentLiveFrame, expiry](const FramePtr& frame) {
        presentLiveFrame(frame);
        expiry->start();
    });
    connect(&controller, &DesktopController::cameraInputChanged, image, [presentLiveFrame, expiry] {
        expiry->stop();
        presentLiveFrame({});
    });

    auto* worldView = new QWidget(workspaceViews_);
    worldView->setObjectName(QStringLiteral("worldModelViewDialog"));
    auto* worldLayout = new QVBoxLayout(worldView);
    worldLayout->setContentsMargins(0, 0, 0, 0);
    worldLayout->addWidget(new WorldModelCanvas(controller, worldView));
    workspaceViews_->addWidget(worldView);
    auto* worldSidebar = scrollableSidebar(createWorldModelPanel(controller, nullptr), sidebarPages_);
    sidebarPages_->addWidget(worldSidebar);
    auto* openWorld = addWorkspaceAction(QStringLiteral("World model"), "openWorldView");
    connect(&controller, &DesktopController::worldDescriptionChanged, openWorld, &QPushButton::setToolTip);
    connect(openWorld, &QPushButton::clicked,
        this, [this, worldSidebar, worldView] {
            showWorkspace(QStringLiteral("World model"), worldSidebar, worldView);
        });

    auto* safetyBar = new QWidget(central);
    safetyBar->setObjectName(QStringLiteral("workspaceSafetyBar"));
    auto* robotPanel = new RobotControlPanel(controller, this, safetyBar);
    auto* robotsSidebar = scrollableSidebar(robotPanel, sidebarPages_);
    sidebarPages_->addWidget(robotsSidebar);
    connect(addWorkspaceAction(QStringLiteral("Robot connection and manual drive"), "openRobotControl"),
        &QPushButton::clicked, this, [this, robotsSidebar] {
            showWorkspace(QStringLiteral("Robot control"), robotsSidebar, cameraView_);
        });
    auto* connectionSummary = new QLabel(QStringLiteral("Disconnected"), safetyBar);
    connectionSummary->setObjectName(QStringLiteral("workspaceConnectionSummary"));
    connectionSummary->setWordWrap(true);
    static_cast<QHBoxLayout*>(safetyBar->layout())->insertWidget(0, connectionSummary, 1);
    connect(&controller, &DesktopController::connectionStatusChanged, connectionSummary,
        [connectionSummary](const QString& text, bool, bool) { connectionSummary->setText(text); });
    connect(&controller, &DesktopController::telemetryDescriptionChanged,
        connectionSummary, &QLabel::setToolTip);
    rootLayout->addWidget(safetyBar);
    connect(back_, &QPushButton::clicked, this, [this] {
        if (calibrationActive_) calibrationFlow_->navigateBack();
        else showHome();
    });
    setCentralWidget(central);
    showHome();

    // activated fires for user choices only, never for programmatic updates.
    connect(cameraSelector_, &QComboBox::activated, this, [this](int index) {
        const auto id = cameraSelector_->itemData(index).toString();
        if (id == selectedCameraId_) return;
        if (calibrationFlow_ && !calibrationFlow_->confirmCameraChange()) {
            cameraSelector_->setCurrentIndex(cameraSelector_->findData(selectedCameraId_));
            return;
        }
        emit cameraSelectionRequested(id);
    });
    connect(startCamera_, &QPushButton::clicked, this, &MainWindow::cameraStartRequested);
    connect(stopCamera_, &QPushButton::clicked, this, [this] {
        if (!calibrationFlow_ || calibrationFlow_->confirmCameraChange()) emit cameraStopRequested();
    });
    connect(this, &MainWindow::cameraStartRequested, &controller, &DesktopController::startCamera);
    connect(this, &MainWindow::cameraStopRequested, &controller, &DesktopController::stopCamera);

    connect(&controller, &DesktopController::applicationStatusChanged,
            applicationStatus, &QLabel::setText);
    connect(&controller, &DesktopController::frameDescriptionChanged,
            frameDescription, &QLabel::setText);
    connect(&controller, &DesktopController::activeCameraChanged, this,
            [activeCamera, frameDescription](const QString& description, bool available) {
        activeCamera->setText(description);
        activeCamera->setVisible(available);
        frameDescription->setVisible(available);
    });
    connect(&controller, &DesktopController::cameraStatusChanged, this,
            [cameraStatus](const QString& status, bool) { cameraStatus->setText(status); });
    connect(&controller, &DesktopController::cameraActionsChanged, this,
            [this](bool canStart, bool canStop) {
        startCamera_->setEnabled(canStart);
        stopCamera_->setEnabled(canStop);
    });
    connect(&controller, &DesktopController::errorOccurred, this, [this](const QString& message) {
        statusBar()->showMessage(message);
    });
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    if (calibrationFlow_ && !calibrationFlow_->close()) {
        event->ignore();
        return;
    }
    QMainWindow::closeEvent(event);
}

QPushButton* MainWindow::addWorkspaceAction(const QString& text, const char* name)
{
    auto* action = new QPushButton(text, homeSidebar_);
    action->setObjectName(QString::fromLatin1(name));
    action->setMinimumHeight(34);
    action->setStyleSheet(QStringLiteral(
        "QPushButton { text-align: left; padding: 5px 12px; border: 1px solid palette(mid); "
        "border-radius: 6px; background: palette(button); }"
        "QPushButton:hover { border-color: palette(highlight); }"
        "QPushButton:focus { border-color: palette(highlight); }"
        "QPushButton:pressed { background: palette(mid); }"));
    constexpr std::array<std::string_view, 8> order{
        "openCalibration", "openRobotControl", "openVisualControl", "openObstacles",
        "openTopView", "openWorldView", "openVisionDebug", "openCalibrationUiPreview"};
    const auto rank = [&](const QString& objectName) {
        return std::ranges::find(order, objectName.toStdString());
    };
    int index = 0;
    while (index < navigation_->count() && rank(navigation_->itemAt(index)->widget()->objectName()) < rank(action->objectName()))
        ++index;
    navigation_->insertWidget(index, action);
    if (index > 0) setTabOrder(navigation_->itemAt(index - 1)->widget(), action);
    if (index + 1 < navigation_->count()) setTabOrder(action, navigation_->itemAt(index + 1)->widget());
    return action;
}

void MainWindow::showWorkspace(const QString& title, QWidget* sidebar, QWidget* view)
{
    if (sidebarPages_->indexOf(sidebar) < 0) sidebarPages_->addWidget(sidebar);
    if (workspaceViews_->indexOf(view) < 0) workspaceViews_->addWidget(view);
    workspacePages_->setCurrentWidget(splitWorkspace_);
    sidebarPages_->setCurrentWidget(sidebar);
    workspaceViews_->setCurrentWidget(view);
    workspaceTitle_->setText(title);
    back_->show();
}

void MainWindow::showHome()
{
    calibrationActive_ = false;
    showWorkspace(QStringLiteral("Camera workspace"), homeSidebar_, cameraView_);
    back_->hide();
}

void MainWindow::showCalibrationPage(const QString& title, QWidget* page)
{
    calibrationActive_ = true;
    if (page->property("showDefaultCamera").toBool()) {
        auto* scroll = qobject_cast<QScrollArea*>(page->parentWidget() ? page->parentWidget()->parentWidget() : nullptr);
        if (!scroll || sidebarPages_->indexOf(scroll) < 0) {
            scroll = scrollableSidebar(page, sidebarPages_, true);
            connect(page, &QObject::destroyed, scroll, &QObject::deleteLater);
        }
        showWorkspace(title, scroll, cameraView_);
        return;
    }
    if (workspacePages_->indexOf(page) < 0) workspacePages_->addWidget(page);
    workspacePages_->setCurrentWidget(page);
    workspaceTitle_->setText(title);
    back_->show();
}

void MainWindow::bindVision(VisionController& vision)
{
    auto* sidebar = new QWidget;
    auto* dialog = new VisionDebugDialog(vision, workspaceViews_, sidebar);
    auto* status = new QLabel(vision.description(), sidebar);
    status->setObjectName(QStringLiteral("visionStatus"));
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    static_cast<QVBoxLayout*>(sidebar->layout())->insertWidget(0, status);
    connect(&vision, &VisionController::descriptionChanged, status, &QLabel::setText);
    auto* scroll = scrollableSidebar(sidebar, sidebarPages_);
    sidebarPages_->addWidget(scroll);
    workspaceViews_->addWidget(dialog);
    connect(dialog, &QDialog::rejected, this, [this, dialog] {
        if (workspaceViews_->currentWidget() == dialog) showHome();
    });
    connect(addWorkspaceAction(QStringLiteral("Vision diagnostics"), "openVisionDebug"), &QPushButton::clicked,
        this, [this, scroll, dialog] { showWorkspace(QStringLiteral("Vision diagnostics"), scroll, dialog); });
}

void MainWindow::bindTopView(DesktopController& desktop, WorkspaceCalibrationController& workspace,
                             std::unique_ptr<ICalibrationUndistorter> undistorter)
{
    auto* view = new TopViewDialog(std::move(undistorter), workspaceViews_, true);
    auto* sidebar = new QWidget;
    auto* layout = new QVBoxLayout(sidebar);
    layout->setContentsMargins(0, 0, 8, 0);
    auto* notes = new QLabel(QStringLiteral("The top view uses the active tabletop calibration and follows the configured workspace bounds."), sidebar);
    notes->setWordWrap(true);
    layout->addWidget(notes);
    layout->addStretch();
    auto* scroll = scrollableSidebar(sidebar, sidebarPages_);
    sidebarPages_->addWidget(scroll);
    workspaceViews_->addWidget(view);
    connect(view, &QDialog::rejected, this, [this, view] {
        if (workspaceViews_->currentWidget() == view) showHome();
    });
    connect(addWorkspaceAction(QStringLiteral("Top view"), "openTopView"), &QPushButton::clicked,
        this, [this, scroll, view] { showWorkspace(QStringLiteral("Top view"), scroll, view); });
    connect(&desktop, &DesktopController::calibrationInputChanged, view,
            [view](const QString& identity, bool streaming, bool) { view->setInput(identity, streaming); });
    connect(&desktop, &DesktopController::frameAvailable, view, &TopViewDialog::receiveFrame);
    connect(&workspace, &WorkspaceCalibrationController::profileChanged, view,
            [view, &workspace] { view->setCalibration(workspace.profile()); });
    view->setCalibration(workspace.profile());
}

void MainWindow::bindVisualControl(LiveVisualController& control, VisionController& vision,
                                   ObstacleEditorController* obstacles)
{
    visualControl_ = new VisualControlPanel(control, this, obstacles);
    auto* sidebar = scrollableSidebar(visualControl_, sidebarPages_);
    sidebarPages_->addWidget(sidebar);
    controlViews_ = new QTabWidget(workspaceViews_);
    controlViews_->setObjectName(QStringLiteral("controlWorkspaceViews"));
    controlViews_->addTab(visualControl_->takePreviewPanel(), QStringLiteral("Camera"));
    workspaceViews_->addWidget(controlViews_);
    connect(addWorkspaceAction(QStringLiteral("Visual control"), "openVisualControl"), &QPushButton::clicked,
        this, [this, sidebar] {
            showControlWorkspace(false);
            showWorkspace(QStringLiteral("Visual control"), sidebar, controlViews_);
        });

    if (obstacles) {
        obstacleSections_ = new QTabWidget(sidebarPages_);
        obstacleSections_->setObjectName(QStringLiteral("obstacleWorkspaceSections"));
        sidebarPages_->addWidget(obstacleSections_);
        obstaclePanel_ = new ObstacleEditorPanel(*obstacles, obstacleSections_);
        if (planningMaps_) obstaclePanel_->bindPlanningMaps(*planningMaps_);
        obstacleMap_ = obstaclePanel_->takeWorldView();
        controlViews_->addTab(obstacleMap_, QStringLiteral("Obstacle map"));
        obstacleEditSidebar_ = scrollableSidebar(obstaclePanel_, obstacleSections_);
        obstacleSections_->addTab(obstacleEditSidebar_, QStringLiteral("Edit"));
        connect(addWorkspaceAction(QStringLiteral("Obstacles"), "openObstacles"), &QPushButton::clicked,
            this, [this] {
                showWorkspace(QStringLiteral("Obstacles"), obstacleSections_, controlViews_);
                showControlWorkspace(true);
            });
        connect(controlViews_, &QTabWidget::currentChanged, this, [this](int index) {
            if (sidebarPages_->currentWidget() != obstacleSections_) return;
            auto* view = controlViews_->widget(index);
            const QSignalBlocker switching(obstacleSections_);
            if (view == obstacleMap_ && obstacleSections_->currentWidget() != keepOutSidebar_)
                obstacleSections_->setCurrentWidget(obstacleEditSidebar_);
            else if (view == detectionPreviews_ && detectionSidebar_)
                obstacleSections_->setCurrentWidget(detectionSidebar_);
        });
        connect(obstacleSections_, &QTabWidget::currentChanged, this, [this] {
            if (sidebarPages_->currentWidget() != obstacleSections_) return;
            const QSignalBlocker switching(controlViews_);
            controlViews_->setCurrentWidget(viewForObstacleSection());
        });
    }
    if (obstacleSections_ && pendingDetection_) bindObstacleDetection(*pendingDetection_);
    if (obstacleSections_ && pendingKeepOuts_) bindRobotKeepOuts(*pendingKeepOuts_);
    connect(&vision, &VisionController::previewAvailable, visualControl_, &VisualControlPanel::presentPreview);
    connect(visualControl_, &VisualControlPanel::undistortedPreviewRequested,
        &vision, &VisionController::setUndistortedPreviewEnabled);
}

void MainWindow::showControlWorkspace(bool obstacles)
{
    visualControl_->setObstacleWorkspaceActive(obstacles);
    const QSignalBlocker switching(controlViews_);
    for (auto* page : {obstacleMap_, detectionPreviews_}) {
        if (!page) continue;
        const int index = controlViews_->indexOf(page);
        if (index >= 0) controlViews_->setTabVisible(index, obstacles);
    }
    controlViews_->tabBar()->setVisible(obstacles);
    controlViews_->setCurrentWidget(obstacles ? viewForObstacleSection() : controlViews_->widget(0));
}

QWidget* MainWindow::viewForObstacleSection() const
{
    const auto* section = obstacleSections_->currentWidget();
    if (section == detectionSidebar_) return detectionPreviews_;
    if (section == keepOutSidebar_) return obstacleMap_;
    return controlViews_->widget(0);
}

void MainWindow::bindPlanningMaps(const PlanningMapController& maps)
{
    planningMaps_ = &maps;
    if (obstaclePanel_) obstaclePanel_->bindPlanningMaps(maps);
}

void MainWindow::bindObstacleDetection(ObstacleDetectionController& detection)
{
    if (!obstacleSections_) {
        pendingDetection_ = &detection;
        return;
    }
    pendingDetection_ = nullptr;
    auto* panel = new ObstacleDetectionPanel(detection, obstacleSections_);
    detectionPreviews_ = panel->takePreviews();
    detectionSidebar_ = scrollableSidebar(panel, obstacleSections_);
    obstacleSections_->addTab(detectionSidebar_, QStringLiteral("Detection"));
    controlViews_->addTab(detectionPreviews_, QStringLiteral("Detection previews"));
}

void MainWindow::bindRobotKeepOuts(RobotKeepOutController& keepOuts)
{
    if (!obstacleSections_) {
        pendingKeepOuts_ = &keepOuts;
        return;
    }
    pendingKeepOuts_ = nullptr;
    auto* panel = new RobotKeepOutPanel(keepOuts, obstacleSections_);
    keepOutSidebar_ = scrollableSidebar(panel, obstacleSections_);
    obstacleSections_->addTab(keepOutSidebar_, QStringLiteral("Keep-outs"));
}

void MainWindow::bindCalibration(CalibrationController& calibration)
{
    auto* action = addWorkspaceAction(QStringLiteral("Calibration"), "openCalibration");
    const auto updateCalibrationAction = [&calibration, action] {
        action->setEnabled(calibration.isStreaming());
        action->setToolTip(calibration.isStreaming() ? QString{}
            : QStringLiteral("Start the camera to enable calibration."));
    };
    connect(&calibration, &CalibrationController::changed, action, updateCalibrationAction);
    updateCalibrationAction();
    calibrationFlow_ = new CalibrationFlow(calibration, this);
    calibrationFlow_->setWorkspaceHost(
        [this](const QString& title, QWidget* page) { showCalibrationPage(title, page); },
        [this] { showHome(); });
    connect(action, &QPushButton::clicked, calibrationFlow_, &CalibrationFlow::open);
#ifdef MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW
    auto* preview = addWorkspaceAction(QStringLiteral("Preview calibration screens"), "openCalibrationUiPreview");
    connect(preview, &QPushButton::clicked, calibrationFlow_, &CalibrationFlow::openPreview);
#endif
}

void MainWindow::bindWorkspaceCalibration(WorkspaceCalibrationController& workspace)
{
    if (calibrationFlow_) calibrationFlow_->bindWorkspace(workspace);
}

void MainWindow::bindCameraSelection(CameraSelectionController& selection)
{
    connect(this, &MainWindow::cameraSelectionRequested,
            &selection, &CameraSelectionController::selectCamera);
    connect(&selection, &CameraSelectionController::camerasChanged,
            this, &MainWindow::showCameraChoices);
    connect(&selection, &CameraSelectionController::selectionChanged,
            this, &MainWindow::showSelectedCamera);
    connect(&selection, &CameraSelectionController::errorOccurred, this, [this](const QString& message) {
        statusBar()->showMessage(message);
    });
}

void MainWindow::showCameraChoices(const QList<CameraChoiceItem>& cameras)
{
    cameraSelector_->clear();
    cameraSelector_->setPlaceholderText(cameras.isEmpty() ? QStringLiteral("No cameras available")
                                                          : QStringLiteral("Select a camera…"));
    cameraSelector_->setEnabled(!cameras.isEmpty());
    auto* model = qobject_cast<QStandardItemModel*>(cameraSelector_->model());
    for (const auto& camera : cameras) {
        cameraSelector_->addItem(camera.label, camera.id);
        const int index = cameraSelector_->count() - 1;
        cameraSelector_->setItemData(index, camera.detail, Qt::ToolTipRole);
        if (!camera.selectable && model) model->item(index)->setEnabled(false);
    }
    showSelectedCamera(selectedCameraId_, selectedCamera_->text());
}

void MainWindow::showSelectedCamera(const QString& id, const QString& description)
{
    selectedCameraId_ = id;
    cameraSelector_->setCurrentIndex(id.isEmpty() ? -1 : cameraSelector_->findData(id));
    selectedCamera_->setText(description);
    cameraSelector_->setToolTip(id.isEmpty() ? QString{} : description);
    selectedCamera_->setVisible(!id.isEmpty());
}

} // namespace micro_robot
