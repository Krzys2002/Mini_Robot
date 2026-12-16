#include "app/VisionTracking.hpp"
#include "app/LiveVisualController.hpp"
#include "app/ControlTraceWriter.hpp"
#include "ui/MainWindow.hpp"
#include "app/DesktopController.hpp"
#include "app/CalibrationController.hpp"
#include "app/WorkspaceCalibrationController.hpp"
#include "calibration/OpenCvWorkspaceHomographySolver.hpp"
#include "calibration/QtWorkspaceProfileStore.hpp"
#include "app/ObstacleEditorController.hpp"
#include "app/PlanningMapController.hpp"
#include "app/ObstacleDetectionController.hpp"
#include "app/RobotKeepOutController.hpp"
#include "calibration/OpenCvCalibrationUndistorter.hpp"
#include "world/QtObstacleMapStore.hpp"
#include "app/VisionController.hpp"
#include "tracking/MetricTracking.hpp"
#include "vision/OpenCvMetricObservation.hpp"
#include "calibration/OpenCvExtrinsicsSolver.hpp"
#include "vision/OpenCvAprilTagDetector.hpp"
#include "calibration/OpenCvCalibrationDetector.hpp"
#include "calibration/OpenCvCalibrationCornerTracker.hpp"
#include "calibration/OpenCvIntrinsicCalibrationSolver.hpp"
#include "calibration/OpenCvCalibrationUndistorter.hpp"
#include "calibration/QtCalibrationProfileStore.hpp"
#include "app/CameraSelectionController.hpp"
#if defined(MICRO_ROBOT_CAMERA_BACKEND_V4L2)
#include "camera/V4l2CameraDeviceDiscovery.hpp"
#include "camera/V4l2CameraSource.hpp"
#else
#include "camera/QtCameraDeviceDiscovery.hpp"
#include "camera/QtCameraSource.hpp"
#endif
#include "infrastructure/configuration/ConfigLoader.hpp"
#include "infrastructure/logging/LogSinks.hpp"
#include "infrastructure/logging/Logger.hpp"
#include "simulation/SimulationTransport.hpp"
#if defined(MICRO_ROBOT_HAS_BLE)
#include "transport/ble/BleTransport.hpp"
#include "transport/ble/QtBleBackend.hpp"
#endif

#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QStandardPaths>
#include <QTimer>

#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

namespace {

constexpr micro_robot::LinearVelocityMinimum benchLinearVelocityMinimum{0.01, 0.06};
constexpr double benchInPlaceAngularMinimumRadiansPerSecond = 2.5;

std::filesystem::path toPath(const QString& path)
{
    const auto utf8 = path.toUtf8();
    return std::filesystem::path{std::u8string(utf8.begin(), utf8.end())};
}

std::filesystem::path utf8ToPath(const std::string& path)
{
    return std::filesystem::path{std::u8string(path.begin(), path.end())};
}

std::string toDisplayString(const std::filesystem::path& path)
{
    return QDir::toNativeSeparators(QString::fromStdU16String(path.u16string())).toStdString();
}

} // namespace

int main(int argc, char* argv[])
{
    QApplication application(argc, argv);
    QApplication::setApplicationName(QStringLiteral("Micro Robot"));
    QApplication::setApplicationVersion(QStringLiteral(MICRO_ROBOT_VERSION));

    QCommandLineParser arguments;
    arguments.setApplicationDescription(QStringLiteral("Micro-robot swarm desktop control"));
    arguments.addHelpOption();
    arguments.addVersionOption();
    const QCommandLineOption configOption{QStringLiteral("config"),
        QStringLiteral("Load settings from <file> instead of the per-user configuration file."),
        QStringLiteral("file")};
    arguments.addOption(configOption);
    const QCommandLineOption bleOption{QStringLiteral("ble"),
        QStringLiteral("Use the BLE transport instead of simulation (requires BLE build).")};
    arguments.addOption(bleOption);
    const QCommandLineOption bleVisualControlOption{QStringLiteral("ble-visual-control"),
        QStringLiteral("Permit supervised visual control for one physically validated BLE robot."),
        QStringLiteral("robot-id")};
    arguments.addOption(bleVisualControlOption);
    const QCommandLineOption bleVisualLinearMinimumOption{QStringList{QStringLiteral("ble-visual-linear-minimum"), QStringLiteral("ble-visual-linear-step")},
        QStringLiteral("In a BLE visual bench session, use a %1 m/s forward minimum and short moves near goals.")
            .arg(benchLinearVelocityMinimum.minimumMetersPerSecond)};
    arguments.addOption(bleVisualLinearMinimumOption);
    const QCommandLineOption bleVisualAngularMinimumOption{QStringList{QStringLiteral("ble-visual-angular-minimum"), QStringLiteral("ble-visual-angular-step")},
        QStringLiteral("In a BLE visual bench session, use a %1 rad/s in-place turn minimum with slower precision corrections.")
            .arg(benchInPlaceAngularMinimumRadiansPerSecond)};
    arguments.addOption(bleVisualAngularMinimumOption);
    const QCommandLineOption exitAfterStartupOption{QStringLiteral("exit-after-startup"),
        QStringLiteral("Close the window once startup completes and exit through the normal "
                       "shutdown path (automated startup checks).")};
    arguments.addOption(exitAfterStartupOption);
    arguments.process(application);

    using namespace micro_robot;
    std::optional<RobotId> benchRobot;
    if (arguments.isSet(bleVisualControlOption)) {
        bool validRobotId = false;
        const auto robotId = arguments.value(bleVisualControlOption).toUInt(&validRobotId);
        if (!arguments.isSet(bleOption) || !validRobotId) {
            std::cerr << "--ble-visual-control requires --ble and a valid robot ID.\n";
            return 2;
        }
        benchRobot = RobotId{robotId};
    }
    const bool useBenchLinearMinimum = arguments.isSet(bleVisualLinearMinimumOption);
    const bool useBenchAngularMinimum = arguments.isSet(bleVisualAngularMinimumOption);
    if ((useBenchLinearMinimum || useBenchAngularMinimum) && !benchRobot) {
        std::cerr << "BLE visual velocity minimums require --ble-visual-control <robot-id>.\n";
        return 2;
    }

    // Configuration is loaded once, before anything else, and its values are injected
    // below. Diagnostics are logged after the logger has been configured from it.
    const bool configRequested = arguments.isSet(configOption);
    const auto configPath = configRequested
        ? toPath(QDir::current().absoluteFilePath(arguments.value(configOption)))
        : toPath(QDir(QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation))
              .filePath(QStringLiteral("micro_robot.ini")));
    const auto configResult = loadConfigFile(
        configPath, configRequested ? ConfigFilePolicy::Required : ConfigFilePolicy::Optional);
    const ApplicationConfig& config = configResult.config;

    // The logger is declared first so that it outlives every module that logs.
    // Records go to stderr and, unless disabled, are appended to a log file. Sinks
    // are attached before the first record so that startup diagnostics reach both.
    Logger logger{config.logging.minimumLevel};
    logger.addSink(std::make_shared<StreamLogSink>(std::clog));
    std::shared_ptr<FileLogSink> logFile;
    if (config.logging.fileEnabled) {
        logFile = std::make_shared<FileLogSink>(config.logging.filePath.empty()
            ? toPath(QDir(QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation))
                  .filePath(QStringLiteral("logs/micro_robot.log")))
            : utf8ToPath(config.logging.filePath));
        if (logFile->isOpen()) logger.addSink(logFile);
    }

    const auto appLog = logger.channel("app");
    appLog.info("Application starting (version " + QApplication::applicationVersion().toStdString()
        + ")");
    logConfigLoadResult(configResult, logger.channel("config"));
    if (!logFile) {
        appLog.info("File logging disabled by configuration");
    } else if (logFile->isOpen()) {
        appLog.info("Log file: " + toDisplayString(logFile->path()));
    } else {
        appLog.warning("File logging disabled; cannot open " + toDisplayString(logFile->path()));
    }

    // Composition root selects the native adapter; controllers depend on interfaces.
    // The build chooses the live camera backend (MICRO_ROBOT_CAMERA_BACKEND).
#if defined(MICRO_ROBOT_CAMERA_BACKEND_V4L2)
    V4l2CameraSourceFactory cameraFactory{config.camera.capture};
    using CameraDiscovery = V4l2CameraDeviceDiscovery;
    appLog.info("Camera backend: OpenCV V4L2");
#else
    QtCameraSourceFactory cameraFactory{config.camera.capture};
    using CameraDiscovery = QtCameraDeviceDiscovery;
    appLog.info("Camera backend: Qt Multimedia");
#endif
    if (const auto& resolution = config.camera.capture.resolution) {
        appLog.info("Camera resolution requested: " + std::to_string(resolution->width) + "x"
                    + std::to_string(resolution->height));
    }
    SimulationTransportConfig transportConfig;
    transportConfig.telemetryInterval = config.simulation.telemetryInterval;
    std::unique_ptr<IRobotTransport> transport;
    SimulationTransport* simulation = nullptr; // Non-owning alias, only in simulation mode.
    if (arguments.isSet(bleOption)) {
#if defined(MICRO_ROBOT_HAS_BLE)
        // Explicit restricted-lab selection (#157): the pass-through permits everything and
        // provides no authentication or encryption. No secure policy exists yet.
        BleTransportConfig bleConfig;
        bleConfig.securityMode = BleSecurityMode::RestrictedLabPassThrough;
        auto ble = std::make_unique<BleTransport>(makeQtBleBackend(), makeRestrictedLabPassThroughSecurity(),
                                                  bleConfig, logger.channel("ble"));
        QObject::connect(ble.get(), &BleTransport::phaseChanged, &application,
            [appLog](RobotId id, BlePhase phase) { appLog.info(std::string{"BLE setup: "} + blePhaseName(phase), id); });
        transport = std::move(ble);
#else
        appLog.error("BLE support was not built; configure with -DMICRO_ROBOT_BUILD_BLE=ON");
        return 2;
#endif
    } else {
        auto backend = std::make_unique<SimulationTransport>(transportConfig, logger.channel("simulation"));
        simulation = backend.get();
        transport = std::move(backend);
    }
    CameraDiscovery cameraDiscovery;
    WorldModel world;
    const RobotId robotId = config.robot.id;
    if (benchRobot && *benchRobot != robotId)
        appLog.warning("Bench visual control is armed only for the opted-in robot. Select that robot before Start.",
                       *benchRobot);
    RobotManager robots{*transport, world, logger.channel("robots")};
    DesktopController controller{robots, world, robotId, logger.channel("controller"), nullptr, config.manual};
    CameraSelectionController cameraSelection{cameraDiscovery, cameraFactory, controller,
                                              logger.channel("camera")};
    CalibrationController calibration{std::make_unique<OpenCvCalibrationDetector>(),
                                      std::make_unique<OpenCvIntrinsicCalibrationSolver>(),
                                      logger.channel("calibration")};
    calibration.setLiveTracker(std::make_unique<OpenCvCalibrationCornerTracker>());
    calibration.setProfileServices(std::make_unique<QtCalibrationProfileStore>(
        QDir(QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation))
            .filePath(QStringLiteral("calibration"))), std::make_unique<OpenCvCalibrationUndistorter>());
    QObject::connect(&controller, &DesktopController::calibrationInputChanged,
                     &calibration, &CalibrationController::setInput);
    QObject::connect(&controller, &DesktopController::frameAvailable,
                     &calibration, &CalibrationController::receiveFrame);
    WorkspaceCalibrationController workspace{std::make_unique<OpenCvWorkspaceHomographySolver>(),
        std::make_unique<OpenCvCalibrationUndistorter>(), std::make_unique<QtWorkspaceProfileStore>(
            QDir(QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation)).filePath(QStringLiteral("workspace"))),
        logger.channel("workspace")};
    workspace.setExtrinsicsSolver(std::make_unique<OpenCvExtrinsicsSolver>());
    workspace.setAcquisitionDetector(std::make_unique<OpenCvCalibrationDetector>());
    QObject::connect(&workspace, &WorkspaceCalibrationController::profileChanged, &controller, [&] {
        controller.setWorkspaceCalibration(workspace.profile());
    });
    QObject::connect(&calibration, &CalibrationController::changed, &workspace, [&] {
        workspace.setInput(calibration.profile(), calibration.persistentIdentity());
    });
    QObject::connect(&controller, &DesktopController::frameAvailable, &workspace, &WorkspaceCalibrationController::receiveFrame);
    VisionController vision{std::make_unique<OpenCvAprilTagDetector>(), logger.channel("vision")};
    vision.setMetricConverter(std::make_unique<OpenCvMetricObservationConverter>());
    vision.setPreviewUndistorter(std::make_unique<OpenCvCalibrationUndistorter>());
    QObject::connect(&calibration, &CalibrationController::changed, &vision, [&] {
        vision.setPreviewCalibration(calibration.profile());
    });
    QObject::connect(&workspace, &WorkspaceCalibrationController::profileChanged, &vision, [&] {
        vision.setWorkspaceCalibration(workspace.profile());
    });
    RobotTracker tracker{world, {config.tracking.staleAfter, config.tracking.lostAfter},
                         {config.tracking.positionAlpha, config.tracking.headingAlpha}};
    const auto controlRunDirectory = config.logging.controlRunDirectory.empty()
        ? toPath(QDir(QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation))
              .filePath(QStringLiteral("control-runs")))
        : utf8ToPath(config.logging.controlRunDirectory);
    ControlTraceWriter controlTrace{logger.channel("visual-control"), controlRunDirectory};
    auto visualSettings = LiveVisualSettings::fromApplication(config);
    visualSettings.motionEnabled = simulation != nullptr;
    visualSettings.benchRobot = benchRobot;
    if (useBenchLinearMinimum) {
        visualSettings.loop.linearVelocityMinimum = benchLinearVelocityMinimum;
        appLog.info("Operator enabled the bench linear velocity minimum", *benchRobot);
    }
    if (useBenchAngularMinimum) {
        visualSettings.loop.inPlaceAngularMinimumRadiansPerSecond = benchInPlaceAngularMinimumRadiansPerSecond;
        appLog.info("Operator enabled the bench angular velocity minimum for in-place turns", *benchRobot);
    }
    if (benchRobot)
        appLog.info("Operator enabled supervised BLE visual control", *benchRobot);
    else if (!visualSettings.motionEnabled)
        appLog.warning("Live visual motion is disabled for BLE without explicit bench opt-in");
    LiveVisualController visualControl{controller, world, robots, visualSettings,
        {}, MonotonicClock::now, nullptr, &controlTrace};
    visualControl.setImagePointUndistorter(OpenCvCalibrationUndistorter::undistortPoint);
    visualControl.setImagePointDistorter(OpenCvCalibrationUndistorter::distortPoint);
    connectVisionTracking(vision, tracker, visualControl, [&controller] { controller.refreshWorld(); },
        MonotonicClock::now, [&visualControl](const MetricObservationBatchPtr& batch) { visualControl.receiveMeasurements(batch); });
    QObject::connect(&controller, &DesktopController::cameraInputChanged,
                     &vision, &VisionController::setInput);
    QObject::connect(&controller, &DesktopController::calibrationInputChanged, &vision,
        [&vision](const QString& identity, bool, bool) { vision.setCalibrationIdentity(identity); });
    QObject::connect(&controller, &DesktopController::frameAvailable,
                     &vision, &VisionController::receiveFrame);
    QObject::connect(&workspace,&WorkspaceCalibrationController::changed,&vision,[&] {
        vision.setReferenceDraft(workspace.draftProfile());
    });
    QObject::connect(&vision,&VisionController::referenceObservationsAvailable,&workspace,&WorkspaceCalibrationController::receiveReferenceFrame);
    // Native discovery mapping stays in composition; the UI receives only IDs,
    // names and ambiguity, never radio addresses or BLE device objects.
#if defined(MICRO_ROBOT_HAS_BLE)
    if (auto* ble = dynamic_cast<BleTransport*>(transport.get())) {
        QObject::connect(&controller, &DesktopController::robotScanRequested, ble, &BleTransport::startDiscovery);
        QObject::connect(ble, &BleTransport::discoveryChanged, &controller, [ble, &controller] {
            std::vector<DiscoveredRobot> found;
            for (const auto& device : ble->devices()) {
                if (device.advertisedId)
                    found.push_back({*device.advertisedId, device.name, MonotonicClock::now(), false});
            }
            controller.setDiscoveredRobots(std::move(found));
            controller.setRobotScanState(ble->discovering());
        });
        QObject::connect(ble, &BleTransport::discoveryError, &controller,
            [&controller](const QString& message) { emit controller.errorOccurred(message); });
    }
#endif
    if (simulation) {
        QObject::connect(&controller, &DesktopController::robotScanRequested, &controller,
            [&controller, robotId] {
                controller.setDiscoveredRobots({{robotId, "Simulated robot", MonotonicClock::now(), false}});
                controller.setRobotScanState(false);
            });
    }
    ObstacleEditorController obstacles{world, std::make_unique<QtObstacleMapStore>(
        QDir(QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation)).filePath(QStringLiteral("obstacles")))};
    QObject::connect(&controller, &DesktopController::workspaceFrameChanged,
                     &obstacles, &ObstacleEditorController::syncWithWorld);
    // Immutable planning maps (#91) follow the obstacles WorldModel holds; the
    // editor reports every frame sync and applied edit through changed().
    RobotFootprint footprint{Meters{config.robotFootprint.radiusMeters},
                             Meters{config.robotFootprint.safetyMarginMeters}};
    if (validateRobotFootprint(footprint)) {
        appLog.warning("Configured robot footprint exceeds the planning limits; using the provisional defaults");
        footprint = {Meters{kDefaultRobotRadiusMeters}, Meters{kDefaultRobotSafetyMarginMeters}};
    }
    PlanningMapController planningMaps{GridSpec{}, footprint};
    QObject::connect(&obstacles, &ObstacleEditorController::changed, &planningMaps,
                     [&planningMaps, &world] { planningMaps.update(world.obstacles()); });
    planningMaps.update(world.obstacles());
    // One robot body for masks and keep-outs (#320); its speed bound covers the
    // manual limit.
    bool speedRaised = false;
    auto robotBody = robotBodyModel(config, &speedRaised);
    if (speedRaised)
        appLog.warning("robot_footprint.max_speed_m_per_s is below the manual linear limit; using the manual limit");
    if (const auto error = validateRobotBodyModel(robotBody); !error.empty()) {
        appLog.warning("Robot body settings rejected (" + error + "); using the provisional defaults");
        robotBody = robotBodyModel(ApplicationConfig{});
    }
    auto keepOutSettings = robotKeepOutSettings(config, robotBody);
    if (const auto error = validateRobotKeepOutSettings(keepOutSettings); !error.empty()) {
        appLog.warning("Robot keep-out settings rejected (" + error + "); using the provisional defaults");
        keepOutSettings = robotKeepOutSettings(ApplicationConfig{}, robotBody);
    }
    // Keep-out discs of other robots, derived from WorldModel on the owner thread.
    // Diagnostics only until planning (#92) and the motion guard consume them.
    RobotKeepOutController keepOuts{keepOutSettings, robotId};
    // Classical camera obstacle detection (#94), off unless configured. It
    // publishes metric cell evidence only; nothing feeds WorldModel or the
    // planning maps yet (#95), so manual-obstacle planning is unchanged.
    auto detectionSettings = obstacleDetectionSettings(config.obstacleDetection, robotBody, planningMaps.spec());
    auto segmentationSettings = backgroundDifferenceSettings(config.obstacleDetection);
    if (const auto error = validateObstacleDetectionSettings(detectionSettings); !error.empty()) {
        appLog.warning("Obstacle detection settings rejected (" + error + "); using the provisional defaults");
        detectionSettings = obstacleDetectionSettings(ObstacleDetectionConfig{}, robotBody, planningMaps.spec());
        detectionSettings.enabled = config.obstacleDetection.enabled;
    }
    if (const auto error = validateBackgroundDifferenceSettings(segmentationSettings); !error.empty()) {
        appLog.warning("Obstacle segmentation settings rejected (" + error + "); using the provisional defaults");
        segmentationSettings = backgroundDifferenceSettings(ObstacleDetectionConfig{});
    }
    ObstacleDetectionController obstacleDetection{
        std::make_unique<BackgroundDifferenceDetector>(segmentationSettings),
        std::make_shared<const OpenCvCalibrationUndistorter>(), detectionSettings};
    obstacleDetection.setCalibration(workspace.profile());
    QObject::connect(&workspace, &WorkspaceCalibrationController::profileChanged, &obstacleDetection, [&] {
        obstacleDetection.setCalibration(workspace.profile());
    });
    QObject::connect(&controller, &DesktopController::calibrationInputChanged, &obstacleDetection,
        [&obstacleDetection](const QString& identity, bool, bool) { obstacleDetection.setCalibrationIdentity(identity); });
    QObject::connect(&vision, &VisionController::matchedFrameAvailable, &obstacleDetection,
                     &ObstacleDetectionController::receiveMatched);
    // Missed tags fall back to tracked poses copied on this thread (#320).
    obstacleDetection.setRobotStateSource([&world] { return world.snapshot().robots; });
    MainWindow window{controller};
    window.bindTopView(controller, workspace, std::make_unique<OpenCvCalibrationUndistorter>());
    window.bindVisualControl(visualControl, vision, &obstacles);
    window.bindPlanningMaps(planningMaps);
    window.bindVision(vision);
    window.bindObstacleDetection(obstacleDetection);
    window.bindRobotKeepOuts(keepOuts);
    if (arguments.isSet(bleOption)) window.setWindowTitle(QStringLiteral("Micro Robot — BLE connections"));
    window.bindCalibration(calibration);
    window.bindWorkspaceCalibration(workspace);
    window.bindCameraSelection(cameraSelection);
    QTimer trackingDisplayTimer;
    constexpr auto trackingDisplayInterval = std::chrono::milliseconds{100};
    trackingDisplayTimer.setInterval(trackingDisplayInterval);
    QObject::connect(&trackingDisplayTimer, &QTimer::timeout, &controller, &DesktopController::refreshWorld);
    QObject::connect(&trackingDisplayTimer, &QTimer::timeout, &visualControl, &LiveVisualController::refresh);
    QObject::connect(&trackingDisplayTimer, &QTimer::timeout, &keepOuts,
                     [&keepOuts, &world] { keepOuts.refresh(world.snapshot(), MonotonicClock::now()); });
    QTimer simulationTimer;
    simulationTimer.setInterval(config.simulation.updateInterval);

    application.setQuitOnLastWindowClosed(false);
    bool closing = false;
    bool cameraActive = false;
    bool transportActive = false;
    const auto finishShutdown = [&] {
        if (closing && !cameraActive && !transportActive && robots.isStopped() && calibration.isStopped() && workspace.isStopped() && vision.isStopped()
            && obstacles.isStopped() && planningMaps.isStopped() && obstacleDetection.isStopped()) application.quit();
    };
    QObject::connect(&controller, &DesktopController::cameraStatusChanged, &window,
                     [&](const QString&, bool active) {
        cameraActive = active;
        finishShutdown();
    });
    QObject::connect(&controller, &DesktopController::connectionStatusChanged, &window,
                     [&](const QString&, bool, bool active) {
        transportActive = active;
        finishShutdown();
    });
    QObject::connect(&application, &QGuiApplication::lastWindowClosed, &window, [&] {
        closing = true;
        visualControl.stop();
        vision.shutdown();
        calibration.shutdown();
        workspace.shutdown();
        obstacles.shutdown();
        planningMaps.shutdown();
        obstacleDetection.shutdown();
        controller.shutdown();
        finishShutdown();
    });
    QObject::connect(&controller, &DesktopController::robotSessionsStopped, &window, finishShutdown);
    QObject::connect(&calibration, &CalibrationController::stopped, &window, finishShutdown);
    QObject::connect(&workspace, &WorkspaceCalibrationController::stopped, &window, finishShutdown);
    QObject::connect(&vision, &VisionController::stopped, &window, finishShutdown);
    QObject::connect(&obstacles, &ObstacleEditorController::stopped, &window, finishShutdown);
    QObject::connect(&planningMaps, &PlanningMapController::stopped, &window, finishShutdown);
    QObject::connect(&obstacleDetection, &ObstacleDetectionController::stopped, &window, finishShutdown);
    QObject::connect(&simulationTimer, &QTimer::timeout, &window, [&] {
        const auto now = MonotonicClock::now();
        if (simulation) simulation->advanceTo(now);
    });
    QObject::connect(&application, &QCoreApplication::aboutToQuit, &window, [&] {
        visualControl.stop();
        appLog.info("Application shutting down");
        simulationTimer.stop();
        trackingDisplayTimer.stop();
        vision.shutdown();
        obstacleDetection.shutdown();
        calibration.shutdown();
        workspace.shutdown();
        controller.shutdown();
        const auto now = MonotonicClock::now();
        if (simulation) simulation->advanceTo(now);
    });

    controller.initialize(MonotonicClock::now());
    cameraSelection.initialize();
    if (simulation) controller.scanRobots();
    window.show();
    trackingDisplayTimer.start();
    if (simulation) simulationTimer.start();
    appLog.info("Application started");
    if (arguments.isSet(exitAfterStartupOption)) {
        // Queued so that shutdown begins from the running event loop, as for a user close.
        QTimer::singleShot(0, &window, [&window] { window.close(); });
    }

    const int exitCode = application.exec();
    appLog.info("Control trace dropped_records=" + std::to_string(controlTrace.dropped()));
    appLog.info("Application shutdown complete (exit code " + std::to_string(exitCode) + ")");
    return exitCode;
}
