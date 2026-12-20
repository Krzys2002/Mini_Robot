#pragma once
#include "app/DesktopController.hpp"
#include "app/QtControlLoopScheduler.hpp"
#include "control/GoalPointController.hpp"
#include "control/PathTrackingController.hpp"
#include "vision/MetricObservation.hpp"
#include "world/Workspace.hpp"
#include <string_view>
#include <functional>
#include <QTimer>
#include <cstdint>
#include <filesystem>

namespace micro_robot {
class ControlTraceWriter;
enum class VisualImageSpace { Raw, Undistorted };
struct VisualPathScope {
    RobotId robot;
    std::string frameId;
    QString calibrationRevision;
    QString source;
};
struct LiveVisualSettings {
    static constexpr auto period = std::chrono::milliseconds{50};
    bool motionEnabled{}; // Unrestricted robot selection for simulation.
    ControlLoopConfig loop;
    GoalPointControllerConfig goal;
    // Per axis, whether an unset operator limit follows the robot's advertised limit (#336).
    // Start bounds the loop/goal caps by the selected robot's advertised limits either way.
    bool followAdvertisedLinearLimit{};
    bool followAdvertisedAngularLimit{};
    std::optional<RobotId> benchRobot; // Explicit opt-in for one physically validated robot.
    // Software bring-up settings, not physical commissioning or actuator limits.
    static LiveVisualSettings fromApplication(const ApplicationConfig& config);
};

enum class VisualControlMode { Target, Path };

struct VisualControllerTuning {
    double positionGainPerSecond;
    double bearingGainPerSecond;
    double finalHeadingGainPerSecond;
    double turnInPlaceRadians;
    double pathLookaheadMeters;
    double distanceToleranceMeters;
    double angleToleranceRadians;
    std::optional<double> maximumLinearMetersPerSecond;
    std::optional<double> maximumAngularRadiansPerSecond;
    // Available for the bench options enabled at launch. Zero disables a minimum.
    std::optional<double> benchLinearMinimumMetersPerSecond;
    std::optional<double> benchAngularMinimumRadiansPerSecond;
};

// Same-owner-thread application coordinator. Consumes accepted metric metadata,
// never images. WorldModel remains authoritative; explicit Start is always needed.
// Desktop/manager/world, optional trace callback and experiment writer outlive this object.
class LiveVisualController final : public QObject, private IController {
    Q_OBJECT
public:
    using Trace = std::function<void(std::string)>;
    using ImagePointUndistorter = std::function<std::optional<ImageCorner>(ImageCorner, const IntrinsicCalibration&)>;
    using ImagePointDistorter = std::function<std::optional<ImageCorner>(ImageCorner, const IntrinsicCalibration&)>;
    LiveVisualController(DesktopController& desktop, WorldModel& world, RobotManager& robots,
                         LiveVisualSettings settings, Trace trace = {},
                         ControlLoop::Clock clock = MonotonicClock::now, QObject* parent = nullptr,
                         ControlTraceWriter* experimentWriter = nullptr);
    ~LiveVisualController() override;
    void setInput(const QString& source, bool streaming);
    // Physical camera identity the workspace calibration is bound to; may differ
    // from the access source (a V4L2 device path). Cleared on a source change;
    // unset means the source is the calibration identity.
    void setCalibrationIdentity(const QString& identity);
    void setImagePointUndistorter(ImagePointUndistorter undistorter);
    void setImagePointDistorter(ImagePointDistorter distorter);
    // Invoke after RobotTracker ingestion. Metadata must match the authoritative
    // accepted timestamp; duplicate/old metadata cannot replace newer provenance.
    void receiveMeasurements(const MetricObservationBatchPtr& batch);
    void refresh();
    [[nodiscard]] bool running() const;
    [[nodiscard]] bool followingPath() const;
    [[nodiscard]] bool canStartPath() const;
    [[nodiscard]] std::optional<WorldPoint2D> pathAimPoint() const;
    [[nodiscard]] ControlOperationalState operationalState() const;
    [[nodiscard]] bool canAcknowledgeControllerFault() const;
    [[nodiscard]] QString description() const { return description_; }
    [[nodiscard]] QString commandDescription() const;
    [[nodiscard]] const VisualControllerTuning& tuning(VisualControlMode mode = VisualControlMode::Target) const
    { return mode == VisualControlMode::Target ? targetTuning_ : pathTuning_; }
    // Apply for the next explicit run. A nonempty error leaves the settings unchanged.
    [[nodiscard]] QString applyTuning(const VisualControllerTuning& tuning, VisualControlMode mode = VisualControlMode::Target);
    [[nodiscard]] std::optional<ControlCycle> lastCycle() const;
    [[nodiscard]] QString workspaceCalibrationRevision() const;
    [[nodiscard]] QString imageSource() const { return source_; }
    [[nodiscard]] RobotId selectedRobotId() const noexcept { return desktop_.selectedRobot(); }
    [[nodiscard]] std::optional<std::string> workspaceFrameId() const { return world_.workspaceFrameId(); }
    [[nodiscard]] std::optional<WorkspaceBounds> workspaceBounds() const { return world_.workspaceBounds(); }
    // Metadata-only preview gate: deliberately does not project any image point.
    [[nodiscard]] bool canMapImage(const QString& source, std::uint32_t width, std::uint32_t height,
                                   Timestamp capturedAt, const QString& workspaceRevision) const;
    [[nodiscard]] bool canEditPathFromImage(const QString& source, std::uint32_t width,
        std::uint32_t height, Timestamp capturedAt, const QString& workspaceRevision) const;
    // Pure coordinate conversions with live source/frame/revision and freshness
    // gates. They never set a target or issue motion.
    [[nodiscard]] std::optional<WorldPoint2D> mapImagePointToWorld(
        const QString& source, std::uint32_t width, std::uint32_t height, double u, double v,
        Timestamp capturedAt, const QString& workspaceRevision,
        VisualImageSpace space = VisualImageSpace::Raw) const;
    [[nodiscard]] std::optional<ImageCorner> mapWorldPointToImage(WorldPoint2D point, VisualImageSpace space) const;
    [[nodiscard]] std::optional<Pose2D> targetPose() const { return target_; }
    bool setTargetFromImage(const QString& source, std::uint32_t width, std::uint32_t height,
                            double u, double v, double headingRadians, Timestamp capturedAt,
                            const QString& workspaceRevision, VisualImageSpace space = VisualImageSpace::Raw);
    // Copies the finished drawing and starts from its first waypoint. Scope
    // must still match the selected robot, source and active calibration.
    bool startPath(std::span<const WorldPoint2D> points, const VisualPathScope& scope);
public slots:
    bool setTarget(double xMeters, double yMeters, double headingRadians);
    bool start();
    void pause();
    void cancel();
    bool acknowledgeControllerFault();
    void stop();
signals:
    void descriptionChanged(const QString& text);
    void actionsChanged(bool canStart, bool canStop);
    void targetAvailabilityChanged(bool available);
    void controllerFaultAcknowledgementChanged(bool available);
private:
    [[nodiscard]] std::optional<VelocityCommand> calculate(const ControlInput& input) override;
    [[nodiscard]] bool commandIsPulse() const noexcept override;
    [[nodiscard]] bool readyForMotion() const;
    [[nodiscard]] bool pathScopeMatches(const VisualPathScope& scope) const;
    [[nodiscard]] bool checkStart(bool ready);
    bool startRun(Pose2D target);
    void stopFor(std::string_view reason);
    void afterCycle();
    void record();
    bool startExperimentRun(Pose2D target);
    void finishExperimentRun(std::string_view reason);
    void publish();
    [[nodiscard]] bool motionEnabledForSelection() const;
    bool ready() const;
    void prepareControllerForRun(const VisualControllerTuning& tuning);
    DesktopController& desktop_;
    WorldModel& world_;
    RobotManager& robots_;
    LiveVisualSettings settings_;
    VelocityLimits baseLimits_; // Caps from the settings, before any robot bound.
    VisualControllerTuning targetTuning_;
    VisualControllerTuning pathTuning_;
    GoalPointController policy_;
    std::optional<PathTrackingController> pathController_;
    std::optional<VisualPathScope> pathScope_;
    Trace trace_;
    ControlTraceWriter* experimentWriter_{}; // Borrowed; must outlive this controller.
    ControlLoop::Clock clock_;
    RobotId selected_;
    std::optional<Pose2D> target_;
    std::optional<std::string> targetFrame_;
    QString targetCalibrationRevision_;
    std::optional<MetricPoseMeasurement> provenance_;
    std::optional<std::string> provenanceFrame_;
    std::unique_ptr<ControlLoop> loop_;
    std::unique_ptr<QtControlLoopScheduler> scheduler_;
    QTimer exportStatusTimer_;
    std::uint64_t nextSequence_{1};
    std::uint64_t nextRun_{1};
    std::uint64_t nextSample_{1};
    std::size_t droppedSamples_{};
    std::size_t samplesQueued_{};
    std::string runId_;
    std::string lastRecordedKey_;
    std::optional<std::filesystem::path> runExportPath_;
    bool experimentActive_{};
    [[nodiscard]] const QString& calibrationIdentity() const noexcept
    { return calibrationIdentity_.isEmpty() ? source_ : calibrationIdentity_; }
    QString calibrationIdentity_;
    QString source_, status_{QStringLiteral("Idle — apply a target and Start")}, description_;
    bool streaming_{};
    ImagePointUndistorter imagePointUndistorter_;
    ImagePointDistorter imagePointDistorter_;
};
} // namespace micro_robot
