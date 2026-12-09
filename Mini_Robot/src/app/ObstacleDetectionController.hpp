#pragma once

#include "infrastructure/configuration/ApplicationConfig.hpp"
#include "vision/BackgroundDifferenceDetector.hpp"
#include "vision/CameraCellEvidence.hpp"

#include <QObject>
#include <QString>
#include <QThread>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace micro_robot {

struct ObstacleDetectionSettings {
    // Off: nothing is processed or published, and planning keeps manual obstacles only.
    bool enabled{false};
    std::chrono::milliseconds period{kDefaultObstacleDetectionPeriod};
    CellEvidenceSettings evidence;
    // Cells within this distance of a robot measured in the same frame are Masked.
    Meters robotMaskRadius{kDefaultObstacleRobotMaskRadiusMeters};
    // Must match the planning grid so evidence and maps share one layout.
    GridSpec grid;
};

// Empty when the period is positive, the evidence thresholds are valid and the
// robot mask radius is finite and non-negative.
[[nodiscard]] std::string validateObstacleDetectionSettings(const ObstacleDetectionSettings& settings);
// Converts the [obstacle_detection] configuration; `grid` is the planning grid.
[[nodiscard]] ObstacleDetectionSettings obstacleDetectionSettings(const ObstacleDetectionConfig& config, GridSpec grid);
[[nodiscard]] BackgroundDifferenceSettings backgroundDifferenceSettings(const ObstacleDetectionConfig& config);

enum class BackgroundState : std::uint8_t {
    None,           // Nothing captured for the current source, size and calibration.
    CapturePending, // The next matched frame becomes the empty-table reference.
    Captured,
};

// Operator-facing diagnostics of the latest processed frame (presentation data).
struct ObstacleDetectionDiagnostics {
    BackgroundState background{BackgroundState::None};
    std::optional<std::uint64_t> backgroundFrame; // Sequence of the captured reference.
    std::size_t imagePixels{};
    std::size_t labeledPixels{};                  // Pixels that see a workspace cell.
    std::size_t cellCount{};
    CellEvidenceCounts counts;
    ObstacleSegmentationStats segmentation;
    std::optional<std::uint64_t> frameSequence;   // Of the latest observation.
    Duration processingTime{};
    std::string placement;                        // v5 reference placement message, if any.
    std::uint64_t processed{};
    std::uint64_t throttled{};                    // Skipped to keep the configured period.
    std::uint64_t replaced{};                     // Pending pair replaced by a newer one.
    std::uint64_t discarded{};                    // Results of an obsolete generation.
    std::uint64_t mismatched{};                   // Frame and batch of different frames.
};

// Owner-thread service that turns matched (raw frame, metric batch) pairs from
// VisionController into sensor-neutral ObstacleObservations (#94 94c).
//
// - One detector job runs on this controller's own worker thread, plus at most
//   one pending pair that a newer one replaces: never a frame backlog, and the
//   30 Hz AprilTag path is never blocked. Pairs closer than `period` to the last
//   accepted frame are skipped.
// - The worker owns the detector and the camera-private CellLabelMap (built from
//   the workspace calibration on the first frame of each source, size and
//   calibration, then reused). Pixels and labels never leave it; observations
//   carry metric cell evidence, identity, sequence, capture time and layout.
// - Robots measured in the same frame's batch are masked (approximate ground
//   disc). The batch, including its v5 placement report, rides along unchanged.
// - Any change of source, image size, calibration or the enable switch starts a
//   new input generation: queued pairs are dropped, in-flight results are
//   discarded, the background is reset, and a null observation is published.
// - Disabled is the default: nothing is processed and the world model, its
//   obstacles and the planning maps are never touched by this controller.
// shutdown() drops pending work; the worker finishes its job and stops.
class ObstacleDetectionController final : public QObject {
    Q_OBJECT
public:
    // Throws std::invalid_argument for a missing detector/undistorter or settings
    // validateObstacleDetectionSettings rejects.
    ObstacleDetectionController(std::unique_ptr<IObstacleDetector> detector,
                                std::shared_ptr<const ICalibrationUndistorter> undistorter,
                                ObstacleDetectionSettings settings, QObject* parent = nullptr);
    ~ObstacleDetectionController() override;
    ObstacleDetectionController(const ObstacleDetectionController&) = delete;
    ObstacleDetectionController& operator=(const ObstacleDetectionController&) = delete;

    void setEnabled(bool enabled);
    [[nodiscard]] bool enabled() const noexcept { return settings_.enabled; }
    // The active workspace profile; nullopt or an unusable profile stops detection.
    void setCalibration(std::optional<WorkspaceCalibrationProfile> profile);
    // Connect to VisionController::matchedFrameAvailable.
    void receiveMatched(const QString& sourceId, FramePtr frame, MetricObservationBatchPtr batch);
    // The next matched frame becomes the empty-table reference (operator action).
    // Ignored until a frame has bound the source. Retries a failed pixel-to-cell map once.
    // The previous result is withdrawn at once (a null observation is published)
    // and results still computed against the old background are discarded.
    void requestBackgroundCapture();
    void clearBackground();

    [[nodiscard]] const ObstacleObservationPtr& latest() const noexcept { return latest_; }
    // Camera-private foreground of the latest observation, for the debug preview only.
    [[nodiscard]] const std::shared_ptr<const PixelMask>& latestForeground() const noexcept { return foreground_; }
    [[nodiscard]] const ObstacleDetectionDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    [[nodiscard]] const ObstacleDetectionSettings& settings() const noexcept { return settings_; }
    [[nodiscard]] std::uint64_t inputGeneration() const noexcept { return generation_; }
    [[nodiscard]] bool busy() const noexcept { return running_; }
    [[nodiscard]] QString status() const { return status_; }

    void shutdown();
    [[nodiscard]] bool isStopped() const { return worker_.isFinished(); }

signals:
    // Owner-thread delivery; null invalidates the previous observation.
    void observationAvailable(ObstacleObservationPtr observation);
    void changed();
    void stopped();

private:
    struct Job {
        std::uint64_t generation{};
        std::uint64_t backgroundEpoch{};
        bool captureBackground{};
        FramePtr frame;
        MetricObservationBatchPtr batch;
        std::string sourceId;
    };
    struct Result;

    void invalidate(const QString& reason);
    void launch(Job job);
    void finished(std::uint64_t generation, std::shared_ptr<Result> result);
    void describe();

    // Owner-thread state.
    ObstacleDetectionSettings settings_;
    std::shared_ptr<IObstacleDetector> detector_;          // Used on the worker only.
    std::shared_ptr<const ICalibrationUndistorter> undistorter_;
    std::shared_ptr<const WorkspaceCalibrationProfile> profile_;
    std::shared_ptr<const OccupancyGridLayout> layout_;
    std::string calibrationRevision_;
    std::shared_ptr<const CellLabelMap> labels_;
    QString sourceId_;
    std::uint32_t width_{}, height_{};
    std::optional<Timestamp> lastAccepted_;
    std::optional<Job> pending_;
    ObstacleObservationPtr latest_;
    std::shared_ptr<const PixelMask> foreground_;
    ObstacleDetectionDiagnostics diagnostics_;
    QString problem_;
    QString status_;
    std::uint64_t generation_{};
    std::uint64_t backgroundEpoch_{};
    bool captureInFlight_{}; // A capture job is running or queued.
    bool labelFailure_{};    // The pixel-to-cell map failed; wait for a new generation.
    bool running_{};
    bool shuttingDown_{};

    // Worker-only state (touched inside jobs, which never overlap).
    std::uint64_t workerBackgroundEpoch_{};
    std::optional<CellLabelMapKey> workerMaskKey_;

    QThread worker_;
    QObject* context_{};
};

} // namespace micro_robot

Q_DECLARE_METATYPE(micro_robot::ObstacleObservationPtr)
