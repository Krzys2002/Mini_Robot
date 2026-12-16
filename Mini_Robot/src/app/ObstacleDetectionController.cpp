#include "app/ObstacleDetectionController.hpp"

#include "calibration/TabletopProjection.hpp"

#include <QMetaObject>
#include <QStringList>

#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {

constexpr double kPercent = 100.0;

[[nodiscard]] double milliseconds(Duration duration)
{
    return std::chrono::duration<double, std::milli>(duration).count();
}

constexpr double kMillimetresPerMetre = 1000.0;

// One clause per robot: how it was masked, its pose skew and motion growth, or
// why it was not masked; plus a warning when any mask is the approximate disc.
[[nodiscard]] QString robotMaskSummary(const std::vector<RobotMaskEntry>& entries, std::size_t maskedCells)
{
    if (entries.empty()) return {};
    QStringList parts;
    bool approximate = false;
    for (const auto& entry : entries) {
        auto part = QStringLiteral("robot %1 %2").arg(entry.robot.value()).arg(QString::fromUtf8(robotMaskReasonName(entry.reason)));
        if (entry.reason == RobotMaskReason::RecentPose)
            part += QStringLiteral(" (%1 ms old, +%2 mm)")
                        .arg(milliseconds(*entry.poseSkew), 0, 'f', 0)
                        .arg(entry.motionGrowth.value * kMillimetresPerMetre, 0, 'f', 0);
        else if (!entry.masked() && entry.poseSkew)
            part += QStringLiteral(" (%1 ms, %2), not masked")
                        .arg(milliseconds(*entry.poseSkew), 0, 'f', 0)
                        .arg(QString::fromUtf8(trackingStatusName(entry.tracking)));
        else if (!entry.masked())
            part += QStringLiteral(", not masked");
        if (entry.masked() && entry.approximate) approximate = true;
        parts << part;
    }
    auto summary = QStringLiteral(" Robot masks (%1 cells): %2.").arg(maskedCells).arg(parts.join(QStringLiteral("; ")));
    if (approximate)
        summary += QStringLiteral(" Robot mask approximate: ground disc only (no v4 camera pose, or the camera is not "
                                  "above the robot); a tall robot seen obliquely can leak.");
    return summary;
}

} // namespace

// Worker output for one job; only the fields of what the job did are set.
struct ObstacleDetectionController::Result {
    std::shared_ptr<const CellLabelMap> labels;
    bool labelFailure{};
    bool capture{};
    bool captured{};
    std::uint64_t backgroundEpoch{}; // Of the job; detection results from an older epoch are stale.
    std::uint64_t frameSequence{};
    ObstacleObservationPtr observation;
    std::shared_ptr<const PixelMask> foreground;
    ObstacleSegmentationStats segmentation;
    std::string placement;
    std::string error;
    bool mismatched{};
    std::vector<RobotMaskEntry> robotMasks;
    std::size_t robotMaskedCells{};
};

std::string validateObstacleDetectionSettings(const ObstacleDetectionSettings& settings)
{
    if (settings.period.count() <= 0) return "Detection period must be positive.";
    if (auto error = validateCellEvidenceSettings(settings.evidence); !error.empty()) return error;
    return validateRobotMaskSettings(settings.robotMask);
}

ObstacleDetectionSettings obstacleDetectionSettings(const ObstacleDetectionConfig& config, const RobotBodyModel& body,
                                                    GridSpec grid)
{
    ObstacleDetectionSettings settings;
    settings.enabled = config.enabled;
    settings.period = config.period;
    settings.evidence = {config.minPixelsPerCell, config.minHitPixels, config.hitFraction, config.freeFraction};
    settings.robotMask = {body, Meters{config.robotMaskMarginMeters}, config.maxMaskPoseSkew,
                          Meters{config.maxMaskMotionGrowthMeters}, config.lostRobotHold};
    settings.grid = grid;
    return settings;
}

BackgroundDifferenceSettings backgroundDifferenceSettings(const ObstacleDetectionConfig& config)
{
    return {config.lumaThreshold, config.chromaThreshold, config.minBlobPixels};
}

ObstacleDetectionController::ObstacleDetectionController(std::unique_ptr<IObstacleDetector> detector,
                                                         std::shared_ptr<const ICalibrationUndistorter> undistorter,
                                                         ObstacleDetectionSettings settings, QObject* parent)
    : QObject(parent), settings_(std::move(settings)), detector_(std::move(detector)),
      undistorter_(std::move(undistorter))
{
    if (!detector_) throw std::invalid_argument("Obstacle detector is required");
    if (!undistorter_) throw std::invalid_argument("Point undistorter is required");
    if (auto error = validateObstacleDetectionSettings(settings_); !error.empty()) throw std::invalid_argument(error);
    qRegisterMetaType<ObstacleObservationPtr>();
    context_ = new QObject;
    context_->moveToThread(&worker_);
    connect(&worker_, &QThread::finished, context_, &QObject::deleteLater);
    connect(&worker_, &QThread::finished, this, &ObstacleDetectionController::stopped);
    worker_.setObjectName(QStringLiteral("ObstacleDetectionWorker"));
    worker_.start();
    describe();
}

ObstacleDetectionController::~ObstacleDetectionController()
{
    worker_.quit();
    worker_.wait();
}

void ObstacleDetectionController::invalidate(const QString& reason)
{
    ++generation_;
    ++backgroundEpoch_;
    pending_.reset();
    lastAccepted_.reset();
    captureInFlight_ = false;
    labelFailure_ = false;
    const auto counters = diagnostics_;
    diagnostics_ = {};
    diagnostics_.processed = counters.processed;
    diagnostics_.throttled = counters.throttled;
    diagnostics_.replaced = counters.replaced;
    diagnostics_.discarded = counters.discarded;
    diagnostics_.mismatched = counters.mismatched;
    problem_ = reason;
    const bool hadObservation = latest_ != nullptr;
    latest_.reset();
    foreground_.reset();
    if (hadObservation) emit observationAvailable({});
}

void ObstacleDetectionController::setEnabled(bool enabled)
{
    if (shuttingDown_ || settings_.enabled == enabled) return;
    settings_.enabled = enabled;
    invalidate({});
    describe();
    emit changed();
}

void ObstacleDetectionController::setCalibrationIdentity(const QString& identity)
{
    if (shuttingDown_ || identity == calibrationIdentity_) return;
    // A map built (or failed) under the previous identity must not be reused.
    invalidate({});
    calibrationIdentity_ = identity;
    describe();
    emit changed();
}

void ObstacleDetectionController::setCalibration(std::optional<WorkspaceCalibrationProfile> profile)
{
    if (shuttingDown_) return;
    const auto revision = profile ? calibrationRevisionOf(*profile) : std::string{};
    if (profile_ && profile && revision == calibrationRevision_) return;
    if (!profile_ && !profile) return;
    invalidate({});
    profile_.reset();
    maskCamera_ = {};
    layout_.reset();
    calibrationRevision_.clear();
    if (profile) {
        const auto projection = TabletopProjector::create(*profile);
        auto layout = OccupancyGridLayout::create(profile->bounds, settings_.grid);
        if (!projection) {
            problem_ = QStringLiteral("the workspace calibration cannot map pixels to the table: %1")
                           .arg(QString::fromStdString(projection.message));
        } else if (!layout) {
            problem_ = QStringLiteral("the planning grid is rejected for this workspace.");
        } else if (revision.empty()) {
            problem_ = QStringLiteral("the workspace calibration has no stable identity.");
        } else {
            profile_ = std::make_shared<const WorkspaceCalibrationProfile>(std::move(*profile));
            maskCamera_ = robotMaskCameraOf(*profile_);
            layout_ = std::make_shared<const OccupancyGridLayout>(std::move(*layout.layout));
            calibrationRevision_ = revision;
        }
    }
    describe();
    emit changed();
}

void ObstacleDetectionController::receiveMatched(const QString& sourceId, FramePtr frame,
                                                 MetricObservationBatchPtr batch)
{
    if (shuttingDown_) return;
    if (!frame) {
        if (!sourceId_.isEmpty() || latest_) {
            invalidate({});
            sourceId_.clear();
            width_ = height_ = 0;
            describe();
            emit changed();
        }
        return;
    }
    if (sourceId != sourceId_ || frame->width != width_ || frame->height != height_) {
        invalidate({});
        sourceId_ = sourceId;
        width_ = frame->width;
        height_ = frame->height;
        describe();
        emit changed();
    }
    if (!settings_.enabled || !profile_ || !layout_ || labelFailure_) return;
    if (batch && (batch->provenance.frameSequence != frame->sequence || batch->provenance.observedAt != frame->capturedAt)) {
        ++diagnostics_.mismatched;
        return;
    }
    const bool capture = diagnostics_.background == BackgroundState::CapturePending && !captureInFlight_;
    if (!capture) {
        if (diagnostics_.background != BackgroundState::Captured) return;
        if (lastAccepted_ && frame->capturedAt - *lastAccepted_ < settings_.period) {
            ++diagnostics_.throttled;
            return;
        }
    }
    lastAccepted_ = frame->capturedAt;
    if (capture) captureInFlight_ = true;
    Job job{generation_, backgroundEpoch_, capture, std::move(frame), std::move(batch), sourceId.toStdString(),
            (calibrationIdentity_.isEmpty() ? sourceId : calibrationIdentity_).toStdString(),
            !capture && robotStates_ ? robotStates_() : std::map<RobotId, RobotState>{}};
    if (!running_) {
        launch(std::move(job));
        return;
    }
    if (pending_) {
        ++diagnostics_.replaced;
        job.captureBackground = job.captureBackground || pending_->captureBackground;
    }
    pending_ = std::move(job);
}

void ObstacleDetectionController::requestBackgroundCapture()
{
    // A request needs a bound source: the next frame of that source is captured.
    if (shuttingDown_ || !settings_.enabled || !profile_ || sourceId_.isEmpty()) return;
    if (diagnostics_.background == BackgroundState::CapturePending) return;
    diagnostics_.background = BackgroundState::CapturePending;
    captureInFlight_ = false;
    // An explicit request retries a failed pixel-to-cell map once.
    labelFailure_ = false;
    problem_.clear();
    // Everything detected against the previous reference is stale from here on:
    // withdraw the shown result, drop a queued pair, and let a new epoch discard
    // any job still running against the old background.
    ++backgroundEpoch_;
    pending_.reset();
    diagnostics_.counts = {};
    diagnostics_.segmentation = {};
    diagnostics_.frameSequence.reset();
    diagnostics_.processingTime = {};
    diagnostics_.placement.clear();
    const bool hadObservation = latest_ != nullptr;
    latest_.reset();
    foreground_.reset();
    describe();
    emit changed();
    if (hadObservation) emit observationAvailable({});
}

void ObstacleDetectionController::clearBackground()
{
    if (shuttingDown_ || diagnostics_.background == BackgroundState::None) return;
    invalidate({});
    describe();
    emit changed();
}

void ObstacleDetectionController::launch(Job job)
{
    running_ = true;
    QMetaObject::invokeMethod(
        context_,
        [this, job = std::move(job), detector = detector_, undistorter = undistorter_, profile = profile_,
         layout = layout_, revision = calibrationRevision_, labels = labels_, settings = settings_,
         camera = maskCamera_] {
            const auto started = MonotonicClock::now();
            auto result = std::make_shared<Result>();
            result->capture = job.captureBackground;
            result->backgroundEpoch = job.backgroundEpoch;
            result->frameSequence = job.frame->sequence;
            try {
                const CellLabelMapKey expected{job.calibrationIdentity, job.frame->width, job.frame->height,
                                               revision,           profile->frameId, layout->key()};
                auto map = labels;
                if (!map || !(map->key() == expected)) {
                    auto build = CellLabelMap::build(*profile, revision, *layout, job.calibrationIdentity, job.frame->width,
                                                     job.frame->height, *undistorter);
                    if (build) {
                        map = std::make_shared<const CellLabelMap>(std::move(*build.map));
                    } else {
                        // The previous map belongs to another source, size or
                        // calibration: never capture, detect or report coverage with it.
                        map.reset();
                        result->labelFailure = true;
                        result->error = "no pixel-to-cell map: " + build.message;
                    }
                }
                if (map) {
                    result->labels = map;
                    if (workerBackgroundEpoch_ != job.backgroundEpoch) {
                        detector->resetBackground();
                        workerBackgroundEpoch_ = job.backgroundEpoch;
                    }
                    if (!workerMaskKey_ || !(*workerMaskKey_ == map->key())) {
                        detector->setWorkspaceMask(map->workspaceMask());
                        workerMaskKey_ = map->key();
                    }
                    if (job.captureBackground) {
                        const auto captured = detector->captureBackground(*job.frame);
                        result->captured = captured.applied;
                        result->error = captured.error;
                    } else {
                        auto outcome = detector->detect(*job.frame);
                        if (outcome.status != ObstacleDetectionStatus::Valid || !outcome.mask) {
                            result->error = outcome.error.empty() ? "detection failed" : outcome.error;
                        } else {
                            const auto robotMask = buildRobotMask(
                                *layout,
                                RobotMaskFrame{job.sourceId, profile->frameId, job.frame->sequence,
                                               job.frame->capturedAt, job.batch},
                                job.robots, camera, settings.robotMask);
                            auto evidence = robotMask.applied()
                                ? buildCellEvidence(*map, outcome.mask->foreground, robotMask.cells, settings.evidence)
                                : std::nullopt;
                            result->robotMasks = robotMask.robots;
                            result->robotMaskedCells = robotMask.maskedCells;
                            if (!robotMask.applied()) {
                                result->mismatched = true;
                                result->error = "a robot measurement belongs to another frame; frame skipped";
                            } else if (!evidence) {
                                result->error = "the foreground does not match the pixel-to-cell map";
                            } else {
                                auto observation = std::make_shared<ObstacleObservation>(ObstacleObservation{
                                    .sourceId = job.sourceId,
                                    .inputGeneration = job.generation,
                                    .calibrationRevision = revision,
                                    .frameId = profile->frameId,
                                    .layout = layout->key(),
                                    .frameSequence = job.frame->sequence,
                                    .capturedAt = job.frame->capturedAt,
                                    .processingTime = MonotonicClock::now() - started,
                                    .counts = evidence->counts,
                                    .cells = std::move(evidence->cells),
                                    .matchedBatch = job.batch,
                                });
                                result->segmentation = outcome.mask->stats;
                                result->foreground =
                                    std::make_shared<const PixelMask>(std::move(outcome.mask->foreground));
                                if (job.batch && job.batch->placement) result->placement = job.batch->placement->message;
                                result->observation = std::move(observation);
                            }
                        }
                    }
                }
            } catch (const std::exception& error) {
                result->observation.reset();
                result->error = std::string{"obstacle detection failed: "} + error.what();
            } catch (...) {
                result->observation.reset();
                result->error = "obstacle detection failed";
            }
            QMetaObject::invokeMethod(
                this, [this, generation = job.generation, result] { finished(generation, result); },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
}

void ObstacleDetectionController::finished(std::uint64_t generation, std::shared_ptr<Result> result)
{
    running_ = false;
    if (shuttingDown_) return;
    bool published = false;
    // A detection result computed against a background the operator has since
    // replaced is discarded like one from an obsolete generation.
    const bool staleBackground = !result->capture && result->backgroundEpoch != backgroundEpoch_;
    if (generation != generation_ || staleBackground) {
        ++diagnostics_.discarded;
    } else {
        if (result->labels) {
            labels_ = result->labels;
            diagnostics_.imagePixels = static_cast<std::size_t>(labels_->width()) * labels_->height();
            diagnostics_.labeledPixels = labels_->labeledPixels();
            diagnostics_.cellCount = labels_->cellCount();
        }
        if (result->labelFailure) {
            labelFailure_ = true;
            pending_.reset();
            // No map fits the current input: report no coverage rather than the old map's.
            labels_.reset();
            diagnostics_.imagePixels = 0;
            diagnostics_.labeledPixels = 0;
            diagnostics_.cellCount = 0;
            if (result->capture) {
                captureInFlight_ = false;
                diagnostics_.background = BackgroundState::None;
            }
            problem_ = QString::fromStdString(result->error);
        } else if (result->capture) {
            captureInFlight_ = false;
            if (result->captured) {
                diagnostics_.background = BackgroundState::Captured;
                diagnostics_.backgroundFrame = result->frameSequence;
                problem_.clear();
            } else {
                diagnostics_.background = BackgroundState::None;
                problem_ = QStringLiteral("background capture failed: %1").arg(QString::fromStdString(result->error));
            }
        } else if (result->mismatched) {
            ++diagnostics_.mismatched;
            problem_ = QString::fromStdString(result->error);
        } else if (result->observation) {
            latest_ = std::move(result->observation);
            diagnostics_.robotMasks = std::move(result->robotMasks);
            diagnostics_.robotMaskedCells = result->robotMaskedCells;
            foreground_ = std::move(result->foreground);
            diagnostics_.counts = latest_->counts;
            diagnostics_.segmentation = result->segmentation;
            diagnostics_.frameSequence = latest_->frameSequence;
            diagnostics_.processingTime = latest_->processingTime;
            diagnostics_.placement = std::move(result->placement);
            ++diagnostics_.processed;
            problem_.clear();
            published = true;
        } else if (!result->error.empty()) {
            problem_ = QString::fromStdString(result->error);
        }
    }
    if (pending_) {
        auto job = std::move(*pending_);
        pending_.reset();
        launch(std::move(job));
    }
    describe();
    emit changed();
    if (published) emit observationAvailable(latest_);
}

void ObstacleDetectionController::describe()
{
    const auto& d = diagnostics_;
    if (shuttingDown_) {
        status_ = QStringLiteral("Obstacle detection: stopped.");
    } else if (!settings_.enabled) {
        status_ = QStringLiteral("Obstacle detection off: planning uses manual obstacles only.");
    } else if (!problem_.isEmpty()) {
        status_ = QStringLiteral("Obstacle detection: %1").arg(problem_);
    } else if (!profile_) {
        status_ = QStringLiteral("Obstacle detection: activate a workspace calibration.");
    } else if (sourceId_.isEmpty()) {
        status_ = QStringLiteral("Obstacle detection: waiting for camera frames.");
    } else if (d.background == BackgroundState::None) {
        status_ = QStringLiteral("Obstacle detection: clear the table of obstacles and robots, then capture the "
                                 "empty-table background.");
    } else if (d.background == BackgroundState::CapturePending) {
        status_ = QStringLiteral("Obstacle detection: capturing the empty-table background…");
    } else if (!latest_) {
        status_ = QStringLiteral("Obstacle detection: background captured at frame %1; waiting for the next frame.")
                      .arg(d.backgroundFrame.value_or(0));
    } else {
        const auto& c = d.counts;
        const double coverage = d.imagePixels ? kPercent * static_cast<double>(d.labeledPixels) / d.imagePixels : 0.0;
        status_ = QStringLiteral("Obstacle detection frame %1: %2 hit, %3 ambiguous, %4 free, %5 masked; %6 of %7 cells "
                                 "observable, %8% of the image on the table. Gain %9, %10 foreground px (%11 speckles "
                                 "removed), %12 ms. Background from frame %13.")
                      .arg(*d.frameSequence)
                      .arg(c.hit)
                      .arg(c.ambiguous)
                      .arg(c.free)
                      .arg(c.masked)
                      .arg(c.observable())
                      .arg(d.cellCount)
                      .arg(coverage, 0, 'f', 1)
                      .arg(d.segmentation.luminanceGain, 0, 'f', 2)
                      .arg(d.segmentation.foregroundPixels)
                      .arg(d.segmentation.rejectedComponents)
                      .arg(milliseconds(d.processingTime), 0, 'f', 1)
                      .arg(d.backgroundFrame.value_or(0));
        if (!d.segmentation.chromaUsed)
            status_ += QStringLiteral(" Grey frames: shadows cannot be told from obstacles.");
        if (!d.placement.empty())
            status_ += QStringLiteral(" Reference placement: %1").arg(QString::fromStdString(d.placement));
        status_ += robotMaskSummary(d.robotMasks, d.robotMaskedCells);
    }
}

void ObstacleDetectionController::shutdown()
{
    if (shuttingDown_) return;
    shuttingDown_ = true;
    ++generation_;
    pending_.reset();
    const bool hadObservation = latest_ != nullptr;
    latest_.reset();
    foreground_.reset();
    worker_.quit();
    describe();
    if (hadObservation) emit observationAvailable({});
    emit changed();
}

} // namespace micro_robot
