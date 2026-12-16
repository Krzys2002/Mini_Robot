#include "app/VisionController.hpp"

#include <QMetaObject>
#include "calibration/WorkspaceProfile.hpp"
#include <set>
#include <algorithm>
#include <cmath>

#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {
std::optional<UndistortedVisionPreview> undistortPreview(const VisionDebugFrame& preview,
    ICalibrationUndistorter& undistorter, const IntrinsicCalibration& intrinsics)
{
    const auto& original = *preview.frame;
    UndistortedVisionPreview corrected;
    std::vector<ImageCorner> corners;
    for (const auto& marker : preview.markers) {
        if (!std::all_of(marker.marker.corners.begin(), marker.marker.corners.end(),
                [](const MarkerCorner& p) { return std::isfinite(p.u) && std::isfinite(p.v); }))
            continue;
        corrected.markers.push_back(marker);
        for (const auto& point : marker.marker.corners) corners.push_back({point.u, point.v});
    }

    auto result = undistorter.undistortWithCorners(original, intrinsics, corners);
    if (!result.error.empty() || !result.frame || !isValidFrame(*result.frame)
        || result.frame->sequence != original.sequence || result.frame->capturedAt != original.capturedAt
        || result.frame->width != original.width || result.frame->height != original.height
        || result.frame->pixelFormat != original.pixelFormat)
        return {};

    corrected.frame = std::move(result.frame);
    if (result.corners.size() != corners.size()) corrected.markers.clear();
    auto point = result.corners.begin();
    for (auto& marker : corrected.markers) {
        for (auto& corner : marker.marker.corners) {
            corner = {point->u, point->v};
            ++point;
        }
        marker.geometry = markerGeometry(marker.marker.corners);
    }
    return corrected;
}
}

VisionController::VisionController(std::unique_ptr<IMarkerDetector> detector, LogChannel log, QObject* parent)
    : VisionController(std::move(detector), std::move(log), RobotMarkerMap{}, parent)
{
}
VisionController::VisionController(std::unique_ptr<IMarkerDetector> detector, LogChannel log,
                                   RobotMarkerMap markerMap, QObject* parent)
    : QObject(parent), log_(std::move(log)), markerMap_(std::move(markerMap)), detector_(std::move(detector))
{
    if (!detector_) throw std::invalid_argument("Marker detector is required");
    qRegisterMetaType<MarkerDetectionsPtr>();
    qRegisterMetaType<VisionDebugFramePtr>();
    qRegisterMetaType<MetricObservationBatchPtr>();
    qRegisterMetaType<ReferenceFramePtr>();
    referenceWatchdog_.setInterval(static_cast<int>(ReferenceWatchdogPeriod.count()));
    connect(&referenceWatchdog_,&QTimer::timeout,this,[this] {
        if(shuttingDown_ || !streaming_ || referenceExpired_ || !workspace_ || !workspace_->references || !lastPlacement_) return;
        const auto now=MonotonicClock::now();
        if(now>=lastPlacement_->assessedAt && now-lastPlacement_->assessedAt<=workspace_->references->policy.maximumEvidenceAge) return;
        referenceExpired_=true;
        auto expired=std::make_shared<MetricObservationBatch>();
        expired->status=lastPlacement_->state==PlacementConsistency::ConfirmedDrift?MetricObservationStatus::PlacementDrift:MetricObservationStatus::PlacementUnverified;
        expired->error="Reference monitoring expired; robot measurements withheld until fresh evidence/revalidation.";
        expired->placement=lastPlacement_; expired->placement->permitsMeasurements=false;
        expired->placement->message=expired->error;
        if(expired->status!=MetricObservationStatus::PlacementDrift) expired->placement->state=PlacementConsistency::InsufficientEvidence;
        const auto generation=generation_; const auto source=sourceId_;
        emit metricObservationsAvailable(source,expired);
        if(generation==generation_ && !shuttingDown_ && streaming_) describe(QString::fromStdString(expired->error));
    });
    referenceWatchdog_.start();
    workerContext_ = new QObject;
    workerContext_->moveToThread(&worker_);
    connect(&worker_, &QThread::finished, workerContext_, &QObject::deleteLater);
    previewContext_ = new QObject;
    previewContext_->moveToThread(&previewWorker_);
    connect(&previewWorker_, &QThread::finished, previewContext_, &QObject::deleteLater);
    const auto notifyStopped = [this] {
        if (isStopped() && !stoppedEmitted_) {
            stoppedEmitted_ = true;
            emit stopped();
        }
    };
    connect(&worker_, &QThread::finished, this, notifyStopped);
    connect(&previewWorker_, &QThread::finished, this, notifyStopped);
    worker_.start();
    previewWorker_.start();
}
VisionController::~VisionController()
{
    worker_.quit();
    previewWorker_.quit();
    worker_.wait();
    previewWorker_.wait();
}
void VisionController::describe(const QString& text)
{
    description_ = text;
    emit descriptionChanged(description_);
}
void VisionController::invalidate()
{
    ++generation_; ++referenceDraftGeneration_;
    invalidatePreviewJobs();
    lastPlacement_.reset(); referenceExpired_=false;
    pending_.reset();
    outputRate_.reset();
    metrics_.reset(); ++statisticsEpoch_;
    lastSequence_.reset();
    seenRobots_.clear();
    width_ = height_ = 0;
    emit observationsAvailable(sourceId_, {});
    emit metricObservationsAvailable(sourceId_, {});
    emit referenceObservationsAvailable({});
    emit previewAvailable(sourceId_, {});
    emit matchedFrameAvailable(sourceId_, {}, {});
}
void VisionController::setInput(const QString& sourceId, bool streaming)
{
    if (shuttingDown_) return;
    if (sourceId == sourceId_ && streaming == streaming_) return;
    previewCalibration_.reset();
    invalidate();
    if (sourceId != sourceId_) calibrationIdentity_.clear();
    sourceId_ = sourceId;
    streaming_ = streaming && !sourceId.isEmpty();
    describe(streaming_ ? QStringLiteral("AprilTag: waiting for camera frames")
                        : QStringLiteral("AprilTag: camera inactive"));
}
void VisionController::setCalibrationIdentity(const QString& identity)
{
    if (shuttingDown_ || identity == calibrationIdentity_) return;
    // In-flight work captured the previous identity at dispatch.
    invalidate();
    calibrationIdentity_ = identity;
}
void VisionController::setMetricConverter(std::unique_ptr<IMetricObservationConverter> converter)
{
    if (shuttingDown_) return;
    invalidate();
    metricConverter_ = std::move(converter);
}
void VisionController::setWorkspaceCalibration(std::optional<WorkspaceCalibrationProfile> profile)
{
    if (shuttingDown_) return;
    invalidate();
    calibrationRevision_.reset();
    if(profile && validateWorkspaceCalibrationProfile(*profile).empty()) {
        try { calibrationRevision_=std::make_shared<const std::string>(serializeWorkspaceProfile(*profile)); }
        catch(const std::exception& e) { log_.warning(std::string{"Calibration revision unavailable: "}+e.what()); }
    }
    workspace_ = std::move(profile);
}
void VisionController::setQualityGates(LocalizationQualityGates gates) {
    validateQualityGates(gates);
    if(shuttingDown_) return;
    qualityGates_=std::move(gates);
}
void VisionController::setDebugEnabled(bool enabled) {
    if(shuttingDown_ || debugEnabled_==enabled) return;
    debugEnabled_=enabled; metrics_.reset(); ++statisticsEpoch_;
    invalidatePreviewJobs();
    if(!enabled) emit previewAvailable(sourceId_,{});
}
void VisionController::setPreviewUndistorter(std::unique_ptr<ICalibrationUndistorter> undistorter)
{
    invalidatePreviewJobs();
    previewUndistorter_ = std::move(undistorter);
}
void VisionController::setPreviewCalibration(const std::optional<IntrinsicCalibration>& calibration)
{
    if (shuttingDown_ || (!calibration && !previewCalibration_)) return;
    if (calibration && previewCalibration_ && calibration->sourceId == previewCalibration_->sourceId
        && calibration->width == previewCalibration_->width && calibration->height == previewCalibration_->height
        && calibration->cameraMatrix == previewCalibration_->cameraMatrix
        && calibration->distortion == previewCalibration_->distortion) return;
    previewCalibration_ = calibration && validateIntrinsicCalibration(*calibration).empty()
        ? std::make_shared<const IntrinsicCalibration>(*calibration) : nullptr;
    invalidatePreviewJobs();
    emit previewAvailable(sourceId_, {});
}
void VisionController::setUndistortedPreviewEnabled(bool enabled)
{
    if (shuttingDown_ || undistortedPreviewEnabled_ == enabled) return;
    undistortedPreviewEnabled_ = enabled;
    invalidatePreviewJobs();
}
void VisionController::setFrameLoggingEnabled(bool enabled) {
    if(shuttingDown_ || frameLoggingEnabled_==enabled) return;
    frameLoggingEnabled_=enabled; metrics_.reset(); ++statisticsEpoch_;
}
bool VisionController::recordPublication(const MetricObservationBatch& batch,
    const std::vector<RobotId>& accepted,const std::vector<RobotId>& rejected,Timestamp start,Timestamp end) {
    if(batch.provenance.inputGeneration!=generation_ || batch.timing.statisticsEpoch!=statisticsEpoch_ || shuttingDown_) return false;
    const auto instrumentationStart=MonotonicClock::now();
    auto failures=rejected;
    for(const auto& row:batch.diagnostics) if(row.robotId && row.reason!=MeasurementRejection::None) {
        failures.push_back(*row.robotId); metrics_.rejection(*row.robotId,measurementRejectionName(row.reason));
    }
    std::sort(failures.begin(),failures.end()); failures.erase(std::unique(failures.begin(),failures.end()),failures.end());
    metrics_.publication(batch.provenance,start,end,accepted,failures,batch.missingRobots);
    metrics_.instrumentation(MonotonicClock::now()-instrumentationStart);
    return true;
}
void VisionController::setReferenceDraft(std::optional<WorkspaceCalibrationProfile> profile)
{
    if(shuttingDown_) return;
    if(profile && (!profile->references || !profile->localization)) profile.reset();
    if(!profile && !referenceDraft_) return;
    if(profile && referenceDraft_ && profile->references->revision==referenceDraft_->references->revision
        && profile->frameId==referenceDraft_->frameId && profile->localization->revision==referenceDraft_->localization->revision
        && referenceCameraBinding(profile->intrinsics)==referenceCameraBinding(referenceDraft_->intrinsics)) return;
    ++referenceDraftGeneration_; referenceDraft_=std::move(profile);
    emit referenceObservationsAvailable({});
}
void VisionController::receiveFrame(FramePtr frame)
{
    if (shuttingDown_ || !streaming_ || !frame) return;
    if (!isValidFrame(*frame)) {
        ++metrics_.invalidFrames;
        log_.warning("AprilTag input rejected: invalid frame");
        describe(QStringLiteral("AprilTag: invalid input frame"));
        return;
    }
    if (width_ && (width_ != frame->width || height_ != frame->height)) invalidate();
    if (lastSequence_ && (frame->sequence <= *lastSequence_ || frame->capturedAt <= lastCapture_)) { ++metrics_.outOfOrder; return; }
    if(lastSequence_) metrics_.sequenceGaps+=frame->sequence-*lastSequence_-1;
    pendingEnqueued_=MonotonicClock::now();
    metrics_.input(frame->timing.receivedAt.value_or(pendingEnqueued_));
    if(pending_) ++metrics_.pendingReplaced;
    lastSequence_ = frame->sequence;
    lastCapture_ = frame->capturedAt;
    width_ = frame->width;
    height_ = frame->height;
    pending_ = std::move(frame);
    dispatch();
}
void VisionController::dispatch()
{
    if (busy_ || !pending_ || shuttingDown_ || !streaming_) return;
    busy_ = true;
    const auto frame = std::exchange(pending_, {});
    const auto generation = generation_;
    const auto detector = detector_;
    const auto markerMap = markerMap_;
    const auto converter = metricConverter_;
    const auto workspace = workspace_;
    const auto referenceDraft=referenceDraft_;
    const auto referenceGeneration=referenceDraftGeneration_;
    const auto sourceName = sourceId_.toStdString();
    const auto calibrationName = calibrationIdentity().toStdString();
    const auto enqueued=pendingEnqueued_;
    const auto debugEnabled=debugEnabled_;
    const auto previewGeneration = previewGeneration_;
    const auto cameraIntrinsics = previewCalibration_;
    const bool previewCorrectionAvailable = bool(previewUndistorter_);
    const auto revision=calibrationRevision_;
    const auto statisticsEpoch=statisticsEpoch_;
    QMetaObject::invokeMethod(workerContext_, [this, detector, markerMap, converter, workspace, referenceDraft, referenceGeneration, sourceName, calibrationName, frame, generation, enqueued, debugEnabled, previewCorrectionAvailable, cameraIntrinsics, previewGeneration, revision, statisticsEpoch] {
        const auto start = MonotonicClock::now();
        auto result = std::make_shared<MarkerDetections>();
        try {
            *result = detector->detect(*frame);
        } catch (const std::exception& error) {
            result->error = std::string{"AprilTag detector failed: "} + error.what();
        } catch (...) {
            result->error = "AprilTag detector failed with an unknown error";
        }
        if (!result->error.empty()) result->markers.clear();
        result->inputGeneration=generation;
        result->frameSequence = frame->sequence;
        result->capturedAt = frame->capturedAt;
        result->width = frame->width;
        result->height = frame->height;
        result->processingTime = MonotonicClock::now() - start;
        result->provenance = {
            .sourceId = sourceName,
            .frameSequence = frame->sequence,
            .inputGeneration = generation,
            .width = frame->width,
            .height = frame->height,
            .observedAt = frame->capturedAt,
            .timing = frame->timing,
            .frameId = workspace ? std::optional<std::string>{workspace->frameId} : std::nullopt,
            .profileIdentity = revision,
        };
        PipelineTiming timing; timing.statisticsEpoch=statisticsEpoch; timing.enqueuedAt=enqueued; timing.detectionStarted=start;
        timing.detectionFinished=MonotonicClock::now(); timing.converted=bool(converter); timing.debugEnabled=debugEnabled;
        std::shared_ptr<MetricObservationBatch> metric;
        if (converter) {
            try {
                metric = std::make_shared<MetricObservationBatch>(converter->convert(*result, calibrationName, markerMap, workspace));
            } catch (const std::exception& error) {
                metric = std::make_shared<MetricObservationBatch>(MetricObservationBatch{MetricObservationStatus::InvalidGeometry, {}, error.what()});
            } catch (...) {
                metric = std::make_shared<MetricObservationBatch>(MetricObservationBatch{MetricObservationStatus::InvalidGeometry, {}, "Metric conversion failed"});
            }
        }
        ReferenceFramePtr referenceFrame;
        if(converter && referenceDraft && referenceDraft->references) {
            if(workerReferenceGeneration_!=referenceGeneration) { workerReferenceGeneration_=referenceGeneration; workerReferenceCapture_.reset(); }
            if(!workerReferenceCapture_ || frame->capturedAt-*workerReferenceCapture_>=referenceDraft->references->policy.cadence) {
                workerReferenceCapture_=frame->capturedAt;
                try {
                    if(metric && metric->references && metric->references->registryRevision==referenceDraft->references->revision
                        && metric->references->inputCalibrationRevision==referenceDraft->localization->revision) referenceFrame=metric->references;
                    else referenceFrame=converter->referenceObservations(*result,calibrationName,markerMap,*referenceDraft);
                }
                catch(const std::exception& error) { log_.warning(error.what()); }
                catch(...) { log_.warning("Unknown reference acquisition failure"); }
            }
        }
        timing.conversionFinished=MonotonicClock::now();
        if(metric) {
            metric->provenance=result->provenance;
            for(auto& m:metric->measurements) {
                const auto mount=m.provenance.mountingRevision;
                m.provenance=result->provenance; m.provenance.mountingRevision=mount;
            }

        }
        auto preview=debugEnabled?makeVisionDebugFrame(frame,result,markerMap):nullptr;
        std::shared_ptr<const IntrinsicCalibration> optics;
        if (preview && previewCorrectionAvailable) {
            if (workspace && calibrationCompatibilityError(
                    workspace->intrinsics, calibrationName, frame->width, frame->height).empty())
                optics = std::make_shared<const IntrinsicCalibration>(workspace->intrinsics);
            else if (cameraIntrinsics && cameraIntrinsics->width == frame->width && cameraIntrinsics->height == frame->height)
                optics = cameraIntrinsics;
            preview->canUndistort = bool(optics);
        }
        timing.preparedAt=MonotonicClock::now(); timing.debugPreparation=timing.preparedAt-timing.conversionFinished;
        QMetaObject::invokeMethod(this, [this, generation, timing, referenceGeneration, referenceFrame, frame,
            previewGeneration, optics = std::move(optics), result = std::move(result), preview = std::move(preview), metric = std::move(metric)]() mutable {
            busy_ = false;
            if (generation == generation_ && !shuttingDown_ && streaming_) {
                if(metric && metric->placement && workspace_ && workspace_->references) {
                    lastPlacement_=metric->placement; referenceExpired_=false;
                    const auto now=MonotonicClock::now();
                    if(now<metric->placement->assessedAt || now-metric->placement->assessedAt>workspace_->references->policy.maximumEvidenceAge) {
                        auto stale=std::make_shared<MetricObservationBatch>(*metric); stale->measurements.clear();
                        stale->status=stale->placement->state==PlacementConsistency::ConfirmedDrift?MetricObservationStatus::PlacementDrift:MetricObservationStatus::PlacementUnverified;
                        stale->error="Reference evidence expired before publication; any confirmed drift still requires explicit revalidation.";
                        stale->placement->permitsMeasurements=false; stale->placement->message=stale->error;
                        if(stale->status!=MetricObservationStatus::PlacementDrift) stale->placement->state=PlacementConsistency::InsufficientEvidence;
                        metric=std::move(stale);
                    }
                }
                if (!result->error.empty()) log_.warning(result->error);
                const auto logStart=MonotonicClock::now();
                if(frameLoggingEnabled_) log_.debug("AprilTag source=" + sourceId_.toStdString() + " frame=" + std::to_string(result->frameSequence)
                    + " markers=" + std::to_string(result->markers.size()) + " processing_us="
                    + std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(result->processingTime).count()));
                timing.logging=MonotonicClock::now()-logStart; timing.loggingEnabled=frameLoggingEnabled_;
                if (metric) metric->timing = timing;
                const auto deliveryStart=MonotonicClock::now();
                describe(result->error.empty()
                    ? QStringLiteral("AprilTag frame %1: %2 tags, %3 ms").arg(result->frameSequence).arg(result->markers.size())
                        .arg(std::chrono::duration<double, std::milli>(result->processingTime).count(), 0, 'f', 2)
                    : QString::fromStdString(result->error));
                if (metric && generation == generation_ && !shuttingDown_) {
                    if (metric->status != MetricObservationStatus::Valid)
                        describe(description_ + QStringLiteral(" · metric unavailable: %1")
                            .arg(metric->error.empty() ? QStringLiteral("calibration required") : QString::fromStdString(metric->error)));
                    else {
                        const auto& r = metric->rejected;
                        describe(description_ + QStringLiteral(" · metric %1 · rejected: outside %2, geometry %3, duplicate %4, unassigned %5, family %6, mount %7, ray %8")
                            .arg(metric->measurements.size()).arg(r.outsideWorkspace).arg(r.invalidGeometry)
                            .arg(r.duplicateRobot).arg(r.unassignedId).arg(r.unsupportedFamily).arg(r.unknownMount).arg(r.unsupportedRay)
                            + (workspace_ && workspace_->localization ? QStringLiteral(" · axle/body centre")
                                                                    : QStringLiteral(" · tabletop tag centre only")));
                    }
                }
                if(!debugEnabled_) preview.reset();
                if(metric && metric->placement && generation==generation_ && !shuttingDown_)
                    describe(description_+QStringLiteral(" · reference placement: ")+QString::fromStdString(metric->placement->message));
                if (preview && generation == generation_ && !shuttingDown_) {
                    preview->inputGeneration = generation;
                    preview->outputFramesPerSecond = outputRate_.record(MonotonicClock::now());
                }
                const auto source = sourceId_; // Stable even if a direct observer changes input.
                // A synchronous description observer can invalidate the input.
                if (generation == generation_ && !shuttingDown_)
                    emit observationsAvailable(source, result);
                if (generation == generation_ && !shuttingDown_) {
                    if (metric) {
                        if (result->error.empty()) {
                            std::set<RobotId> visible;
                            for (const auto& marker : result->markers) {
                                if (auto id = markerMap_.robotFor(marker.family, marker.id)) visible.insert(*id);
                            }
                            for (const auto id : seenRobots_) {
                                if (!visible.contains(id)) metric->missingRobots.push_back(id);
                            }
                            seenRobots_.insert(visible.begin(), visible.end());
                        }
                    }
                    emit metricObservationsAvailable(source, metric);
                }
                // Same frame and final batch, independent of debug visibility (#94).
                if (generation == generation_ && !shuttingDown_)
                    emit matchedFrameAvailable(source, frame, metric);
                if(generation==generation_ && referenceGeneration==referenceDraftGeneration_ && !shuttingDown_ && referenceFrame)
                    emit referenceObservationsAvailable(referenceFrame);
                // Observation consumers can invalidate or change presentation mode synchronously.
                if (generation == generation_ && previewGeneration == previewGeneration_ && !shuttingDown_) {
                    if (preview && optics && undistortedPreviewEnabled_) {
                        pendingPreview_ = PreviewJob{std::move(preview), std::move(optics), previewGeneration};
                        dispatchPreview();
                    } else {
                        emit previewAvailable(source, preview);
                    }
                }
                timing.delivery=MonotonicClock::now()-deliveryStart;
                if(generation==generation_ && timing.statisticsEpoch==statisticsEpoch_ && !shuttingDown_) {
                    const auto instrumentationStart=MonotonicClock::now();
                    metrics_.pipeline(timing,!result->error.empty(),metric && metric->status!=MetricObservationStatus::Valid);
                    metrics_.instrumentation(MonotonicClock::now()-instrumentationStart);
                }
            }
            dispatch();
        }, Qt::QueuedConnection);
    }, Qt::QueuedConnection);
}
void VisionController::invalidatePreviewJobs()
{
    ++previewGeneration_;
    pendingPreview_.reset();
}

void VisionController::dispatchPreview()
{
    if (previewBusy_ || !pendingPreview_ || shuttingDown_) return;
    previewBusy_ = true;
    auto job = std::move(*std::exchange(pendingPreview_, std::nullopt));
    const auto undistorter = previewUndistorter_;
    QMetaObject::invokeMethod(previewContext_, [this, undistorter, job = std::move(job)]() mutable {
        try {
            job.preview->undistorted = undistortPreview(*job.preview, *undistorter, *job.optics);
        } catch (...) {
            // Publish the matched raw preview when correction fails.
        }
        job.preview->undistortionFailed = !job.preview->undistorted;
        QMetaObject::invokeMethod(this, [this, job = std::move(job)] {
            if (!shuttingDown_ && job.generation == previewGeneration_)
                emit previewAvailable(sourceId_, job.preview);
            previewBusy_ = false;
            dispatchPreview();
        }, Qt::QueuedConnection);
    }, Qt::QueuedConnection);
}

void VisionController::shutdown()
{
    if (shuttingDown_) return;
    shuttingDown_ = true;
    streaming_ = false;
    invalidate();
    describe(QStringLiteral("AprilTag: stopped"));
    worker_.quit(); // Allows an in-flight detector call to finish off the GUI thread.
    previewWorker_.quit();
}
} // namespace micro_robot
