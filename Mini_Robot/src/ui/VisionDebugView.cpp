#include "ui/VisionDebugView.hpp"
#include "app/VisionController.hpp"

#include <QApplication>
#include <QClipboard>
#include <QDialogButtonBox>
#include <QPushButton>
#include <QScrollBar>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFontMetricsF>
#include <QHideEvent>
#include <QHBoxLayout>
#include <QShowEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <limits>

namespace micro_robot {
namespace {
QString rejectionName(MarkerRejection value)
{
    switch (value) {
    case MarkerRejection::UnsupportedFamily: return QStringLiteral("unsupported family");
    case MarkerRejection::UnassignedId: return QStringLiteral("unassigned");
    case MarkerRejection::DuplicateRobot: return QStringLiteral("duplicate ID");
    case MarkerRejection::InvalidGeometry: return QStringLiteral("invalid geometry");
    }
    return QStringLiteral("rejected");
}
QString markerLabel(const MarkerDebugOverlay& marker)
{
    auto text = QStringLiteral("Tag %1").arg(marker.marker.id);
    if (marker.robotId) text += QStringLiteral(" · Robot %1").arg(marker.robotId->value());
    else if (marker.rejection) text += QStringLiteral(" · %1").arg(rejectionName(*marker.rejection));
    return text;
}
bool drawableFrame(const VisionDebugFramePtr& preview)
{
    return preview && preview->frame && preview->detections && isValidFrame(*preview->frame)
        && preview->frame->sequence == preview->detections->frameSequence
        && preview->frame->capturedAt == preview->detections->capturedAt
        && preview->frame->width == preview->detections->width
        && preview->frame->height == preview->detections->height
        && preview->frame->width <= static_cast<std::uint32_t>(std::numeric_limits<int>::max())
        && preview->frame->height <= static_cast<std::uint32_t>(std::numeric_limits<int>::max())
        && preview->frame->strideBytes <= static_cast<std::size_t>(std::numeric_limits<qsizetype>::max());
}
bool missesDisplayedMarker(const VisionDebugFrame& displayed, const VisionDebugFrame& latest, bool undistorted)
{
    if (!latest.detections->error.empty()
        || latest.inputGeneration != displayed.inputGeneration
        || latest.frame->width != displayed.frame->width || latest.frame->height != displayed.frame->height
        || latest.frame->capturedAt <= displayed.frame->capturedAt)
        return false;
    const auto& previousMarkers = undistorted ? displayed.undistorted->markers : displayed.markers;
    const auto& latestMarkers = undistorted ? latest.undistorted->markers : latest.markers;
    return std::any_of(previousMarkers.begin(), previousMarkers.end(), [&](const auto& marker) {
        return marker.geometry
            && std::none_of(latestMarkers.begin(), latestMarkers.end(), [&](const auto& current) {
                return current.marker.family == marker.marker.family
                    && current.marker.id == marker.marker.id && current.geometry;
            });
    });
}
void paintVisionMarkers(QPainter& painter, const VisionOverlay& view, const std::vector<MarkerDebugOverlay>& markers)
{
    const QFontMetricsF metrics(painter.font());
    std::vector<QRectF> labels;
    for (const auto& marker : markers) {
        QPolygonF polygon;
        bool finite = true;
        for (const auto& corner : marker.marker.corners) {
            if (!std::isfinite(corner.u) || !std::isfinite(corner.v)) { finite = false; break; }
            const auto mapped = view.imageToView({corner.u, corner.v});
            if (!std::isfinite(mapped.x()) || !std::isfinite(mapped.y())) { finite = false; break; }
            polygon << mapped;
        }
        if (!finite) continue; // Never pass malformed coordinates to QPainter.
        QRectF visualBounds = polygon.boundingRect();
        painter.save();
        painter.setClipRect(view.imageRect());
        painter.setPen(QPen(marker.robotId ? QColor{0, 255, 100} : QColor{255, 170, 0}, 2,
                            marker.robotId ? Qt::SolidLine : Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        painter.drawPolygon(polygon);
        if (marker.geometry) {
            const auto& geometry = *marker.geometry;
            const auto center = view.imageToView(geometry.center);
            painter.setPen(QPen(Qt::cyan, 2));
            painter.drawEllipse(center, 4, 4);
            const double length = geometry.minimumEdgePixels * 0.7;
            const double du = std::cos(geometry.imageHeading.value), dv = -std::sin(geometry.imageHeading.value);
            const auto tip = view.imageToView({geometry.center.u + du * length, geometry.center.v + dv * length});
            visualBounds = visualBounds.united(QRectF(center, tip).normalized().adjusted(-10, -10, 10, 10));
            const QPointF direction = tip - center;
            const double size = std::hypot(direction.x(), direction.y());
            if (size > 0) {
                const QPointF unit = direction / size, side{-unit.y(), unit.x()};
                painter.setPen(QPen(Qt::yellow, 2));
                painter.drawLine(center, tip);
                painter.drawLine(tip, tip - unit * 9 + side * 4);
                painter.drawLine(tip, tip - unit * 9 - side * 4);
            }
        }
        painter.restore();
        if (!visualBounds.intersects(QRectF(view.rect()))) continue;
        const QString text = markerLabel(marker);
        const double w = std::min(metrics.horizontalAdvance(text) + 10, static_cast<double>(view.width()));
        const double h = metrics.height() + 6;
        auto anchor = visualBounds.topLeft();
        QRectF label{std::clamp(anchor.x(), 0.0, std::max(0.0, view.width() - w)),
                     std::clamp(anchor.y() - h - 3, 0.0, std::max(0.0, view.height() - h)), w, h};
        // Presentation placement only: avoid covering a preceding ID when tags
        // share a row. The full identity/quality list is separately scrollable.
        for (std::size_t attempt = 0; attempt < labels.size() + 1; ++attempt) {
            if (std::none_of(labels.begin(), labels.end(), [&](const auto& other) { return other.intersects(label); })) break;
            label.moveTop(label.bottom() + 2 + h <= view.height() ? label.bottom() + 2 : 0);
        }
        labels.push_back(label);
        painter.fillRect(label, QColor{0, 0, 0, 220});
        painter.setPen(Qt::white);
        painter.drawText(label.adjusted(5, 0, -5, 0), Qt::AlignVCenter,
                         metrics.elidedText(text, Qt::ElideRight, label.width() - 10));
    }
}
}

VisionOverlay::VisionOverlay(QWidget* parent) : CameraImageView(parent)
{
    setObjectName(QStringLiteral("visionOverlay"));
    setMinimumSize(320, 200);
    setEmptyMessage(QStringLiteral("No current processed frame"));
    setPointPickingEnabled(true);
}

bool VisionOverlay::shouldHoldForMarkerDropout(const VisionDebugFramePtr& latest, bool undistorted) const
{
    if (!isVisible() || !markersVisible_ || !preview_ || !drawableFrame(latest)
        || undistorted != undistorted_ || (undistorted && !latest->undistorted)) return false;
    const auto now = MonotonicClock::now();
    return now >= preview_->frame->capturedAt
        && now - preview_->frame->capturedAt < CameraFrameTimeout - MarkerDropoutGrace
        && missesDisplayedMarker(*preview_, *latest, undistorted);
}

void VisionOverlay::present(VisionDebugFramePtr preview, bool undistorted)
{
    preview_ = drawableFrame(preview) ? std::move(preview) : VisionDebugFramePtr{};
    undistorted_ = undistorted && preview_ && preview_->undistorted.has_value();
    setFrame(undistorted_ ? preview_->undistorted->frame : preview_ ? preview_->frame : FramePtr{});
    update();
}

void VisionOverlay::mouseMoveEvent(QMouseEvent* event)
{
    CameraImageView::mouseMoveEvent(event);
    if (event->buttons().testFlag(Qt::LeftButton)) emit strokeMoved(event->position());
}

void VisionOverlay::mouseReleaseEvent(QMouseEvent* event)
{
    CameraImageView::mouseReleaseEvent(event);
    if (event->button() == Qt::LeftButton) emit strokeReleased(event->position());
}

void VisionOverlay::setTargetOverlay(std::optional<ImageCorner> point, QString label)
{
    if ((!targetOverlay_ && !point)
        || (targetOverlay_ && point && targetOverlay_->u == point->u && targetOverlay_->v == point->v
            && targetLabel_ == label)) return;
    targetOverlay_ = point;
    targetLabel_ = std::move(label);
    update();
}

void VisionOverlay::setPathOverlay(std::vector<ImagePoint> imagePoints)
{
    pathOverlay_ = std::move(imagePoints);
    pathStroke_.clear();
    update();
}

void VisionOverlay::appendPathStroke(ImagePoint imagePoint)
{
    pathStroke_.push_back(imagePoint);
    update();
}

void VisionOverlay::setPathOverlayVisible(bool visible)
{
    if (pathOverlayVisible_ == visible) return;
    pathOverlayVisible_ = visible;
    update();
}

QCheckBox* VisionOverlay::createMarkerToggle(QWidget* parent)
{
    auto* toggle = new QCheckBox(QStringLiteral("Show marker overlay"), parent);
    toggle->setObjectName(QStringLiteral("cameraMarkerOverlay"));
    toggle->setChecked(markersVisible_);
    connect(toggle, &QCheckBox::toggled, this, [this](bool visible) {
        markersVisible_ = visible;
        update();
    });
    return toggle;
}

void VisionOverlay::setObstacleOverlay(std::vector<ObstacleOverlayShape> shapes)
{
    obstacleOverlay_ = std::move(shapes);
    update();
}
QPointF VisionOverlay::imageToView(ImagePoint point) const
{
    return CameraImageView::imageToView({point.u, point.v});
}

void VisionOverlay::paintImageOverlay(QPainter& painter)
{
    if (!preview_) return;
    painter.setRenderHint(QPainter::Antialiasing);
    if (!obstacleOverlay_.empty()) {
        painter.save();
        painter.setClipRect(imageRect());
        for (const auto& shape : obstacleOverlay_) {
            QPolygonF outline;
            for (const auto& point : shape.outline) {
                if (!std::isfinite(point.u) || !std::isfinite(point.v)) continue;
                const auto mapped = imageToView(point);
                if (std::isfinite(mapped.x()) && std::isfinite(mapped.y())) outline << mapped;
            }
            const QColor edge = !shape.closed ? QColor{80, 200, 255}
                : shape.selected ? QColor{255, 200, 0} : QColor{255, 70, 40};
            painter.setPen(QPen(edge, shape.selected ? 3 : 2));
            if (shape.closed && outline.size() > 2) {
                painter.setBrush(QColor{255, 70, 40, 70});
                painter.drawPolygon(outline);
            } else {
                painter.setBrush(Qt::NoBrush);
                if (outline.size() > 1) painter.drawPolyline(outline);
                painter.setBrush(edge);
                for (const auto& point : outline) painter.drawEllipse(point, 3, 3);
            }
        }
        painter.restore();
    }
    if (pathOverlayVisible_ && !pathOverlay_.empty()) {
        painter.save();
        painter.setClipRect(imageRect());
        painter.setPen(QPen(QColor{255, 40, 220}, 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(QColor{255, 40, 220});
        const auto paintPath = [this, &painter](const std::vector<ImagePoint>& points, double markerRadius) {
            QPolygonF path;
            for (const auto& point : points) {
                if (!std::isfinite(point.u) || !std::isfinite(point.v)) continue;
                const auto mapped = imageToView(point);
                if (std::isfinite(mapped.x()) && std::isfinite(mapped.y())) path << mapped;
            }
            paintCameraPolyline(painter, path, markerRadius);
        };
        paintPath(pathOverlay_, 4);
        paintPath(pathStroke_, 0);
        painter.restore();
    }
    if (markersVisible_) paintVisionMarkers(painter, *this,
        undistorted_ ? preview_->undistorted->markers : preview_->markers);
    if (targetOverlay_) {
        painter.save();
        painter.setClipRect(imageRect());
        const auto center = CameraImageView::imageToView(*targetOverlay_);
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(Qt::black, 4));
        paintCameraPoint(painter, center, 7, targetLabel_, {11, -9});
        const QColor targetColor{255, 215, 72};
        painter.setPen(QPen(targetColor, 2));
        paintCameraPoint(painter, center, 7, targetLabel_, {11, -9});
        painter.setPen(Qt::NoPen);
        painter.setBrush(targetColor);
        painter.drawEllipse(center, 2.5, 2.5);
        painter.restore();
    }
}

VisionDebugDialog::VisionDebugDialog(VisionController& vision, QWidget* parent, QWidget* sidebar)
    : QDialog(parent), vision_(vision)
{
    if (sidebar) setWindowFlags(Qt::Widget);
    setObjectName(QStringLiteral("visionDebugDialog"));
    setWindowTitle(QStringLiteral("Vision debug — raw image coordinates"));
    setAttribute(Qt::WA_QuitOnClose, false);
    resize(900, 680);
    auto* layout = new QVBoxLayout(this);
    auto* options = sidebar ? new QVBoxLayout(sidebar) : layout;
    if (sidebar) options->setContentsMargins(0, 0, 0, 0);
    auto* legend = new QLabel(QStringLiteral("Green: assigned robot · orange dashed: rejected tag · cyan: center · yellow: front. "
        "Raw pixels (+u right, +v down); headings are provisional, not world poses. Compare feature toggles under identical commissioned conditions; rates are measurements, not acceptance."), this);
    legend->setWordWrap(true);
    options->addWidget(legend);
    auto* controls=new QFormLayout;
    auto* debug=new QCheckBox(QStringLiteral("Prepare debug overlays"),this); debug->setChecked(vision.debugEnabled());
    auto* logging=new QCheckBox(QStringLiteral("Per-frame debug logging calls"),this); logging->setChecked(vision.frameLoggingEnabled());
    controls->addRow(debug); controls->addRow(logging);
    connect(debug,&QCheckBox::toggled,&vision,&VisionController::setDebugEnabled);
    connect(logging,&QCheckBox::toggled,&vision,&VisionController::setFrameLoggingEnabled);
    auto* edge=new QDoubleSpinBox(this); edge->setObjectName("minimumEdgeGate"); edge->setRange(0,10000);
    edge->setValue(vision.qualityGates().minimumEdgePixels); edge->setSpecialValueText(QStringLiteral("Disabled"));
    auto* age=new QDoubleSpinBox(this); age->setObjectName("maximumAgeGate"); age->setRange(0,10000);
    age->setSpecialValueText(QStringLiteral("Disabled"));
    if(vision.qualityGates().maximumObservationAge) age->setValue(std::chrono::duration<double,std::milli>(*vision.qualityGates().maximumObservationAge).count());
    controls->addRow(QStringLiteral("Minimum shortest edge (px)"),edge);
    controls->addRow(QStringLiteral("Maximum observation age (ms)"),age);
    const auto gates=[&vision,edge,age] {
        auto g=vision.qualityGates(); g.minimumEdgePixels=edge->value();
        g.maximumObservationAge=age->value()>0?std::optional<Duration>{std::chrono::duration_cast<Duration>(std::chrono::duration<double,std::milli>{age->value()})}:std::nullopt;
        vision.setQualityGates(g);
    };
    connect(edge, &QDoubleSpinBox::editingFinished, this, gates);
    connect(age, &QDoubleSpinBox::editingFinished, this, gates);
    options->addLayout(controls);
    overlay_ = new VisionOverlay(this);
    overlay_->setPointPickingEnabled(false);
    auto* imageTools = new QHBoxLayout;
    imageTools->addWidget(overlay_->createControls(this), 1);
    auto* markers = overlay_->createMarkerToggle(this);
    connect(markers, &QCheckBox::toggled, this, [this](bool visible) {
        if (!visible) showLatestPreview();
    });
    imageTools->addWidget(markers);
    layout->addLayout(imageTools);
    layout->addWidget(overlay_, 1);
    connect(overlay_,&VisionOverlay::paintCompleted,&vision,&VisionController::recordOverlayPaint);
    diagnostics_ = new QPlainTextEdit(this);
    diagnostics_->setObjectName(QStringLiteral("visionDiagnostics"));
    diagnostics_->setReadOnly(true);
    diagnostics_->setMaximumHeight(170);
    options->addWidget(diagnostics_);
    auto* copy = new QPushButton(QStringLiteral("Copy snapshot"), this);
    connect(copy, &QPushButton::clicked, this, [this] {
        refreshDiagnostics();
        QApplication::clipboard()->setText(diagnostics_->toPlainText());
    });
    if (sidebar) {
        options->addWidget(copy);
    } else {
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
        buttons->addButton(copy, QDialogButtonBox::ActionRole);
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::close);
        layout->addWidget(buttons);
    }
    connect(&vision, &VisionController::previewAvailable, this,
        [this](const QString& source, VisionDebugFramePtr preview) { present(source, std::move(preview)); });
    connect(&vision,&VisionController::metricObservationsAvailable,this,[this](const QString&,MetricObservationBatchPtr batch) {
        if(batch && batch->provenance.inputGeneration!=vision_.inputGeneration()) return;
        metric_=std::move(batch);
    });
    diagnosticsTimer_.setInterval(DiagnosticsInterval);
    connect(&diagnosticsTimer_, &QTimer::timeout, this, &VisionDebugDialog::refreshDiagnostics);
    markerDropoutTimer_.setInterval(VisionOverlay::MarkerDropoutGrace);
    markerDropoutTimer_.setSingleShot(true);
    markerDropoutTimer_.setTimerType(Qt::PreciseTimer);
    connect(&markerDropoutTimer_, &QTimer::timeout, this, &VisionDebugDialog::showLatestPreview);
    present({}, {});
}
void VisionDebugDialog::present(const QString& sourceId, VisionDebugFramePtr preview)
{
    // A previous direct signal observer can invalidate the service and publish a
    // clear before this observer receives the outer (old) signal invocation.
    if (preview && preview->inputGeneration != vision_.inputGeneration()) return;
    const bool hadPreview = bool(preview_);
    const bool wasExpired = previewExpired_;
    const bool sameSource = sourceId_ == sourceId;
    sourceId_ = sourceId;
    previewExpired_ = false;
    preview_ = drawableFrame(preview) ? std::move(preview) : VisionDebugFramePtr{};
    const auto now = MonotonicClock::now();
    if (isVisible()) expirePreview(now);
    if (sameSource && overlay_->shouldHoldForMarkerDropout(preview_, false)) {
        // Hold both pixels and geometry. Later misses cannot extend the hold.
        if (!markerDropoutTimer_.isActive()) markerDropoutTimer_.start();
    } else {
        showLatestPreview();
    }
    if (hadPreview != bool(preview_) || wasExpired != previewExpired_) refreshDiagnostics();
}
void VisionDebugDialog::showEvent(QShowEvent* event)
{
    QDialog::showEvent(event);
    refreshDiagnostics(); // Recheck age before displaying a retained hidden preview.
    diagnosticsTimer_.start();
}
void VisionDebugDialog::hideEvent(QHideEvent* event)
{
    diagnosticsTimer_.stop();
    showLatestPreview();
    QDialog::hideEvent(event);
}

void VisionDebugDialog::showLatestPreview()
{
    markerDropoutTimer_.stop();
    overlay_->present(preview_);
}

bool VisionDebugDialog::expirePreview(Timestamp now)
{
    if (!preview_ || now - preview_->frame->capturedAt < CameraFrameTimeout) return false;
    preview_.reset();
    previewExpired_ = true;
    return true;
}

void VisionDebugDialog::refreshDiagnostics()
{
    if (!isVisible()) return;
    const auto diagnosticsStart=MonotonicClock::now();
    if (expirePreview(diagnosticsStart)) showLatestPreview();
    const auto report=vision_.localizationReport(diagnosticsStart);
    const auto number=[](std::optional<double> v) {return v?QString::number(*v,'f',2):QStringLiteral("unavailable");};
    const auto latency=[&](const QString& name,const LatencyDistribution& d) {
        return QStringLiteral("\n%1 ms p50/p95/p99: %2 / %3 / %4 (n=%5)").arg(name,number(d.p50Milliseconds),number(d.p95Milliseconds),number(d.p99Milliseconds)).arg(d.samples);
    };
    QString performance=QStringLiteral("\nInput receipt FPS %1 · frames %2 · pending replaced %3 · source sequence gaps %4 · invalid %5 · old/duplicate %6 · detector errors %7 · metric unavailable %8")
        .arg(number(report.inputFramesPerSecond)).arg(report.inputFrames).arg(report.pendingReplaced).arg(report.sequenceGaps)
        .arg(report.invalidFrames).arg(report.outOfOrder).arg(report.detectorErrors).arg(report.metricUnavailableFrames);
    performance+=latency("Queue",report.queue)+latency("Detection",report.detection)+latency("Metric conversion (includes enabled reference monitoring)",report.conversion)
        +latency("Debug preparation",report.debugPreparation)+latency("Logging calls",report.logging)+latency("Delivery/observers",report.delivery)
        +latency("World publication",report.publication)+latency("Receipt to output",report.receiptToOutput)+latency("Mapped exposure to output",report.exposureToOutput)
        +latency("Observation age at output",report.observationAge)+latency("Overlay paint CPU",report.overlayPaint)+latency("Diagnostics CPU",report.diagnostics)+latency("Instrumentation update CPU",report.instrumentation);
    performance+=QStringLiteral("\nExposure is unavailable without verified mapping/uncertainty. Upstream buffering/drops may be unknown. Rolling latency: last 256 samples; rates: last 5 s.\nMeasured/filtered at observation time; predicted-current pose/horizon/uncertainty unavailable. Sampling/age quality is a heuristic, not probability or mm covariance.");
    for(const auto& robot:report.robots) performance+=QStringLiteral("\nRobot %1 useful Hz %2 · accepted %3 · rejected %4 · missing frames %5 · observation age %6 ms")
        .arg(robot.id.value()).arg(number(robot.usefulUpdatesPerSecond)).arg(robot.accepted).arg(robot.rejected).arg(robot.missingFrames)
        .arg(number(robot.outputAge?std::optional<double>{std::chrono::duration<double,std::milli>(*robot.outputAge).count()}:std::nullopt))
        +QStringLiteral(" · last rejection: ")+QString::fromStdString(robot.lastRejection);
    if(metric_) {
        if(!metric_->error.empty()) performance+=QStringLiteral("\nMetric error: ")+QString::fromStdString(metric_->error);
        for(const auto& d:metric_->diagnostics) performance+=QStringLiteral("\nTag %1 · sampling %2 px · %3").arg(d.markerId).arg(number(d.minimumEdgePixels)).arg(QString::fromUtf8(measurementRejectionName(d.reason)));
    }
    const auto updateText = [&](const QString& text) {
        auto* scroll = diagnostics_->verticalScrollBar();
        const auto position = scroll->value();
        diagnostics_->setPlainText(text + performance);
        scroll->setValue(position);
        vision_.recordDiagnostics(MonotonicClock::now() - diagnosticsStart);
    };
    if (!preview_) {
        updateText(previewExpired_ ? QStringLiteral("Preview expired: no current processed frame")
                                   : QStringLiteral("No current processed frame"));
        return;
    }
    const auto& detections = *preview_->detections;
    const auto age = std::max(Duration::zero(), diagnosticsStart - preview_->frame->capturedAt);
    QString text = QStringLiteral("Source %1 · frame %2 · %3 × %4 raw pixels\nObservation age %5 ms · detector %6 ms · output FPS %7")
        .arg(sourceId_).arg(detections.frameSequence).arg(detections.width).arg(detections.height)
        .arg(std::chrono::duration<double, std::milli>(age).count(), 0, 'f', 1)
        .arg(std::chrono::duration<double, std::milli>(detections.processingTime).count(), 0, 'f', 2)
        .arg(preview_->outputFramesPerSecond ? QString::number(*preview_->outputFramesPerSecond, 'f', 1) : QStringLiteral("n/a"));
    if (const auto displayed = overlay_->preview(); displayed && displayed != preview_)
        text += QStringLiteral("\nShowing matched frame %1 during a brief marker detection gap.").arg(displayed->frame->sequence);
    text+=QStringLiteral("\nTime source: %1 · upstream buffering %2 · exposure uncertainty %3 ms")
        .arg(QString::fromUtf8(observationTimeSourceName(preview_->frame->timing.observationSource)))
        .arg(preview_->frame->timing.upstreamBufferingKnown?QStringLiteral("documented by source"):QStringLiteral("unknown"))
        .arg(number(hasMappedExposure(preview_->frame->timing)?std::optional<double>{std::chrono::duration<double,std::milli>(*preview_->frame->timing.exposureUncertainty).count()}:std::nullopt));
    if (!detections.error.empty()) text += QStringLiteral("\nDetector error: ") + QString::fromStdString(detections.error);
    for (const auto& marker : preview_->markers) {
        text += '\n' + markerLabel(marker);
        if (marker.geometry) text += QStringLiteral(" · min edge %1 px").arg(marker.geometry->minimumEdgePixels, 0, 'f', 1);
        text += QStringLiteral(" · margin %1").arg(marker.marker.decisionMargin
            ? QString::number(*marker.marker.decisionMargin, 'f', 1) : QStringLiteral("unavailable"));
    }
    updateText(text);
}
} // namespace micro_robot
