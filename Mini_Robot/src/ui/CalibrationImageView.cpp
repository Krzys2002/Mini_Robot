#include "ui/CalibrationImageView.hpp"
#include "ui/WorkspaceDialog.hpp"
#include <QShortcut>

#include <QDialog>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHideEvent>
#include <QVBoxLayout>
#include <QImage>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QSignalBlocker>
#include <QPushButton>
#include <QResizeEvent>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <limits>

namespace micro_robot {

CameraImageView::CameraImageView(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(320, 180);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setAccessibleName(QStringLiteral("Camera image"));
}

QWidget* CameraImageView::createControls(QWidget* parent, bool includeFlip, const QString& namePrefix)
{
    auto* controls = new QWidget(parent);
    auto* layout = new QGridLayout(controls);
    layout->setContentsMargins(0, 0, 0, 0);
    const auto button = [controls, layout, &namePrefix](int row, int column, const char* name, const char* text,
                                         const char* tooltip, bool checkable = false) {
        auto* control = new QPushButton(text, controls);
        control->setObjectName(namePrefix + QString::fromLatin1(name));
        control->setToolTip(tooltip);
        control->setCheckable(checkable);
        control->setAutoDefault(false);
        layout->addWidget(control, row, column);
        return control;
    };
    auto* zoomIn = button(0, 0, "ZoomIn", "Zoom in", "Zoom about the centre. Use the wheel to zoom about the cursor.");
    auto* zoomOut = button(0, 1, "ZoomOut", "Zoom out", "Zoom about the centre. Use the wheel to zoom about the cursor.");
    auto* fit = button(0, 2, "Fit", "Fit image", "Fit the image and centre it.");
    auto* pan = button(1, 0, "Pan", "Pan image",
                       "Drag to move the image. Middle drag always pans.", true);
    connect(zoomIn, &QPushButton::clicked, this, [this] { setZoom(zoom_ * ZoomStep, QRectF(rect()).center()); });
    connect(zoomOut, &QPushButton::clicked, this, [this] { setZoom(zoom_ / ZoomStep, QRectF(rect()).center()); });
    connect(fit, &QPushButton::clicked, this, &CameraImageView::fitImage);
    pan->setChecked(panMode_);
    connect(pan, &QPushButton::toggled, this, [this](bool active) {
        panMode_ = active;
        updateCursor();
    });
    if (includeFlip) {
        auto* horizontal = button(1, 1, "FlipHorizontal", "Flip horizontal", "Mirror the displayed image left to right.", true);
        auto* vertical = button(1, 2, "FlipVertical", "Flip vertical", "Mirror the displayed image top to bottom.", true);
        horizontal->setChecked(horizontalFlip_);
        vertical->setChecked(verticalFlip_);
        connect(horizontal, &QPushButton::toggled, this, [this](bool active) {
            horizontalFlip_ = active;
            pan_.setX(-pan_.x());
            update();
        });
        connect(vertical, &QPushButton::toggled, this, [this](bool active) {
            verticalFlip_ = active;
            pan_.setY(-pan_.y());
            update();
        });
    }
    controls->setEnabled(hasImage());
    connect(this, &CameraImageView::frameAvailabilityChanged, controls, &QWidget::setEnabled);
    return controls;
}

void CameraImageView::setFrame(FramePtr frame)
{
    if (frame && (!isValidFrame(*frame)
        || frame->width > static_cast<unsigned>(std::numeric_limits<int>::max())
        || frame->height > static_cast<unsigned>(std::numeric_limits<int>::max())
        || frame->strideBytes > static_cast<std::size_t>(std::numeric_limits<qsizetype>::max())))
        frame.reset();
    if (frame == frame_ && image_.isNull()) return;
    const auto oldSize = imageSize();
    frame_ = std::move(frame);
    image_ = {};
    imageChanged(oldSize);
}

void CameraImageView::setImage(QImage image)
{
    const auto oldSize = imageSize();
    frame_.reset();
    image_ = std::move(image);
    imageChanged(oldSize);
}

void CameraImageView::imageChanged(QSize oldSize)
{
    const auto newSize = imageSize();
    if (newSize != oldSize) {
        region_ = {};
        dragButton_ = Qt::NoButton;
        fitImage();
    }
    updateCursor();
    if (oldSize.isEmpty() != newSize.isEmpty()) emit frameAvailabilityChanged(hasImage());
    update();
}

void CameraImageView::setImageRegion(QRectF nativeEdges)
{
    const auto region = nativeEdges.intersected(QRectF(QPointF{}, imageSize()));
    if (region_ == region) return;
    region_ = region;
    fitImage();
}

void CameraImageView::setEmptyMessage(QString message)
{
    if (emptyMessage_ == message) return;
    emptyMessage_ = std::move(message);
    update();
}

void CameraImageView::setImageAppearance(QColor background, bool smooth)
{
    background_ = std::move(background);
    smooth_ = smooth;
    update();
}

void CameraImageView::setPointPickingEnabled(bool enabled)
{
    pointPickingEnabled_ = enabled;
    updateCursor();
}

QSize CameraImageView::imageSize() const
{
    return frame_ ? QSize{static_cast<int>(frame_->width), static_cast<int>(frame_->height)} : image_.size();
}

bool CameraImageView::hasImage() const
{
    return !imageSize().isEmpty();
}

QRectF CameraImageView::imageRegion() const
{
    return region_.isEmpty() ? QRectF{QPointF{}, imageSize()} : region_;
}

QSizeF CameraImageView::scaledImageSize() const
{
    return hasImage() ? imageRegion().size().scaled(size(), Qt::KeepAspectRatio) * zoom_ : QSizeF{};
}

QTransform CameraImageView::imageTransform() const
{
    const auto region = imageRegion();
    if (region.isEmpty()) return {};
    const QSizeF scaled = scaledImageSize();
    const QPointF centre = QRectF(rect()).center() + pan_;
    const auto scaleX = (horizontalFlip_ ? -1 : 1) * scaled.width() / region.width();
    const auto scaleY = (verticalFlip_ ? -1 : 1) * scaled.height() / region.height();
    return QTransform{scaleX, 0, 0, scaleY,
                      centre.x() - scaleX * region.center().x(), centre.y() - scaleY * region.center().y()};
}

QRectF CameraImageView::imageRect() const
{
    return hasImage() ? imageTransform().mapRect(imageRegion()) : QRectF{};
}

QPointF CameraImageView::imageToView(ImageCorner point) const
{
    return hasImage() ? imageTransform().map(QPointF{point.u + 0.5, point.v + 0.5}) : QPointF{};
}

std::optional<ImageCorner> CameraImageView::imagePointAt(QPointF position) const
{
    if (!hasImage() || !QRectF(rect()).contains(position)) return {};
    bool invertible = false;
    const QPointF edges = imageTransform().inverted(&invertible).map(position);
    if (!invertible || !imageRegion().contains(edges)) return {};
    const QPointF native = edges - QPointF{0.5, 0.5};
    const QSize dimensions = imageSize();
    const double tolerance = PixelPickRoundoffUlps * std::numeric_limits<double>::epsilon()
        * std::max(dimensions.width(), dimensions.height());
    const double lastU = dimensions.width() - 1;
    const double lastV = dimensions.height() - 1;
    if (!std::isfinite(native.x()) || !std::isfinite(native.y()) || native.x() < -tolerance
        || native.x() > lastU + tolerance || native.y() < -tolerance || native.y() > lastV + tolerance) return {};
    return ImageCorner{std::clamp(native.x(), 0.0, lastU), std::clamp(native.y(), 0.0, lastV)};
}

void CameraImageView::setZoom(double zoom, QPointF anchor)
{
    if (!hasImage()) return;
    const double next = std::clamp(zoom, MinimumZoom, MaximumZoom);
    if (next == zoom_) return;
    const QPointF centre = QRectF(rect()).center();
    pan_ = (pan_ + centre - anchor) * (next / zoom_) - centre + anchor;
    zoom_ = next;
    constrainPan();
    update();
}

void CameraImageView::fitImage()
{
    zoom_ = MinimumZoom;
    pan_ = {};
    update();
}

void CameraImageView::constrainPan()
{
    const QSizeF scaled = scaledImageSize();
    const double horizontal = std::max(0.0, (scaled.width() - width()) / 2);
    const double vertical = std::max(0.0, (scaled.height() - height()) / 2);
    pan_.setX(std::clamp(pan_.x(), -horizontal, horizontal));
    pan_.setY(std::clamp(pan_.y(), -vertical, vertical));
}

void CameraImageView::updateCursor()
{
    if (!hasImage()) unsetCursor();
    else if (dragButton_ != Qt::NoButton) setCursor(Qt::ClosedHandCursor);
    else if (panMode_) setCursor(Qt::OpenHandCursor);
    else if (pointPickingEnabled_) setCursor(Qt::CrossCursor);
    else unsetCursor();
}

void CameraImageView::mousePressEvent(QMouseEvent* event)
{
    if (!isEnabled() || !hasImage() || dragButton_ != Qt::NoButton) return;
    if (event->button() == Qt::MiddleButton || (panMode_ && event->button() == Qt::LeftButton)) {
        dragButton_ = event->button();
        lastDragPosition_ = event->position();
        updateCursor();
        return;
    }
    if (event->button() != Qt::LeftButton || !pointPickingEnabled_) return;
    if (const auto point = imagePointAt(event->position())) emit imagePicked(point->u, point->v);
}

void CameraImageView::mouseMoveEvent(QMouseEvent* event)
{
    if (dragButton_ == Qt::NoButton) return;
    if (!event->buttons().testFlag(dragButton_)) {
        dragButton_ = Qt::NoButton;
        updateCursor();
        return;
    }
    pan_ += event->position() - lastDragPosition_;
    lastDragPosition_ = event->position();
    constrainPan();
    update();
}

void CameraImageView::mouseReleaseEvent(QMouseEvent* event)
{
    if (dragButton_ == Qt::NoButton || event->button() != dragButton_) return;
    dragButton_ = Qt::NoButton;
    updateCursor();
}

void CameraImageView::wheelEvent(QWheelEvent* event)
{
    const double steps = event->pixelDelta().isNull()
        ? event->angleDelta().y() / WheelUnitsPerStep
        : event->pixelDelta().y() / TrackpadPixelsPerStep;
    if (!hasImage() || steps == 0) {
        event->ignore();
        return;
    }
    setZoom(zoom_ * std::pow(ZoomStep, steps), event->position());
    event->accept();
}

void CameraImageView::resizeEvent(QResizeEvent* event)
{
    if (hasImage() && !event->oldSize().isEmpty() && !event->size().isEmpty()) {
        const auto native = imageRegion().size();
        const double previousWidth = native.scaled(event->oldSize(), Qt::KeepAspectRatio).width();
        pan_ *= native.scaled(event->size(), Qt::KeepAspectRatio).width() / previousWidth;
    }
    constrainPan();
    QWidget::resizeEvent(event);
}

void CameraImageView::paintEvent(QPaintEvent*)
{
    const auto paintStart = MonotonicClock::now();
    QPainter painter(this);
    painter.fillRect(rect(), background_);
    if (!hasImage()) {
        painter.setPen(Qt::white);
        painter.drawText(rect(), Qt::AlignCenter, emptyMessage_);
        return;
    }
    QImage image = image_;
    if (frame_) {
        const auto format = frame_->pixelFormat == PixelFormat::Rgb8 ? QImage::Format_RGB888
            : frame_->pixelFormat == PixelFormat::Rgba8 ? QImage::Format_RGBA8888 : QImage::Format_Grayscale8;
        image = QImage(reinterpret_cast<const uchar*>(frame_->pixels->data()),
            static_cast<int>(frame_->width), static_cast<int>(frame_->height),
            static_cast<qsizetype>(frame_->strideBytes), format);
    }
    const auto region = imageRegion();
    painter.save();
    painter.setWorldTransform(imageTransform());
    painter.setRenderHint(QPainter::SmoothPixmapTransform, smooth_);
    painter.drawImage(region, image, region);
    painter.restore();
    paintImageOverlay(painter);
    painter.end();
    emit paintCompleted(MonotonicClock::now() - paintStart);
}

void paintCameraPoint(QPainter& painter, QPointF position, double radius, const QString& label, QPointF labelOffset)
{
    if (!std::isfinite(position.x()) || !std::isfinite(position.y())) return;
    painter.drawEllipse(position, radius, radius);
    if (!label.isEmpty()) painter.drawText(position + labelOffset, label);
}

void paintCameraPolyline(QPainter& painter, const QPolygonF& path, double pointRadius)
{
    if (path.size() > 1) painter.drawPolyline(path);
    if (pointRadius > 0)
        for (const auto& point : path) paintCameraPoint(painter, point, pointRadius);
}

CameraFrameModeControl::CameraFrameModeControl(QWidget* parent)
    : QCheckBox(QStringLiteral("Undistorted preview"), parent)
{
    setEnabled(false);
}

void CameraFrameModeControl::setModeState(bool available, bool undistorted)
{
    const QSignalBlocker blocker(this);
    setEnabled(available);
    setChecked(available && undistorted);
}

WorkspaceImageView::WorkspaceImageView(QWidget* parent) : CameraImageView(parent)
{
    setObjectName(QStringLiteral("workspaceImage"));
    setAccessibleName(QStringLiteral("Calibration image"));
    setEmptyMessage(QStringLiteral("Freeze a compatible undistorted frame to select points"));
    setPointPickingEnabled(true);
    connect(this, &CameraImageView::imagePicked, this, [this](double u, double v) {
        if (clicked) clicked({u, v});
    });
}

void WorkspaceImageView::paintImageOverlay(QPainter& painter)
{
    const auto at = [this](ImageCorner point) { return imageToView(point); };
    painter.setPen(QPen(Qt::cyan, 2));
    for (std::size_t i = 0; i < corners.size(); ++i) {
        paintCameraPoint(painter, at(corners[i]), 4, QStringLiteral("C%1").arg(i + 1));
        if (i) painter.drawLine(at(corners[i-1]), at(corners[i]));
    }
    if (corners.size() == WorkspaceCornerCount) {
        painter.drawLine(at(corners.back()), at(corners.front()));
        painter.drawText((at(corners[0])+at(corners[1]))/2, "+X");
        painter.drawText((at(corners[0])+at(corners[3]))/2, "+Y");
        // Arrows point along the selected physical edges, independent of screen orientation.
        for (std::size_t i : {std::size_t{1}, std::size_t{3}}) {
            const auto start = at(corners[0]), end = at(corners[i]);
            const auto delta = end-start;
            const auto tip = start + delta*0.4;
            const double length = std::hypot(delta.x(), delta.y());
            if (length > 0) {
                const QPointF direction = delta / length, normal{-direction.y(), direction.x()};
                painter.drawLine(start, tip);
                painter.drawLine(tip, tip-direction*10+normal*5);
                painter.drawLine(tip, tip-direction*10-normal*5);
            }
        }
    }
    int index = 0;
    for (const auto& [p, check] : markers) {
        ++index;
        if (!std::isfinite(p.u) || !std::isfinite(p.v)) continue;
        painter.setPen(QPen(check ? Qt::yellow : Qt::green, 2));
        const auto label = index <= MaximumWorkspaceOverlayReferenceLabels ? QString::number(index) : QString{};
        paintCameraPoint(painter, at(p), 4, label, {6, 12});
    }
    if (board.size() == BoardColumns * BoardRows) {
        painter.setPen(QPen(Qt::cyan, 2));
        for (std::size_t i = 0; i < board.size(); ++i) {
            painter.drawEllipse(at(board[i]), 3, 3);
            if (i == 0 || i == boardAnchor || i + 1 == board.size() || i + 1 == BoardColumns
                || i == board.size() - BoardColumns)
                painter.drawText(at(board[i]) + QPointF(4, -4), QStringLiteral("B%1").arg(i));
        }
        if (boardAnchor < board.size()) {
            const auto anchor = at(board[boardAnchor]);
            painter.setPen(QPen(Qt::magenta, 2));
            painter.drawEllipse(anchor, 7, 7);
            painter.drawText(anchor + QPointF(8, 8), "Anchor");
            const bool lastColumn = boardAnchor % BoardColumns == BoardColumns - 1;
            const bool lastRow = boardAnchor / BoardColumns == BoardRows - 1;
            const auto axis = [&](std::size_t other, bool reverse, const char* label) {
                const auto delta = at(board[other]) - anchor;
                const auto tip = anchor + delta * (reverse ? -2 : 2);
                painter.drawLine(anchor, tip);
                painter.drawText(tip, label);
            };
            axis(lastColumn ? boardAnchor - 1 : boardAnchor + 1, lastColumn, "+cols");
            axis(lastRow ? boardAnchor - BoardColumns : boardAnchor + BoardColumns, lastRow, "+rows");
        }
    }
    if (origin) {
        painter.setPen(QPen(Qt::magenta, 2));
        painter.drawEllipse(at(*origin), 6, 6);
        painter.drawText(at(*origin)+QPointF(8,0), "(0,0)");
    }

}

WorkspaceImageEditor::WorkspaceImageEditor(QWidget* parent) : QWidget(parent)
{
    setObjectName(QStringLiteral("workspaceImageEditor"));
    layout_ = new QVBoxLayout(this);
    layout_->setContentsMargins(0, 0, 0, 0);
    panel_ = new QWidget(this);
    auto* panelLayout = new QVBoxLayout(panel_);
    panelLayout->setContentsMargins(0, 0, 0, 0);
    auto* tools = new QVBoxLayout;
    canvas_ = new WorkspaceImageView(panel_);
    tools->addWidget(canvas_->createControls(panel_));
    fullScreenButton_ = new QPushButton(QStringLiteral("Full screen"), panel_);
    fullScreenButton_->setObjectName(QStringLiteral("workspaceImageFullScreen"));
    fullScreenButton_->setToolTip(QStringLiteral("Open the editor full screen. Press Esc to return."));
    fullScreenButton_->setAutoDefault(false);
    fullScreenButton_->setEnabled(false);
    tools->addWidget(fullScreenButton_, 0, Qt::AlignLeft);
    panelLayout->addLayout(tools);
    panelLayout->addWidget(canvas_, 1);
    layout_->addWidget(panel_);
    connect(fullScreenButton_, &QPushButton::clicked, this, &WorkspaceImageEditor::toggleFullScreen);
    connect(canvas_, &WorkspaceImageView::frameAvailabilityChanged, this, [this](bool available) {
        hasFrame_ = available;
        fullScreenButton_->setEnabled(available || fullScreen_ || expanded_);
    });
    restoreShortcut_ = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    restoreShortcut_->setContext(Qt::WidgetWithChildrenShortcut);
    restoreShortcut_->setEnabled(false);
    connect(restoreShortcut_, &QShortcut::activated, this, [this] { setExpanded(false); });
}

void WorkspaceImageEditor::toggleFullScreen()
{
    if (expand_ && usesSingleWindowWorkspace(this)) {
        if (hasFrame_ || expanded_) setExpanded(!expanded_);
        return;
    }
    if (fullScreen_) {
        fullScreen_->reject();
        return;
    }
    if (!hasFrame_) return;

    auto* dialog = new QDialog(this);
    fullScreen_ = dialog;
    dialog->setObjectName(QStringLiteral("workspaceImageFullScreenWindow"));
    dialog->setWindowTitle(QStringLiteral("Calibration image editor"));
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setAttribute(Qt::WA_QuitOnClose, false);
    dialog->setWindowModality(Qt::WindowModal);
    auto* fullScreenLayout = new QVBoxLayout(dialog);
    fullScreenLayout->addWidget(panel_);
    fullScreenButton_->setText(QStringLiteral("Exit full screen"));
    connect(dialog, &QDialog::finished, this, [this] {
        layout_->addWidget(panel_);
        panel_->show();
        fullScreen_.clear();
        fullScreenButton_->setText(QStringLiteral("Full screen"));
        fullScreenButton_->setEnabled(hasFrame_);
    });
    dialog->showFullScreen();
}

void WorkspaceImageEditor::setExpanded(bool expanded)
{
    if (expanded == expanded_) return;
    expanded_ = expanded;
    expand_(expanded_);
    fullScreenButton_->setText(expanded_ ? QStringLiteral("Restore controls") : QStringLiteral("Expand preview"));
    fullScreenButton_->setEnabled(hasFrame_ || expanded_);
    restoreShortcut_->setEnabled(expanded_);
    if (expanded_) fullScreenButton_->setFocus(Qt::OtherFocusReason);
}

void WorkspaceImageEditor::showEvent(QShowEvent* event)
{
    QWidget::showEvent(event);
    if (expand_ && usesSingleWindowWorkspace(this)) {
        fullScreenButton_->setText(QStringLiteral("Expand preview"));
        fullScreenButton_->setToolTip(QStringLiteral("Expand the preview within this window. Press Esc to restore the controls."));
    }
}

void WorkspaceImageEditor::hideEvent(QHideEvent* event)
{
    if (expanded_) setExpanded(false);
    if (fullScreen_) fullScreen_->reject();
    QWidget::hideEvent(event);
}

#ifdef MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW
void WorkspaceImageEditor::addSampleReset(std::function<void()> reset)
{
    auto* button = new QPushButton(QStringLiteral("Clear sample points"), panel_);
    button->setObjectName(QStringLiteral("workspaceImageSampleReset"));
    button->setAutoDefault(false);
    panel_->layout()->addWidget(button);
    connect(button, &QPushButton::clicked, this, std::move(reset));
}
#endif


} // namespace micro_robot
