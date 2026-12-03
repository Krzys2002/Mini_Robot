#include "ui/VisualControlPanel.hpp"
#include "app/LiveVisualController.hpp"
#include "ui/VisionDebugView.hpp"
#include <QDialog>
#include <QDoubleValidator>
#include <QEvent>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QResizeEvent>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <cmath>

namespace micro_robot {
VisualControlPanel::VisualControlPanel(LiveVisualController& control, QWidget* parent)
    : QWidget(parent), control_(control)
{
    auto* layout = new QVBoxLayout(this);
    auto* group = new QGroupBox(QStringLiteral("Visual goal control — selected robot"), this);
    auto* form = new QFormLayout(group);
    auto* previewHost = new QWidget(group);
    previewLayout_ = new QVBoxLayout(previewHost);
    previewLayout_->setContentsMargins(0, 0, 0, 0);
    previewPanel_ = new QWidget(previewHost);
    auto* previewContent = new QVBoxLayout(previewPanel_);
    previewContent->setContentsMargins(0, 0, 0, 0);
    previewLayout_->addWidget(previewPanel_);
    form->addRow(previewHost);
    view_ = new VisionOverlay(previewPanel_);
    view_->setFixedHeight(EmptyPreviewHeight);
    previewInstruction_ = new QLabel(QStringLiteral("Calibrated view — click a target"), previewPanel_);
    previewInstruction_->setObjectName(QStringLiteral("visualPreviewInstruction"));
    previewInstruction_->setWordWrap(true);
    previewContent->addWidget(previewInstruction_);
    auto* imageTools = new QHBoxLayout;
    imageTools->addWidget(view_->createControls(previewPanel_, false), 1);
    imageTools->addWidget(view_->createMarkerToggle(previewPanel_));
    fullScreenButton_ = new QPushButton(QStringLiteral("Full screen"), previewPanel_);
    fullScreenButton_->setObjectName(QStringLiteral("controlPreviewFullScreen"));
    fullScreenButton_->setToolTip(QStringLiteral("Enlarge the preview and path controls. Press Esc to return."));
    fullScreenButton_->setAutoDefault(false);
    imageTools->addWidget(fullScreenButton_);
    connect(fullScreenButton_, &QPushButton::clicked, this, &VisualControlPanel::toggleFullScreen);
    previewContent->addLayout(imageTools);
    previewContent->addWidget(view_, 1);
    auto* pathButtons = new QHBoxLayout;
    pathBeginButton_ = new QPushButton(QStringLiteral("Draw path"), group);
    pathBeginButton_->setObjectName(QStringLiteral("pathEditorBegin"));
    pathUndoButton_ = new QPushButton(QStringLiteral("Undo waypoint"), group);
    pathUndoButton_->setObjectName(QStringLiteral("pathEditorUndo")); pathUndoButton_->setEnabled(false);
    pathClearButton_ = new QPushButton(QStringLiteral("Clear path"), group);
    pathClearButton_->setObjectName(QStringLiteral("pathEditorClear")); pathClearButton_->setEnabled(false);
    pathFinishButton_ = new QPushButton(QStringLiteral("Finish path"), group);
    pathFinishButton_->setObjectName(QStringLiteral("pathEditorFinish")); pathFinishButton_->setEnabled(false);
    pathCancelButton_ = new QPushButton(QStringLiteral("Cancel drawing"), group);
    pathCancelButton_->setObjectName(QStringLiteral("pathEditorCancel")); pathCancelButton_->setEnabled(false);
    pathButtons->addWidget(pathBeginButton_); pathButtons->addWidget(pathUndoButton_); pathButtons->addWidget(pathClearButton_);
    pathButtons->addWidget(pathFinishButton_); pathButtons->addWidget(pathCancelButton_);
    previewContent->addLayout(pathButtons);
    const auto field = [group](const char* name) {
        auto* edit = new QLineEdit(QStringLiteral("0"), group);
        edit->setObjectName(QString::fromLatin1(name));
        auto* validator = new QDoubleValidator(edit);
        validator->setLocale(QLocale::c());
        edit->setValidator(validator);
        return edit;
    };
    auto* x = field("visualTargetX"); auto* y = field("visualTargetY"); auto* h = field("visualTargetHeading");
    form->addRow(QStringLiteral("Target X (m)"), x);
    form->addRow(QStringLiteral("Target Y (m)"), y);
    form->addRow(QStringLiteral("Heading (rad, CCW)"), h);
    auto* buttons = new QHBoxLayout;
    auto* apply = new QPushButton(QStringLiteral("Apply target"), group);
    apply->setObjectName(QStringLiteral("applyVisualTarget"));
    startButton_ = new QPushButton(QStringLiteral("Start visual control"), group);
    startButton_->setObjectName(QStringLiteral("startVisualControl")); startButton_->setEnabled(false);
    auto* pause = new QPushButton(QStringLiteral("Pause"), group);
    pause->setObjectName(QStringLiteral("pauseVisualControl")); pause->setEnabled(false);
    auto* cancel = new QPushButton(QStringLiteral("Cancel target"), group);
    cancel->setObjectName(QStringLiteral("cancelVisualControl")); cancel->setEnabled(false);
    auto* acknowledge = new QPushButton(QStringLiteral("Acknowledge controller fault"), group);
    acknowledge->setObjectName(QStringLiteral("acknowledgeVisualFault")); acknowledge->setEnabled(false);
    buttons->addWidget(apply); buttons->addWidget(startButton_); buttons->addWidget(pause);
    buttons->addWidget(cancel); buttons->addWidget(acknowledge); form->addRow(buttons);
    auto* status = new QLabel(control.description(), group);
    status->setObjectName(QStringLiteral("visualControlStatus")); status->setWordWrap(true); status->setTextFormat(Qt::PlainText);
    form->addRow(status);
    layout->addWidget(group);
    connect(apply, &QPushButton::clicked, this, [&control, x, y, h] {
        bool okX{}, okY{}, okH{};
        const double px = QLocale::c().toDouble(x->text(), &okX), py = QLocale::c().toDouble(y->text(), &okY),
            heading = QLocale::c().toDouble(h->text(), &okH);
        if (okX && okY && okH) (void)control.setTarget(px, py, heading);
    });
    connect(startButton_, &QPushButton::clicked, &control, [&control] { (void)control.start(); });
    connect(acknowledge, &QPushButton::clicked, &control, [&control] { (void)control.acknowledgeControllerFault(); });
    connect(pause, &QPushButton::clicked, &control, &LiveVisualController::pause);
    connect(cancel, &QPushButton::clicked, this, [&control, x, y] {
        control.cancel();
        x->setText(QStringLiteral("0"));
        y->setText(QStringLiteral("0"));
    });
    const auto updatePathButtons = [this] {
        invalidatePathScopeIfChanged();
        refreshPathControls();
    };
    connect(pathBeginButton_, &QPushButton::clicked, this, [this, updatePathButtons] {
        (void)beginPathEditing(); updatePathButtons();
    });
    connect(pathUndoButton_, &QPushButton::clicked, this, [this, updatePathButtons] {
        (void)undoPathPoint(); updatePathButtons();
    });
    connect(pathClearButton_, &QPushButton::clicked, this, [this, updatePathButtons] {
        clearPath(); updatePathButtons();
    });
    connect(pathFinishButton_, &QPushButton::clicked, this, [this, updatePathButtons] {
        (void)finishPathEditing(); updatePathButtons();
    });
    connect(pathCancelButton_, &QPushButton::clicked, this, [this, updatePathButtons] {
        cancelPathEditing(); updatePathButtons();
    });
    connect(&control, &LiveVisualController::actionsChanged, this,
        [this, updatePathButtons](bool canStart, bool) { controlCanStart_ = canStart; updatePathButtons(); });
    connect(view_, &VisionOverlay::imagePicked, this, [this, x, y, h, updatePathButtons](double u, double v) {
        const auto preview = view_->preview();
        if (!preview) return;
        if (pathEditing_) {
            invalidatePathScopeIfChanged();
            if (!pathEditing_) return;
            const auto bounds = control_.workspaceBounds();
            const auto world = mapPathPoint(u, v);
            stroke_.clear();
            if (bounds && world && draftPath_.append(*world, *bounds)) stroke_.push_back(*world);
            refreshPathOverlay();
            if (!stroke_.empty()) view_->appendPathStroke({u, v});
            updatePathButtons();
            return;
        }
        bool okHeading{};
        const double heading = QLocale::c().toDouble(h->text(), &okHeading);
        if (!okHeading) return;
        const auto& frame = *preview->frame;
        if (control_.setTargetFromImage(previewSource_, frame.width, frame.height,
            u, v, heading, frame.capturedAt, previewWorkspaceRevision_)) {
            const auto target = control_.targetPose();
            if (target) {
                x->setText(QString::number(target->x.value, 'g', 8));
                y->setText(QString::number(target->y.value, 'g', 8));
            }
        }
    });
    connect(view_, &VisionOverlay::strokeMoved, this, &VisualControlPanel::sampleStroke);
    connect(view_, &VisionOverlay::strokeReleased, this, [this](QPointF position) {
        sampleStroke(position);
        finishStroke();
    });
    connect(&control, &LiveVisualController::descriptionChanged, status, &QLabel::setText);
    connect(&control, &LiveVisualController::actionsChanged, this, [this, pause, apply, x, y, h](bool, bool canStop) {
        if (canStop && fullScreen_) fullScreen_->reject();
        pause->setEnabled(canStop);
        for (QWidget* widget : std::array<QWidget*, 5>{apply, x, y, h, view_}) widget->setEnabled(!canStop);
    });
    connect(&control, &LiveVisualController::targetAvailabilityChanged, cancel, &QPushButton::setEnabled);
    connect(&control, &LiveVisualController::controllerFaultAcknowledgementChanged,
            acknowledge, &QPushButton::setEnabled);
    control.refresh();
    updatePathButtons();
    previewGateTimer_.setInterval(PreviewGateRefreshIntervalMs);
    connect(&previewGateTimer_, &QTimer::timeout, this, [this] {
        invalidatePathScopeIfChanged();
        refreshPathControls();
    });
    previewGateTimer_.start();
    previewPanel_->installEventFilter(this);
}

bool VisualControlPanel::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == previewPanel_ && event->type() == QEvent::Resize) {
        const auto* resize = static_cast<QResizeEvent*>(event);
        if (resize->size().width() != resize->oldSize().width()) updateEmbeddedPreviewHeight();
    }
    return QWidget::eventFilter(watched, event);
}

void VisualControlPanel::updateEmbeddedPreviewHeight()
{
    if (fullScreen_) return;
    const auto preview = view_->preview();
    const int height = preview
        ? qRound(std::clamp(previewPanel_->width() * (static_cast<double>(preview->frame->height) / preview->frame->width),
                            1.0, static_cast<double>(QWIDGETSIZE_MAX)))
        : EmptyPreviewHeight;
    if (view_->minimumHeight() != height || view_->maximumHeight() != height)
        view_->setFixedHeight(height);
}

void VisualControlPanel::toggleFullScreen()
{
    if (fullScreen_) {
        fullScreen_->reject();
        return;
    }
    if (!view_->hasImage() || control_.running()) return;

    finishStroke();
    auto* dialog = new QDialog(this);
    fullScreen_ = dialog;
    view_->setMinimumHeight(0);
    view_->setMaximumHeight(QWIDGETSIZE_MAX);
    dialog->setObjectName(QStringLiteral("controlPreviewFullScreenWindow"));
    dialog->setWindowTitle(QStringLiteral("Control camera preview"));
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setAttribute(Qt::WA_QuitOnClose, false);
    auto* layout = new QVBoxLayout(dialog);
    layout->addWidget(previewPanel_);
    previewPanel_->show();
    fullScreenButton_->setText(QStringLiteral("Exit full screen"));
    connect(dialog, &QDialog::finished, this, [this] {
        finishStroke();
        previewLayout_->addWidget(previewPanel_);
        previewPanel_->show();
        fullScreen_.clear();
        updateEmbeddedPreviewHeight();
        fullScreenButton_->setText(QStringLiteral("Full screen"));
        refreshPathControls();
    });
    dialog->showFullScreen();
}

void VisualControlPanel::hideEvent(QHideEvent* event)
{
    if (fullScreen_) fullScreen_->reject();
    QWidget::hideEvent(event);
}

void VisualControlPanel::presentPreview(const QString& source, VisionDebugFramePtr preview)
{
    previewSource_ = source;
    previewWorkspaceRevision_ = control_.workspaceCalibrationRevision();
    view_->present(std::move(preview));
    updateEmbeddedPreviewHeight();
    invalidatePathScopeIfChanged();
    refreshPathControls();
}
bool VisualControlPanel::beginPathEditing()
{
    invalidatePathScopeIfChanged();
    if (pathEditing_ || control_.running() || !currentPreviewCanEditPath()) return false;
    const auto preview = view_->preview();
    const auto frame = control_.workspaceFrameId();
    if (!preview || !frame) return false;
    if (finishedPath_.empty()) {
        pathRobot_ = control_.selectedRobotId();
        pathFrame_ = frame;
        pathRevision_ = previewWorkspaceRevision_;
        pathSource_ = previewSource_;
        pathWidth_ = preview->frame->width;
        pathHeight_ = preview->frame->height;
    }
    draftPath_ = finishedPath_;
    pathEditing_ = true;
    previewInstruction_->setText(QStringLiteral("Click to place a waypoint or drag to draw a smoothed path."));
    refreshPathControls();
    return true;
}
bool VisualControlPanel::undoPathPoint()
{
    if (!pathEditing_ || !draftPath_.undo()) return false;
    stroke_.clear();
    refreshPathOverlay();
    refreshPathControls();
    return true;
}
void VisualControlPanel::clearPath()
{
    stroke_.clear();
    if (pathEditing_) draftPath_.clear();
    else finishedPath_.clear();
    refreshPathOverlay();
    refreshPathControls();
}
bool VisualControlPanel::finishPathEditing()
{
    if (!pathEditing_ || draftPath_.empty()) return false;
    invalidatePathScopeIfChanged();
    if (!pathEditing_) return false;
    finishStroke();
    finishedPath_ = draftPath_;
    draftPath_.clear();
    pathEditing_ = false;
    previewInstruction_->setText(QStringLiteral("Calibrated view — click a target"));
    refreshPathOverlay();
    refreshPathControls();
    return true;
}
void VisualControlPanel::cancelPathEditing()
{
    stroke_.clear();
    draftPath_.clear();
    pathEditing_ = false;
    previewInstruction_->setText(QStringLiteral("Calibrated view — click a target"));
    if (finishedPath_.empty()) {
        pathRobot_.reset(); pathFrame_.reset(); pathRevision_.clear(); pathSource_.clear();
        pathWidth_ = 0; pathHeight_ = 0;
    }
    refreshPathOverlay();
    refreshPathControls();
}
void VisualControlPanel::invalidatePathScopeIfChanged()
{
    if ((!draftPath_.empty() || !finishedPath_.empty() || pathEditing_) && (pathRobot_ != control_.selectedRobotId()
        || pathFrame_ != control_.workspaceFrameId()
        || pathRevision_ != control_.workspaceCalibrationRevision()
        || pathSource_ != previewSource_ || pathSource_ != control_.imageSource()
        || (view_->preview() && (pathWidth_ != view_->preview()->frame->width
            || pathHeight_ != view_->preview()->frame->height)))) {
        draftPath_.clear(); finishedPath_.clear(); pathEditing_ = false;
        stroke_.clear();
        previewInstruction_->setText(QStringLiteral("Calibrated view — click a target"));
        pathRobot_.reset(); pathFrame_.reset(); pathRevision_.clear(); pathSource_.clear();
        pathWidth_ = 0; pathHeight_ = 0;
        refreshPathOverlay();
        refreshPathControls();
    }
}
void VisualControlPanel::refreshPathControls()
{
    const bool editing = pathEditing_;
    const bool previewCanEdit = currentPreviewCanEditPath();
    fullScreenButton_->setEnabled(fullScreen_ || (view_->hasImage() && !control_.running()));
    pathBeginButton_->setEnabled(!editing && !control_.running() && previewCanEdit);
    pathUndoButton_->setEnabled(editing && !draftPath_.empty());
    pathClearButton_->setEnabled(editing ? !draftPath_.empty() : !finishedPath_.empty());
    pathFinishButton_->setEnabled(editing && !draftPath_.empty());
    pathCancelButton_->setEnabled(editing);
    startButton_->setEnabled(controlCanStart_ && !editing);
    const auto preview = view_->preview();
    const bool overlayVisible = preview && previewCanEdit
        && (!draftPath_.empty() || !finishedPath_.empty());
    view_->setPathOverlayVisible(overlayVisible);
}
std::optional<WorldPoint2D> VisualControlPanel::mapPathPoint(double u, double v) const
{
    const auto preview = view_->preview();
    if (!preview) return {};
    const auto& frame = *preview->frame;
    return control_.mapImagePointToWorld(previewSource_, frame.width, frame.height,
        u, v, frame.capturedAt, pathRevision_);
}

void VisualControlPanel::sampleStroke(QPointF position)
{
    if (stroke_.empty()) return;
    invalidatePathScopeIfChanged();
    if (stroke_.empty()) return;
    const auto image = view_->imagePointAt(position);
    const auto point = image ? mapPathPoint(image->u, image->v) : std::nullopt;
    if (!point || stroke_.size() == MaximumStrokeSamples) {
        finishStroke();
        return;
    }
    const auto previous = stroke_.back();
    if (std::hypot(point->x.value - previous.x.value, point->y.value - previous.y.value)
        < StrokeSampleSpacingMeters) return;
    stroke_.push_back(*point);
    view_->appendPathStroke({image->u, image->v});
}

void VisualControlPanel::finishStroke()
{
    if (stroke_.empty()) return;
    if (const auto bounds = control_.workspaceBounds(); bounds && currentPreviewCanEditPath())
        draftPath_.appendSmoothedStroke(stroke_, *bounds);
    stroke_.clear();
    refreshPathOverlay();
    refreshPathControls();
}

bool VisualControlPanel::currentPreviewCanEditPath() const
{
    const auto preview = view_->preview();
    return preview && control_.canEditPathFromImage(previewSource_, preview->frame->width,
        preview->frame->height, preview->frame->capturedAt, previewWorkspaceRevision_);
}
void VisualControlPanel::refreshPathOverlay()
{
    const auto& path = pathEditing_ ? draftPath_ : finishedPath_;
    std::vector<ImagePoint> raw;
    raw.reserve(path.size());
    for (const auto point : path.points()) {
        const auto mapped = control_.mapWorldPointToRawImage(point);
        if (mapped) raw.push_back({mapped->u, mapped->v});
    }
    view_->setPathOverlay(std::move(raw));
}
} // namespace micro_robot
