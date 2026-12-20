#include "ui/VisualControlPanel.hpp"
#include "app/LiveVisualController.hpp"
#include "app/ObstacleEditorController.hpp"
#include "ui/VisionDebugView.hpp"
#include <QDialog>
#include <QDoubleValidator>
#include <QEvent>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QTabWidget>
#include <QToolButton>
#include <QResizeEvent>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

namespace micro_robot {
namespace {
QString targetNumber(double value)
{
    constexpr int targetDecimalPlaces = 9;
    auto text = QString::number(value, 'f', targetDecimalPlaces);
    while (text.endsWith(u'0')) text.chop(1);
    if (text.endsWith(u'.')) text.chop(1);
    return text == QStringLiteral("-0") ? QStringLiteral("0") : text;
}

QWidget* createTuningEditor(LiveVisualController& control, VisualControlMode mode, QWidget* parent)
{
    constexpr double RadiansPerDegree = std::numbers::pi / 180.0;
    constexpr int TuningSignificantDigits = 12;
    const bool path = mode == VisualControlMode::Path;
    auto* editor = new QWidget(parent);
    auto* form = new QFormLayout(editor);
    form->setContentsMargins(0, 0, 0, 0);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    std::vector<std::pair<QLineEdit*, QString>> startupFields;
    const auto addField = [&](const QString& name, const QString& label, const QString& unit,
                              const QString& help, std::optional<double> value) {
        auto* edit = new QLineEdit(editor);
        edit->setObjectName(path && name != "visualPathLookahead" ? name + "Path" : name);
        edit->setAlignment(Qt::AlignRight);
        edit->setMaximumWidth(edit->fontMetrics().horizontalAdvance(QStringLiteral("000.000000000000")) + 16);
        edit->setToolTip(help);
        auto* validator = new QDoubleValidator(edit);
        auto locale = QLocale::c();
        locale.setNumberOptions(QLocale::RejectGroupSeparator | QLocale::OmitGroupSeparator);
        validator->setLocale(locale);
        edit->setValidator(validator);
        const auto text = [locale](double number) {
            return locale.toString(number, 'g', TuningSignificantDigits);
        };
        if (value) edit->setText(text(*value));
        QObject::connect(edit, &QLineEdit::editingFinished, edit, [edit, text] {
            if (edit->hasAcceptableInput()) edit->setText(text(edit->text().toDouble()));
        });
        auto* fieldLabel = new QLabel(label, editor);
        fieldLabel->setBuddy(edit);
        auto* row = new QHBoxLayout;
        row->addWidget(edit);
        row->addWidget(new QLabel(unit, editor));
        row->addStretch();
        form->addRow(fieldLabel, row);
        startupFields.emplace_back(edit, edit->text());
        return edit;
    };

    const auto startup = control.tuning(mode);
    auto* forwardGain = addField("visualForwardGain", "Forward gain", "s⁻¹",
        "How quickly forward speed rises with distance error.", startup.positionGainPerSecond);
    auto* bearingGain = addField("visualBearingGain", "Bearing gain", "s⁻¹",
        "How strongly the robot turns toward the target. Must exceed forward gain.", startup.bearingGainPerSecond);
    auto* finalGain = path ? nullptr : addField("visualFinalHeadingGain", "Final heading gain", "s⁻¹",
        "How strongly the robot turns to match the point goal's final heading.", startup.finalHeadingGainPerSecond);
    auto* turnAngle = addField("visualTurnInPlaceAngle", "Turn-in-place angle", "°",
        "Bearing error at which the robot stops driving forward and turns in place.",
        startup.turnInPlaceRadians / RadiansPerDegree);
    auto* lookahead = !path ? nullptr : addField("visualPathLookahead", "Path lookahead", "m",
        "Distance ahead on the sketch used to steer. Short drawings can use less.", startup.pathLookaheadMeters);
    auto* distanceTolerance = addField("visualDistanceTolerance", "Distance tolerance", "mm",
        "Position error accepted at the destination.", startup.distanceToleranceMeters * 1000.);
    auto* angleTolerance = path ? nullptr : addField("visualAngleTolerance", "Angle tolerance", "°",
        "Heading error accepted when final heading alignment is enabled.",
        startup.angleToleranceRadians / RadiansPerDegree);
    auto* linearCap = addField("visualLinearCap", "Forward speed cap", "m/s",
        "An additional visual-control cap. The launch and robot limits still apply.", startup.maximumLinearMetersPerSecond);
    auto* angularCap = addField("visualAngularCap", "Turn speed cap", "rad/s",
        "An additional visual-control cap. The launch and robot limits still apply.", startup.maximumAngularRadiansPerSecond);
    for (auto* cap : {linearCap, angularCap})
        cap->setPlaceholderText(QStringLiteral("Use current limits"));
    auto* linearMinimum = startup.benchLinearMinimumMetersPerSecond
        ? addField("visualBenchLinearMinimum", "Bench forward minimum", "m/s",
            "Applies to this control mode. Enter 0 to disable the minimum.", startup.benchLinearMinimumMetersPerSecond)
        : nullptr;
    auto* angularMinimum = startup.benchAngularMinimumRadiansPerSecond
        ? addField("visualBenchAngularMinimum", "Bench turn minimum", "rad/s",
            "Coarse in-place turns. Precision corrections can turn more slowly. Enter 0 to disable.",
            startup.benchAngularMinimumRadiansPerSecond)
        : nullptr;

    auto* apply = new QPushButton(QStringLiteral("Apply tuning"), editor);
    apply->setObjectName(path ? "applyVisualTuningPath" : "applyVisualTuning");
    auto* restore = new QPushButton(QStringLiteral("Restore startup values"), editor);
    restore->setObjectName(path ? "restoreVisualTuningPath" : "restoreVisualTuning");
    auto* buttons = new QHBoxLayout;
    buttons->addWidget(apply);
    buttons->addWidget(restore);
    form->addRow(buttons);
    auto* feedback = new QLabel(editor);
    feedback->setObjectName(path ? "visualTuningStatusPath" : "visualTuningStatus");
    feedback->setTextFormat(Qt::PlainText);
    feedback->setWordWrap(true);
    form->addRow(feedback);

    QObject::connect(apply, &QPushButton::clicked, editor, [=, &control] {
        for (const auto& [field, initial] : startupFields) {
            if (!field->hasAcceptableInput()
                && !(field->text().isEmpty() && (field == linearCap || field == angularCap))) {
                feedback->setText(QStringLiteral("Enter a number in each field. The speed caps may be blank."));
                field->setFocus();
                return;
            }
        }
        const auto optionalNumber = [](const QLineEdit* edit) -> std::optional<double> {
            if (!edit || edit->text().isEmpty()) return {};
            return edit->text().toDouble();
        };
        const auto error = control.applyTuning({
            forwardGain->text().toDouble(), bearingGain->text().toDouble(), finalGain ? finalGain->text().toDouble() : startup.finalHeadingGainPerSecond,
            turnAngle->text().toDouble() * RadiansPerDegree, lookahead ? lookahead->text().toDouble() : startup.pathLookaheadMeters,
            distanceTolerance->text().toDouble() / 1000.,
            angleTolerance ? angleTolerance->text().toDouble() * RadiansPerDegree : startup.angleToleranceRadians,
            optionalNumber(linearCap),
            optionalNumber(angularCap), optionalNumber(linearMinimum), optionalNumber(angularMinimum)}, mode);
        feedback->setText(error.isEmpty() ? QStringLiteral("Tuning applied for the next run.") : error);
    });
    QObject::connect(restore, &QPushButton::clicked, apply, [startupFields, apply] {
        for (const auto& [field, initial] : startupFields) field->setText(initial);
        apply->click();
    });
    editor->setEnabled(!control.running());
    QObject::connect(&control, &LiveVisualController::actionsChanged, editor,
        [editor](bool, bool running) { editor->setEnabled(!running); });
    return editor;
}

QWidget* createControllerTuning(LiveVisualController& control, QWidget* parent)
{
    auto* section = new QWidget(parent);
    auto* layout = new QVBoxLayout(section);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* toggle = new QToolButton(section);
    toggle->setObjectName(QStringLiteral("visualTuningToggle"));
    toggle->setText(QStringLiteral("Controller tuning"));
    toggle->setCheckable(true);
    toggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    toggle->setArrowType(Qt::RightArrow);
    layout->addWidget(toggle, 0, Qt::AlignLeft);

    auto* tabs = new QTabWidget(section);
    tabs->setObjectName("visualTuningModes");
    tabs->addTab(createTuningEditor(control, VisualControlMode::Target, tabs), "Target");
    tabs->addTab(createTuningEditor(control, VisualControlMode::Path, tabs), "Path");
    tabs->hide();
    layout->addWidget(tabs);
    QObject::connect(toggle, &QToolButton::toggled, tabs, [tabs, toggle](bool open) {
        tabs->setVisible(open);
        toggle->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
    });
    return section;
}
}

VisualControlPanel::VisualControlPanel(LiveVisualController& control, QWidget* parent,
                                       ObstacleEditorController* obstacles)
    : QWidget(parent), control_(control), obstacles_(obstacles)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* group = new QGroupBox(QStringLiteral("Visual control"), this);
    auto* form = new QFormLayout(group);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    previewHost_ = new QWidget(group);
    previewLayout_ = new QVBoxLayout(previewHost_);
    previewLayout_->setContentsMargins(0, 0, 0, 0);
    previewPanel_ = new QWidget(previewHost_);
    previewPanel_->setObjectName(QStringLiteral("controlPreviewPanel"));
    auto* previewContent = new QVBoxLayout(previewPanel_);
    previewContent->setContentsMargins(0, 0, 0, 0);
    previewLayout_->addWidget(previewPanel_);
    view_ = new VisionOverlay(previewPanel_);
    view_->setFixedHeight(EmptyPreviewHeight);
    previewInstruction_ = new QLabel(QStringLiteral("Calibrated view — click a target"), previewPanel_);
    previewInstruction_->setObjectName(QStringLiteral("visualPreviewInstruction"));
    previewInstruction_->setWordWrap(true);
    previewContent->addWidget(previewInstruction_);
    auto* imageTools = new QHBoxLayout;
    previewContent->addWidget(view_->createControls(previewPanel_, false));
    undistorted_ = new CameraFrameModeControl(previewPanel_);
    undistorted_->setObjectName(QStringLiteral("visualUndistortedPreview"));
    undistorted_->setToolTip(QStringLiteral("Use compatible camera intrinsics to correct the preview."));
    imageTools->addWidget(undistorted_);
    auto* markerToggle = view_->createMarkerToggle(previewPanel_);
    imageTools->addWidget(markerToggle);
    connect(markerToggle, &QCheckBox::toggled, this, [this](bool visible) {
        if (!visible && markerDropoutTimer_.isActive()) showPreview(latestPreview_);
    });
    imageTools->addStretch();
    fullScreenButton_ = new QPushButton(QStringLiteral("Full screen"), previewPanel_);
    fullScreenButton_->setObjectName(QStringLiteral("controlPreviewFullScreen"));
    fullScreenButton_->setToolTip(QStringLiteral("Enlarge the preview and path controls. Press Esc to return."));
    fullScreenButton_->setAutoDefault(false);
    imageTools->addWidget(fullScreenButton_);
    connect(fullScreenButton_, &QPushButton::clicked, this, &VisualControlPanel::toggleFullScreen);
    connect(undistorted_, &QCheckBox::toggled, this, [this](bool enabled) {
        finishStroke();
        requestedUndistortion_ = enabled;
        emit undistortedPreviewRequested(enabled);
        showPreview(latestPreview_);
    });
    previewContent->addLayout(imageTools);
    previewContent->addWidget(view_, 1);
    pathTools_ = new QWidget(previewPanel_);
    auto* pathButtons = new QGridLayout(pathTools_);
    pathButtons->setContentsMargins(0, 0, 0, 0);
    pathBeginButton_ = new QPushButton(QStringLiteral("Draw path"), pathTools_);
    pathBeginButton_->setObjectName(QStringLiteral("pathEditorBegin"));
    pathUndoButton_ = new QPushButton(QStringLiteral("Undo waypoint"), pathTools_);
    pathUndoButton_->setObjectName(QStringLiteral("pathEditorUndo")); pathUndoButton_->setEnabled(false);
    pathClearButton_ = new QPushButton(QStringLiteral("Clear path"), pathTools_);
    pathClearButton_->setObjectName(QStringLiteral("pathEditorClear")); pathClearButton_->setEnabled(false);
    pathFinishButton_ = new QPushButton(QStringLiteral("Finish path"), pathTools_);
    pathFinishButton_->setObjectName(QStringLiteral("pathEditorFinish")); pathFinishButton_->setEnabled(false);
    pathCancelButton_ = new QPushButton(QStringLiteral("Cancel drawing"), pathTools_);
    pathCancelButton_->setObjectName(QStringLiteral("pathEditorCancel")); pathCancelButton_->setEnabled(false);
    followPathButton_ = new QPushButton(QStringLiteral("Follow path"), pathTools_);
    followPathButton_->setObjectName(QStringLiteral("followVisualPath"));
    followPathButton_->setToolTip(QStringLiteral("Approach the first waypoint, then follow the path in drawing order."));
    followPathButton_->setEnabled(false);
    pathButtons->addWidget(pathBeginButton_, 0, 0);
    pathButtons->addWidget(pathUndoButton_, 0, 1);
    pathButtons->addWidget(pathClearButton_, 0, 2);
    pathButtons->addWidget(pathFinishButton_, 1, 0);
    pathButtons->addWidget(pathCancelButton_, 1, 1);
    pathButtons->addWidget(followPathButton_, 1, 2);
    previewContent->addWidget(pathTools_);
    const auto field = [group](const char* name) {
        auto* edit = new QLineEdit(QStringLiteral("0"), group);
        edit->setObjectName(QString::fromLatin1(name));
        auto* validator = new QDoubleValidator(edit);
        auto locale = QLocale::c();
        locale.setNumberOptions(QLocale::RejectGroupSeparator);
        validator->setLocale(locale);
        validator->setNotation(QDoubleValidator::StandardNotation);
        edit->setValidator(validator);
        edit->setAlignment(Qt::AlignRight);
        QObject::connect(edit, &QLineEdit::editingFinished, edit, [edit] {
            if (edit->hasAcceptableInput()) edit->setText(targetNumber(edit->text().toDouble()));
        });
        return edit;
    };
    auto* x = field("visualTargetX"); auto* y = field("visualTargetY"); auto* h = field("visualTargetHeading");
    const auto addField = [form, group](const QString& name, QLineEdit* edit, const QString& unit) {
        auto* label = new QLabel(name, group);
        label->setBuddy(edit);
        auto* row = new QHBoxLayout;
        edit->setMaximumWidth(edit->fontMetrics().horizontalAdvance(QStringLiteral("-000.000000000")) + 16);
        row->addWidget(edit);
        auto* unitLabel = new QLabel(unit, group);
        unitLabel->setMinimumWidth(unitLabel->fontMetrics().horizontalAdvance(QStringLiteral("rad")));
        row->addWidget(unitLabel);
        row->addStretch();
        form->addRow(label, row);
    };
    addField(QStringLiteral("Target &X"), x, QStringLiteral("m"));
    addField(QStringLiteral("Target &Y"), y, QStringLiteral("m"));
    addField(QStringLiteral("Target &heading"), h, QStringLiteral("rad"));
    h->setToolTip(QStringLiteral("Counterclockwise from the workspace +X axis."));
    auto* targetActions = new QGridLayout;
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
    targetActions->addWidget(apply, 0, 0);
    targetActions->addWidget(startButton_, 0, 1);
    targetActions->addWidget(pause, 1, 0);
    targetActions->addWidget(cancel, 1, 1);
    form->addRow(targetActions);
    form->addRow(acknowledge);
    auto* status = new QLabel(control.description(), group);
    status->setObjectName(QStringLiteral("visualControlStatus")); status->setWordWrap(true); status->setTextFormat(Qt::PlainText);
    form->addRow(status);
    auto* commands = new QLabel(control.commandDescription(), group);
    commands->setObjectName(QStringLiteral("visualCommandStatus"));
    commands->setWordWrap(true);
    commands->setTextFormat(Qt::PlainText);
    form->addRow(commands);
    form->addRow(createControllerTuning(control, group));
    form->addRow(previewHost_);
    layout->addWidget(group);
    const auto refreshApply = [&control, apply, x, y, h] {
        apply->setEnabled(!control.running() && x->hasAcceptableInput()
            && y->hasAcceptableInput() && h->hasAcceptableInput());
    };
    for (auto* edit : {x, y, h}) connect(edit, &QLineEdit::textChanged, this, refreshApply);
    connect(apply, &QPushButton::clicked, this, [&control, x, y, h] {
        if (control.setTarget(x->text().toDouble(), y->text().toDouble(), h->text().toDouble()))
            for (auto* edit : {x, y, h}) edit->setText(targetNumber(edit->text().toDouble()));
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
    connect(followPathButton_, &QPushButton::clicked, this, [this] {
        invalidatePathScopeIfChanged();
        if (!obstacleWorkspaceActive_ && !pathEditing_ && !obstacleToolActive()
            && pathRobot_ && pathFrame_ && control_.canStartPath())
            (void)control_.startPath(finishedPath_.points(), {*pathRobot_, *pathFrame_, pathRevision_, pathSource_});
    });
    connect(&control, &LiveVisualController::actionsChanged, this,
        [this, updatePathButtons](bool canStart, bool) { controlCanStart_ = canStart; updatePathButtons(); });
    connect(view_, &VisionOverlay::imagePicked, this, [this, x, y, h, updatePathButtons](double u, double v) {
        const auto preview = view_->preview();
        if (!preview) return;
        if (obstacleWorkspaceActive_ && (pathEditing_ || control_.running())) return;
        if (obstacleToolActive()) {
            // The obstacle tool owns this click: never fall through to targets or paths.
            if (!obstacles_->draftActive()) {
                obstacles_->reportIgnoredClick(QStringLiteral("Preview click ignored: the obstacle draft belongs to another frame."));
                return;
            }
            const auto world = currentPreviewCanMapObstacles() ? control_.mapImagePointToWorld(previewSource_,
                preview->frame->width, preview->frame->height, u, v, preview->frame->capturedAt,
                previewWorkspaceRevision_, imageSpace()) : std::nullopt;
            if (world) (void)obstacles_->click(*world);
            else obstacles_->reportIgnoredClick(QStringLiteral(
                "Preview click ignored: no fresh calibrated preview for the active frame, or outside the workspace."));
            return;
        }
        if (obstacleWorkspaceActive_) return;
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
        const double heading = h->hasAcceptableInput() ? h->text().toDouble()
            : std::numeric_limits<double>::quiet_NaN();
        const auto& frame = *preview->frame;
        if (control_.setTargetFromImage(previewSource_, frame.width, frame.height,
            u, v, heading, frame.capturedAt, previewWorkspaceRevision_, imageSpace())) {
            const auto target = control_.targetPose();
            if (target) {
                x->setText(targetNumber(target->x.value));
                y->setText(targetNumber(target->y.value));
            }
        }
    });
    connect(view_, &VisionOverlay::strokeMoved, this, &VisualControlPanel::sampleStroke);
    connect(view_, &VisionOverlay::strokeReleased, this, [this](QPointF position) {
        sampleStroke(position);
        finishStroke();
    });
    connect(&control, &LiveVisualController::descriptionChanged, status, &QLabel::setText);
    connect(&control, &LiveVisualController::descriptionChanged, commands, [&control, commands] {
        commands->setText(control.commandDescription());
    });
    connect(&control, &LiveVisualController::actionsChanged, this, [this, pause, x, y, h, refreshApply](bool, bool canStop) {
        if (canStop && fullScreen_) fullScreen_->reject();
        pause->setEnabled(canStop);
        for (auto* edit : {x, y, h}) edit->setEnabled(!canStop);
        refreshApply();
        view_->setPointPickingEnabled(!canStop);
    });
    connect(&control, &LiveVisualController::targetAvailabilityChanged, cancel,
        [&control, cancel](bool available) {
            const bool pathActive = control.followingPath();
            cancel->setText(pathActive ? QStringLiteral("Cancel path") : QStringLiteral("Cancel target"));
            cancel->setEnabled(available || pathActive);
        });
    connect(&control, &LiveVisualController::controllerFaultAcknowledgementChanged,
            acknowledge, &QPushButton::setEnabled);
    control.refresh();
    updatePathButtons();
    if (obstacles_) {
        connect(obstacles_, &ObstacleEditorController::changed, this, [this] {
            refreshObstacleOverlay();
            refreshPathControls();
        });
    }
    markerDropoutTimer_.setInterval(VisionOverlay::MarkerDropoutGrace);
    markerDropoutTimer_.setSingleShot(true);
    markerDropoutTimer_.setTimerType(Qt::PreciseTimer);
    connect(&markerDropoutTimer_, &QTimer::timeout, this, [this] { showPreview(latestPreview_); });
    previewGateTimer_.setInterval(PreviewGateRefreshIntervalMs);
    connect(&previewGateTimer_, &QTimer::timeout, this, [this] {
        invalidatePathScopeIfChanged();
        refreshPathControls();
    });
    previewGateTimer_.start();
    previewPanel_->installEventFilter(this);
}

QWidget* VisualControlPanel::takePreviewPanel()
{
    if (previewSeparated_) return previewPanel_;
    if (fullScreen_) fullScreen_->reject();
    previewSeparated_ = true;
    fullScreenButton_->hide();
    previewLayout_->removeWidget(previewPanel_);
    previewHost_->hide();
    view_->setMinimumHeight(200);
    view_->setMaximumHeight(QWIDGETSIZE_MAX);
    return previewPanel_;
}

void VisualControlPanel::setObstacleWorkspaceActive(bool active)
{
    if (obstacleWorkspaceActive_ == active) return;
    finishStroke();
    obstacleWorkspaceActive_ = active;
    refreshPathControls();
}

bool VisualControlPanel::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == previewPanel_ && event->type() == QEvent::Resize) {
        const auto* resize = static_cast<QResizeEvent*>(event);
        if (resize->size().width() != resize->oldSize().width()) updateEmbeddedPreviewHeight();
    }
    if (previewSeparated_ && watched == previewPanel_ && event->type() == QEvent::Hide) finishStroke();
    return QWidget::eventFilter(watched, event);
}

void VisualControlPanel::updateEmbeddedPreviewHeight()
{
    if (previewSeparated_ || fullScreen_) return;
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
    if (previewSeparated_) return;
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
    if (markerDropoutTimer_.isActive()) showPreview(latestPreview_);
    if (fullScreen_) fullScreen_->reject();
    QWidget::hideEvent(event);
}

void VisualControlPanel::presentPreview(const QString& source, VisionDebugFramePtr preview)
{
    const auto revision = control_.workspaceCalibrationRevision();
    const bool sameContext = source == previewSource_ && revision == previewWorkspaceRevision_;
    previewSource_ = source;
    previewWorkspaceRevision_ = revision;
    latestPreview_ = std::move(preview);
    const bool corrected = requestedUndistortion_ && latestPreview_ && latestPreview_->canUndistort
        && latestPreview_->undistorted.has_value();
    if (sameContext && view_->shouldHoldForMarkerDropout(latestPreview_, corrected)) {
        if (!markerDropoutTimer_.isActive()) markerDropoutTimer_.start();
        return;
    }
    showPreview(latestPreview_);
}

void VisualControlPanel::showPreview(VisionDebugFramePtr preview)
{
    markerDropoutTimer_.stop();
    const bool available = preview && preview->canUndistort;
    const bool requested = requestedUndistortion_;
    const bool useUndistorted = available && requested && preview->undistorted.has_value();
    if (view_->isUndistorted() != useUndistorted) finishStroke();
    undistorted_->setModeState(available, requested);
    const bool modeChanged = view_->isUndistorted() != useUndistorted;
    view_->present(std::move(preview), useUndistorted);
    updateEmbeddedPreviewHeight();
    invalidatePathScopeIfChanged();
    if (modeChanged) refreshPathOverlay();
    refreshPathControls();
}
bool VisualControlPanel::beginPathEditing()
{
    invalidatePathScopeIfChanged();
    if (obstacleWorkspaceActive_ || pathEditing_ || control_.running()
        || obstacleToolActive() || !currentPreviewCanEditPath()) return false;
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
    if (control_.running()) return;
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
    refreshPathOverlay();
    refreshPathControls();
    return true;
}
void VisualControlPanel::cancelPathEditing()
{
    stroke_.clear();
    draftPath_.clear();
    pathEditing_ = false;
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
        pathRobot_.reset(); pathFrame_.reset(); pathRevision_.clear(); pathSource_.clear();
        pathWidth_ = 0; pathHeight_ = 0;
        refreshPathOverlay();
        refreshPathControls();
    }
}
void VisualControlPanel::refreshPathControls()
{
    const bool editing = pathEditing_;
    pathTools_->setVisible(!obstacleWorkspaceActive_ || editing);
    for (auto* button : {pathBeginButton_, pathUndoButton_, pathClearButton_, followPathButton_})
        button->setVisible(!obstacleWorkspaceActive_);
    const bool previewCanEdit = currentPreviewCanEditPath();
    fullScreenButton_->setEnabled(fullScreen_ || (view_->hasImage() && !control_.running()));
    const bool obstacleTool = obstacleToolActive();
    if (obstacles_) obstacles_->setInteractionBlocked(editing || control_.running());
    pathBeginButton_->setEnabled(!editing && !control_.running() && !obstacleTool && previewCanEdit);
    pathUndoButton_->setEnabled(editing && !draftPath_.empty());
    pathClearButton_->setEnabled(!control_.running() && (editing ? !draftPath_.empty() : !finishedPath_.empty()));
    pathFinishButton_->setEnabled(editing && !draftPath_.empty());
    pathCancelButton_->setEnabled(editing);
    followPathButton_->setEnabled(!editing && !obstacleTool && finishedPath_.size() >= 2 && control_.canStartPath());
    startButton_->setEnabled(controlCanStart_ && !editing && !obstacleTool);
    const auto preview = view_->preview();
    QString instruction;
    if (obstacleWorkspaceActive_) {
        if (editing) instruction = QStringLiteral("Finish or cancel the path drawing to edit obstacles.");
        else if (control_.running()) instruction = QStringLiteral("Stop the robot or return to Visual control to pause before editing obstacles.");
        else if (obstacleTool) instruction = QStringLiteral("Click the calibrated image to edit obstacles.");
        else instruction = QStringLiteral("Select an obstacle tool to edit the calibrated image.");
    } else if (obstacleTool) {
        instruction = QStringLiteral("Click the calibrated image to edit obstacles.");
    } else if (editing) {
        instruction = QStringLiteral("Click to place a waypoint or drag to draw a smoothed path.");
    } else {
        instruction = control_.running() ? QStringLiteral("Target editing is paused during visual control.")
                                         : QStringLiteral("Click the calibrated image to set a target.");
    }
    if (preview && undistorted_->isChecked() && !view_->isUndistorted())
        instruction.prepend(preview->undistortionFailed
            ? QStringLiteral("Showing raw image after undistortion failed. ")
            : QStringLiteral("Showing raw image while waiting for undistortion. "));
    if (previewInstruction_->text() != instruction) previewInstruction_->setText(instruction);
    const bool overlayVisible = !obstacleWorkspaceActive_ && preview && previewCanEdit
        && (!draftPath_.empty() || !finishedPath_.empty());
    view_->setPathOverlayVisible(overlayVisible);
    refreshTargetOverlay();
    if (obstacles_) refreshObstacleOverlay();
}

VisualImageSpace VisualControlPanel::imageSpace() const
{
    return view_->isUndistorted() ? VisualImageSpace::Undistorted : VisualImageSpace::Raw;
}
std::optional<WorldPoint2D> VisualControlPanel::mapPathPoint(double u, double v) const
{
    const auto preview = view_->preview();
    if (!preview) return {};
    const auto& frame = *preview->frame;
    return control_.mapImagePointToWorld(previewSource_, frame.width, frame.height,
        u, v, frame.capturedAt, pathRevision_, imageSpace());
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
bool VisualControlPanel::obstacleToolActive() const
{
    return obstacles_ && (!previewSeparated_ || obstacleWorkspaceActive_) && obstacles_->tool() != ObstacleTool::None;
}
bool VisualControlPanel::currentPreviewCanMapObstacles() const
{
    const auto preview = view_->preview();
    return preview && control_.canMapImage(previewSource_, preview->frame->width,
        preview->frame->height, preview->frame->capturedAt, previewWorkspaceRevision_);
}
void VisualControlPanel::refreshObstacleOverlay()
{
    // Nothing is drawn on a stale or mismatched preview, and a draft for another
    // frame is never projected into this one.
    const bool visible = obstacles_ && obstacles_->draftActive() && currentPreviewCanMapObstacles();
    if (visible && obstacleOverlayShown_ && obstacleOverlayChange_ == obstacles_->changeRevision()
        && obstacleOverlayRevision_ == previewWorkspaceRevision_
        && obstacleOverlayUndistorted_ == view_->isUndistorted())
        return;
    if (!visible && !obstacleOverlayShown_) return;
    obstacleOverlayChange_.reset();
    std::vector<ObstacleOverlayShape> shapes;
    if (visible) {
        obstacleOverlayChange_ = obstacles_->changeRevision();
        obstacleOverlayRevision_ = previewWorkspaceRevision_;
        obstacleOverlayUndistorted_ = view_->isUndistorted();
        const auto& draft = *obstacles_->draft();
        // Stored outlines are densified; the in-progress shape keeps one point per
        // vertex so its markers sit exactly on the clicked vertices.
        const auto project = [this](const std::vector<WorldPoint2D>& points, bool closed) {
            std::vector<ImagePoint> pixels;
            const std::size_t edges = closed ? points.size() : (points.empty() ? 0 : points.size() - 1);
            const int samples = closed ? ObstacleOverlayEdgeSamples : 1;
            for (std::size_t i = 0; i < edges; ++i) {
                const auto a = points[i];
                const auto b = points[(i + 1) % points.size()];
                for (int step = 0; step < samples; ++step) {
                    const double t = static_cast<double>(step) / samples;
                    const WorldPoint2D p{Meters{a.x.value + t * (b.x.value - a.x.value)},
                                         Meters{a.y.value + t * (b.y.value - a.y.value)}};
                    if (const auto mapped = control_.mapWorldPointToImage(p, imageSpace())) pixels.push_back({mapped->u, mapped->v});
                }
            }
            if (!closed && !points.empty())
                if (const auto mapped = control_.mapWorldPointToImage(points.back(), imageSpace())) pixels.push_back({mapped->u, mapped->v});
            return pixels;
        };
        for (const auto& [id, obstacle] : draft.map().obstacles)
            shapes.push_back({project(obstacle.polygon.vertices(), true), true, draft.selected() == id});
        if (!draft.pendingPoints().empty()) shapes.push_back({project(draft.pendingPoints(), false), false, false});
    }
    obstacleOverlayShown_ = !shapes.empty();
    view_->setObstacleOverlay(std::move(shapes));
}
void VisualControlPanel::refreshPathOverlay()
{
    const auto& path = pathEditing_ ? draftPath_ : finishedPath_;
    std::vector<ImagePoint> pixels;
    pixels.reserve(path.size());
    for (const auto point : path.points()) {
        const auto mapped = control_.mapWorldPointToImage(point, imageSpace());
        if (mapped) pixels.push_back({mapped->u, mapped->v});
    }
    view_->setPathOverlay(std::move(pixels));
}

void VisualControlPanel::refreshTargetOverlay()
{
    const auto preview = view_->preview();
    const auto target = control_.targetPose();
    const bool following = control_.followingPath();
    const auto point = following ? control_.pathAimPoint()
        : target ? std::optional{WorldPoint2D{target->x, target->y}} : std::nullopt;
    const auto pixel = !obstacleWorkspaceActive_ && preview && point && control_.canMapImage(previewSource_, preview->frame->width,
        preview->frame->height, preview->frame->capturedAt, previewWorkspaceRevision_)
        ? control_.mapWorldPointToImage(*point, imageSpace()) : std::nullopt;
    view_->setTargetOverlay(pixel, following ? QStringLiteral("Lookahead") : QStringLiteral("Target"));
}
} // namespace micro_robot
