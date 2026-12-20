#include "ui/CalibrationWizard.hpp"
#include "ui/CalibrationImageView.hpp"
#include "ui/CalibrationForm.hpp"
#include "ui/ProfileFileDialog.hpp"
#include "app/CalibrationController.hpp"

#include <QComboBox>
#include <QCheckBox>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QSplitter>
#include <QScrollArea>
#include <QToolButton>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStandardItemModel>
#include <QTimer>
#include <QVBoxLayout>

#include <memory>
#include <numbers>

namespace micro_robot {
class CalibrationPreview final : public CameraImageView {
public:
    explicit CalibrationPreview(QWidget* parent) : CameraImageView(parent)
    {
        setObjectName(QStringLiteral("calibrationPreview"));
        setEmptyMessage(QStringLiteral("Waiting for camera frames"));
        setImageAppearance(QColor{25, 28, 33}, true);
    }

    void present(FramePtr frame, const std::vector<ImageCorner>& corners, bool accepted, bool approximate)
    {
        corners_ = corners;
        accepted_ = accepted;
        approximate_ = approximate;
        setFrame(std::move(frame));
        update();
    }

protected:
    void paintImageOverlay(QPainter& painter) override
    {
        painter.setPen(QPen(approximate_ ? Qt::cyan : accepted_ ? Qt::green : Qt::red, 2));
        for (const auto& point : corners_) paintCameraPoint(painter, imageToView(point), 3);
        if (!corners_.empty()) {
            painter.setPen(QPen(Qt::yellow, 2));
            paintCameraPoint(painter, imageToView(corners_.front()), 6, QStringLiteral("first corner"), {8, -8});
        }
    }

private:
    std::vector<ImageCorner> corners_;
    bool accepted_{};
    bool approximate_{};
};

CalibrationWizard::CalibrationWizard(CalibrationController& controller, QWidget* parent, bool previewOnly)
    : QDialog(parent), previewOnly_(previewOnly), controller_(controller)
{
    setWindowTitle(QStringLiteral("Intrinsic camera calibration"));
    resize(900, 740);
    setMinimumSize(480, 420);
    auto* outer = new QVBoxLayout(this);
    auto* split = new QSplitter(Qt::Horizontal, this);
    split->setChildrenCollapsible(false);
    outer->addWidget(split);
    auto* sidebar = new QWidget(split);
    auto* sidebarLayout = new QVBoxLayout(sidebar);
    sidebarLayout->setContentsMargins(0, 0, 0, 0);
    auto* scroll = new QScrollArea(sidebar);
    sidebarLayout->addWidget(scroll);
    scroll->setObjectName(QStringLiteral("calibrationScroll"));
    scroll->setWidgetResizable(true);
    auto* content = new QWidget(scroll);
    auto* layout = new QVBoxLayout(content);
    scroll->setWidget(content);
    auto* imagePanel = new QWidget(split);
    auto* imageLayout = new QVBoxLayout(imagePanel);
    imageLayout->setContentsMargins(0, 0, 0, 0);
    split->addWidget(sidebar);
    split->addWidget(imagePanel);
    split->setStretchFactor(1, 1);
    split->setSizes({360, 640});
    const auto wrapSidebarText = [](QLabel* label) {
        label->setWordWrap(true);
        // Keep height-for-width when the sidebar is narrower than the text.
        auto policy = label->sizePolicy();
        policy.setHorizontalPolicy(QSizePolicy::Ignored);
        policy.setVerticalPolicy(QSizePolicy::Minimum);
        label->setSizePolicy(policy);
    };
    const auto& target = controller.session().config().target;
    auto* instructions = new QLabel(QStringLiteral(
        "Chessboard: %1 × %2 inner corners (%3 × %4 squares), %5 mm per square.\n"
        "Measure square spacing in both directions; use a flat board and keep camera settings fixed.\n"
        "Detection up to 5 Hz; choose a live preview mode below. Cyan = held or tracked corners.\n"
        "Green = usable, red = rejected, yellow ring = first corner. Inspect every accepted view.")
        .arg(target.columns).arg(target.rows).arg(target.columns + 1).arg(target.rows + 1)
        .arg(target.squareSizeMeters * MillimetersPerMeter), this);
    instructions->setObjectName(QStringLiteral("calibrationInstructions"));
    instructions->setTextFormat(Qt::PlainText);
    wrapSidebarText(instructions);
    layout->addWidget(instructions);
    auto* helpToggle = new QToolButton(content);
    helpToggle->setObjectName(QStringLiteral("calibrationHelpToggle"));
    helpToggle->setText(QStringLiteral("Board placement and capture help"));
    helpToggle->setCheckable(true);
    helpToggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    helpToggle->setArrowType(Qt::RightArrow);
    layout->addWidget(helpToggle);
    auto* help = new QLabel(content);
    help->setObjectName(QStringLiteral("calibrationHelp"));
    help->setTextFormat(Qt::PlainText);
    wrapSidebarText(help);
    help->setText(QStringLiteral(
        "Target: inner corners are intersections inside the board, not squares. Measure adjacent-corner spacing "
        "(one square side) along both axes; it must match %1 mm. Print at 100% without fit-to-page, then check "
        "the print with a ruler. Mount it flat and rigid.\n"
        "Setup: focus on the board, use even lighting without glare or shadows, and hold still. Keep camera, "
        "resolution, focus, zoom and exposure fixed; disable automatic changes where supported. Restart if settings change.\n"
        "Positions: start centred, then try top/bottom/left/right edge regions and all four corner regions. "
        "Move the board centre there while keeping every outer square and the white border in the image. "
        "Move nearer and farther for different readable board sizes.\n"
        "Board axes: X follows the %2-column inner-corner direction; Y follows the %3-row direction; "
        "Z is perpendicular to the board. Rotate about Z to turn the board within the image. "
        "Tilt about X by bringing the top then bottom edge toward the camera. Tilt about Y by bringing "
        "the left then right edge toward it. Alternate gentle tilts about both axes. Avoid nearly edge-on, "
        "clipped, tiny or unreadable views.\n"
        "Progress uses accepted views only: count; occupied board-centre cells in a 3 × 3 image grid; "
        "scale spread (difference in square root of inner-board area / image area); and in-plane row-angle "
        "spread modulo 180°. Tilt about X/Y is not measured. Meeting minimums is not a guarantee of physical accuracy.\n"
        "Rejections: blurry/low contrast → improve focus/light and hold still; too small → move closer; "
        "clipped/not found → show the full board and border; redundant → move, change distance or rotate/tilt; "
        "old frame → wait for fresh input. A view/memory limit needs removal of an existing view, or lower "
        "resolution and restart. After solving, inspect aggregate and per-view reprojection errors.")
        .arg(target.squareSizeMeters * MillimetersPerMeter).arg(target.columns).arg(target.rows));
    help->hide();
    layout->addWidget(help);
    connect(helpToggle, &QToolButton::toggled, help, [help, helpToggle](bool open) {
        help->setVisible(open);
        helpToggle->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
    });
    guidance_ = new QLabel(content);
    guidance_->setObjectName(QStringLiteral("calibrationGuidance"));
    guidance_->setTextFormat(Qt::PlainText);
    wrapSidebarText(guidance_);
    layout->addWidget(guidance_);
    preview_ = new CalibrationPreview(imagePanel);
    auto* imageTools = new QVBoxLayout;
    imageTools->addWidget(preview_->createControls(imagePanel), 1);
    undistorted_ = new CameraFrameModeControl(imagePanel);
    undistorted_->setObjectName(QStringLiteral("calibrationUndistorted"));
    undistorted_->setToolTip(QStringLiteral("For preview. Capture uses original pixels. Black borders are expected. Corner overlays follow the displayed image."));
    imageTools->addWidget(undistorted_);
    imageLayout->addLayout(imageTools);
    imageLayout->addWidget(preview_, 1);
    message_ = new QLabel(this);
    message_->setObjectName(QStringLiteral("calibrationMessage"));
    message_->setWordWrap(true);
    message_->setTextFormat(Qt::PlainText);
    layout->addWidget(message_);
    auto* feedback = new QLabel(this);
    feedback->setObjectName(QStringLiteral("calibrationCaptureFeedback"));
    feedback->setWordWrap(true);
    feedback->setTextFormat(Qt::PlainText);
    feedback->setText(controller_.captureFeedback());
    layout->addWidget(feedback);
    connect(&controller_, &CalibrationController::changed, feedback,
        [this, feedback] { feedback->setText(controller_.captureFeedback()); });
    progress_ = new QLabel(this);
    progress_->setObjectName(QStringLiteral("calibrationProgress"));
    progress_->setWordWrap(true);
    layout->addWidget(progress_);
    quality_ = new QLabel(this);
    quality_->setObjectName(QStringLiteral("calibrationQuality"));
    quality_->setWordWrap(true);
    quality_->setTextFormat(Qt::PlainText);
    layout->addWidget(quality_);
    profileStatus_ = new QLabel(this);
    profileStatus_->setObjectName(QStringLiteral("calibrationProfileStatus"));
    profileStatus_->setWordWrap(true);
    profileStatus_->setTextFormat(Qt::PlainText);
    layout->addWidget(profileStatus_);
    auto* profiles = new QVBoxLayout;
    saveProfile_ = new QPushButton(QStringLiteral("Save to app library"), this);
    saveProfile_->setObjectName(QStringLiteral("calibrationSaveProfile"));
    profiles->addWidget(saveProfile_);
    reloadProfile_ = new QPushButton(QStringLiteral("Load from app library"), this);
    reloadProfile_->setObjectName(QStringLiteral("calibrationReloadProfile"));
    profiles->addWidget(reloadProfile_);
    saveFile_ = new QPushButton(QStringLiteral("Save profile as…"), this);
    saveFile_->setObjectName(QStringLiteral("calibrationSaveFile"));
    profiles->addWidget(saveFile_);
    loadFile_ = new QPushButton(QStringLiteral("Load profile from file…"), this);
    loadFile_->setObjectName(QStringLiteral("calibrationLoadFile"));
    profiles->addWidget(loadFile_);
    layout->addLayout(profiles);
    connect(saveProfile_, &QPushButton::clicked, this, [this] {
        if (confirmCalibrationLoss(this, "Save camera profile", "Saving may replace the profile stored for this camera and resolution."))
            controller_.saveProfile();
    });
    connect(reloadProfile_, &QPushButton::clicked, this, [this] {
        if (controller_.profile() && !confirmCalibrationLoss(this, "Reload camera profile",
                "Reloading replaces the accepted camera profile if a valid saved copy exists. A different optical model clears dependent calibrations.")) return;
        controller_.reloadProfile();
    });
    connect(saveFile_, &QPushButton::clicked, this, [this] {
        const auto file = chooseProfileFile(this, ProfileFileKind::Camera, QFileDialog::AcceptSave);
        if (!file.isEmpty() && !controller_.pendingResult()) controller_.saveProfile(file);
    });
    connect(loadFile_, &QPushButton::clicked, this, [this] {
        const auto file = chooseProfileFile(this, ProfileFileKind::Camera, QFileDialog::AcceptOpen);
        if (file.isEmpty() || controller_.pendingResult()) return;
        if ((controller_.profile() || !controller_.session().views().empty()) &&
            !confirmCalibrationLoss(this, "Load camera profile",
                "A compatible profile from this file replaces the current calibration and capture review. A different optical model clears dependent calibrations.")) return;
        controller_.reloadProfile(file);
    });
    connect(undistorted_, &QCheckBox::toggled, &controller_, &CalibrationController::setUndistortedPreview);
    auto* overlayOptions = new QVBoxLayout;
    overlayOptions->addWidget(new QLabel(QStringLiteral("Live preview:"), this));
    overlayMode_ = new QComboBox(this);
    overlayMode_->setObjectName(QStringLiteral("calibrationOverlayMode"));
    overlayMode_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    overlayMode_->setMinimumContentsLength(12);
    overlayMode_->addItem(QStringLiteral("Hold until next detection"));
    overlayMode_->addItem(QStringLiteral("Track between detections"));
    overlayMode_->addItem(QStringLiteral("Matched image and corners (up to 5 Hz)"));
    overlayMode_->setToolTip(QStringLiteral("Hold keeps corners fixed and can lag a moving board. Track follows motion and hides uncertain corners. Matched advances image and corners together. Detection runs at up to 5 Hz in all modes. Capture validates its selected frame."));
    overlayOptions->addWidget(overlayMode_);
    layout->addLayout(overlayOptions);
    connect(overlayMode_, &QComboBox::currentIndexChanged, this,
        [this](int index) { controller_.setLivePreviewMode(static_cast<CalibrationLivePreviewMode>(index)); });
    auto* review = new QVBoxLayout;
    views_ = new QComboBox(this);
    views_->setObjectName(QStringLiteral("calibrationViews"));
    views_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    review->addWidget(views_);
    auto* live = new QPushButton(QStringLiteral("Live view"), this);
    live->setObjectName(QStringLiteral("calibrationLive"));
    review->addWidget(live);
    remove_ = new QPushButton(QStringLiteral("Remove / recapture selected"), this);
    remove_->setObjectName(QStringLiteral("calibrationRemove"));
    review->addWidget(remove_);
    layout->addLayout(review);
    auto* actions = new QGridLayout;
    restart_ = new QPushButton(QStringLiteral("Start / restart"), this);
    restart_->setObjectName(QStringLiteral("calibrationRestart"));
    actions->addWidget(restart_, 0, 0);
    capture_ = new QPushButton(QStringLiteral("Capture view"), this);
    capture_->setObjectName(QStringLiteral("calibrationCapture"));
    actions->addWidget(capture_, 0, 1);
    finish_ = new QPushButton(QStringLiteral("Calculate intrinsics"), this);
    finish_->setObjectName(QStringLiteral("calibrationFinish"));
    actions->addWidget(finish_, 1, 0);
    auto* close = new QPushButton(QStringLiteral("Cancel / close"), this);
    actions->addWidget(close, 1, 1);
    next_ = new QPushButton(QStringLiteral("Accept and next"), this);
    next_->setObjectName(QStringLiteral("cameraCalibrationNext"));
    next_->hide();
    actions->addWidget(next_, 2, 0, 1, 2);
    sidebarLayout->insertLayout(0, actions);
    connect(next_, &QPushButton::clicked, this, [this] {
        if (controller_.pendingResult()) {
            if (controller_.profile() && !confirmCalibrationLoss(this, "Replace camera calibration",
                    "Accepting this result replaces the current camera profile and may clear dependent calibration work.")) return;
            controller_.acceptResult();
        }
        if (controller_.profile() && !controller_.pendingResult()) accept();
    });
    connect(restart_, &QPushButton::clicked, this, [this] {
        if ((controller_.busy() || !controller_.session().views().empty()) &&
            !confirmCalibrationLoss(this, "Restart capture", "Restarting discards captured views and the review result.")) return;
        controller_.restart();
    });
    connect(capture_, &QPushButton::clicked, &controller_, &CalibrationController::capture);
    connect(finish_, &QPushButton::clicked, &controller_, &CalibrationController::finish);
    connect(live, &QPushButton::clicked, &controller_, &CalibrationController::showLive);
    connect(remove_, &QPushButton::clicked, this, [this] {
        const auto row = static_cast<std::size_t>(views_->currentIndex());
        const auto& session = controller_.session();
        if (row >= session.views().size()) return;
        const std::weak_ptr<const Frame> frame = session.views()[row].frame;
        auto warning = QStringLiteral("This removes 1 captured view and clears its calculated review result.");
        if (controller_.profile())
            warning += QStringLiteral(" It also clears the current camera calibration and its dependent calibrations.");
        if (!confirmCalibrationLoss(this, "Remove capture", warning)) return;
        const auto selected = frame.lock();
        if (selected && row < session.views().size() && session.views()[row].frame == selected)
            controller_.removeView(static_cast<int>(row));
    });
    connect(views_, &QComboBox::activated, &controller_, &CalibrationController::reviewView);
    connect(close, &QPushButton::clicked, this, &CalibrationWizard::reject);
    connect(&controller_, &CalibrationController::changed, this, &CalibrationWizard::refresh);
    connect(&controller_, &CalibrationController::previewChanged, this,
        [this](FramePtr frame, const std::vector<ImageCorner>& corners, bool accepted, bool approximate) {
            preview_->present(std::move(frame), corners, accepted, approximate);
        });
    for (auto* action : findChildren<QPushButton*>()) action->setAutoDefault(false);
    refresh();
}
void CalibrationWizard::refresh()
{
    const auto& session = controller_.session();
    const auto progress = session.progress();
    const auto& config = session.config();
    message_->setText(controller_.message());
    const auto suggestion = session.guidance();
    QString next;
    switch (suggestion.suggestion) {
    case CalibrationSuggestion::Start:
        next = QStringLiteral("Start the camera, then Start / restart capture. Check measured square spacing, focus and lighting in help."); break;
    case CalibrationSuggestion::FirstView:
        next = QStringLiteral("Start with the board centred, fully visible and sharp, then Capture view."); break;
    case CalibrationSuggestion::ChangeLocation: {
        const QStringList rows{QStringLiteral("top"), QStringLiteral("middle"), QStringLiteral("bottom")};
        const QStringList columns{QStringLiteral("left"), QStringLiteral("centre"), QStringLiteral("right")};
        const auto cell = *suggestion.nextLocationCell;
        next = QStringLiteral("Move the board centre to the unused %1-%2 image region; keep the entire board and white border visible.")
            .arg(rows[static_cast<int>(cell / CalibrationLocationGridSide)],
                 columns[static_cast<int>(cell % CalibrationLocationGridSide)]);
        break;
    }
    case CalibrationSuggestion::ChangeScale:
        next = QStringLiteral("Vary distance: move nearer or farther for a different readable board size. Keep the full board visible."); break;
    case CalibrationSuggestion::RotateInPlane:
        next = QStringLiteral("Rotate about board Z (perpendicular to its face): turn the board within the image, keeping all corners readable."); break;
    case CalibrationSuggestion::MoreViews:
        next = QStringLiteral("Capture more distinct views; gently tilt about board X (top/bottom edge toward camera), then Y (left/right edge toward camera). Tilt is not measured."); break;
    case CalibrationSuggestion::Ready:
        next = QStringLiteral("Measured minimums reached. Visually check varied X/Y tilts (not measured) and corner alignment, then Calculate intrinsics. This is not a physical-accuracy guarantee."); break;
    case CalibrationSuggestion::ReviewResult:
        next = QStringLiteral("Inspect each view and reprojection errors. Remove poor views and recapture if needed; validate the profile physically before relying on accuracy."); break;
    case CalibrationSuggestion::ReplaceView:
        next = QStringLiteral("View limit reached before diversity minimums. Remove a similar view, then capture a different position, size or in-plane angle."); break;
    }
    guidance_->setText(controller_.isStreaming() ? QStringLiteral("Next capture: ") + next
        : QStringLiteral("Start the camera in the main window to begin calibration."));
    restart_->setEnabled(controller_.isStreaming());
    const QSignalBlocker overlayBlocker(overlayMode_);
    overlayMode_->setCurrentIndex(static_cast<int>(controller_.livePreviewMode()));
    overlayMode_->setEnabled(!controller_.busy());
    if (auto* model = qobject_cast<QStandardItemModel*>(overlayMode_->model()))
        model->item(1)->setEnabled(controller_.canTrackLiveOverlay());
    QString profileText = controller_.profileMessage();
    if (const auto& profile = controller_.profile()) {
        profileText += QStringLiteral("\nCamera %1 · %2 × %3 px · RMS %4 px")
            .arg(QString::fromStdString(profile->sourceId)).arg(profile->width).arg(profile->height)
            .arg(profile->rmsPixels, 0, 'f', 4);
    }
    profileStatus_->setText(profileText);
    saveProfile_->setEnabled(controller_.canSaveProfile() && !controller_.busy() && !controller_.pendingResult());
    reloadProfile_->setEnabled(controller_.canReloadProfile() && !controller_.busy() && !controller_.pendingResult());
    saveFile_->setEnabled(saveProfile_->isEnabled());
    loadFile_->setEnabled(reloadProfile_->isEnabled());
    next_->setEnabled(!controller_.busy() && !controller_.profileBusy()
        && (controller_.profile() || controller_.pendingResult())
        && (controller_.session().views().empty() || controller_.result()));
    undistorted_->setModeState(controller_.canUndistort(), controller_.undistortedPreview());
    progress_->setText(QStringLiteral(
        "Views %1 / %2 minimum (%3 maximum) · Image regions %4 / %5\n"
        "Scale spread %6 / %7 · In-plane rotation %8° / %9°%10\n"
        "Review pixels: %11 / %12 MiB budget (packed grayscale; full resolution)")
        .arg(progress.count).arg(config.minimumViews).arg(config.maximumViews)
        .arg(progress.locationCells).arg(config.minimumLocationCells)
        .arg(progress.scaleSpread, 0, 'f', 2).arg(config.minimumScaleSpread, 0, 'f', 2)
        .arg(progress.angleSpreadRadians * 180 / std::numbers::pi, 0, 'f', 0)
        .arg(config.minimumAngleSpreadRadians * 180 / std::numbers::pi, 0, 'f', 0)
        .arg(session.state() == CalibrationCaptureState::Complete ? QStringLiteral(" · Complete") : QString{})
        .arg(static_cast<double>(session.storedPixelBytes()) / CalibrationBytesPerMiB, 0, 'f', 1)
        .arg(static_cast<double>(config.maximumStoredBytes) / CalibrationBytesPerMiB, 0, 'f', 1));
    capture_->setEnabled(controller_.canCapture());
    finish_->setEnabled(!controller_.busy() && !controller_.profileBusy() && !controller_.result()
        && ((progress.ready && session.state() == CalibrationCaptureState::Collecting)
            || session.state() == CalibrationCaptureState::Complete));
    const auto& intrinsic = controller_.result();
    const auto threshold = controller_.intrinsicConfig().warningRmsPixels;
    QString quality = QStringLiteral("Reprojection RMS warning threshold: %1 px (aggregate or any view).")
        .arg(threshold, 0, 'f', 2);
    if (intrinsic) {
        const auto& k = intrinsic->cameraMatrix;
        quality += QStringLiteral("\nAggregate RMS: %1 px · %2\nfx %3 · fy %4 · cx %5 · cy %6 px")
            .arg(intrinsic->rmsPixels, 0, 'f', 4)
            .arg(hasReprojectionWarning(*intrinsic, controller_.intrinsicConfig())
                ? QStringLiteral("WARNING — inspect / recapture") : QStringLiteral("Within threshold"))
            .arg(k[0], 0, 'f', 2).arg(k[4], 0, 'f', 2).arg(k[2], 0, 'f', 2).arg(k[5], 0, 'f', 2);
    }
    quality_->setText(quality);
    remove_->setEnabled(!controller_.busy() && !controller_.profileBusy() && progress.count > 0
        && (session.state() == CalibrationCaptureState::Collecting
            || session.state() == CalibrationCaptureState::Complete));
    // Rebuild only when count changes, avoiding selector churn on live frames.
    if (views_->count() != static_cast<int>(progress.count)) {
        const QSignalBlocker blocker(views_);
        views_->clear();
        for (std::size_t i = 0; i < progress.count; ++i) {
            const auto& view = session.views()[i];
            views_->addItem(QStringLiteral("Accepted view %1 — frame #%2, sharpness %3")
                .arg(i + 1).arg(view.frame->sequence).arg(view.detection.sharpness, 0, 'f', 0));
        }
        views_->setCurrentIndex(views_->count() - 1);
    }
    if (intrinsic) {
        for (std::size_t i = 0; i < intrinsic->perViewErrors.size(); ++i) {
            const auto& error = intrinsic->perViewErrors[i];
            views_->setItemText(static_cast<int>(i), QStringLiteral("View %1 — frame #%2 · RMS %3 px%4")
                .arg(i + 1).arg(error.frameSequence).arg(error.rmsPixels, 0, 'f', 4)
                .arg(error.rmsPixels > threshold ? QStringLiteral(" · WARNING") : QString{}));
        }
    }
}
void CalibrationWizard::enableGuidedMode()
{
    guided_ = true;
    setWindowTitle(QStringLiteral("Camera calibration"));
    if (!previewOnly_) controller_.requireResultAcceptance();
    next_->show();
    refresh();
}
CalibrationWizard::~CalibrationWizard()
{
    if (!previewOnly_) controller_.setLivePreviewActive(false);
}
void CalibrationWizard::showEvent(QShowEvent* event)
{
    QDialog::showEvent(event);
    if (!previewOnly_) controller_.setLivePreviewActive(true);
}
void CalibrationWizard::hideEvent(QHideEvent* event)
{
    if (!previewOnly_) controller_.setLivePreviewActive(false);
    QDialog::hideEvent(event);
}
bool CalibrationWizard::hasCaptureDraft() const
{
    return controller_.pendingResult() || controller_.busy()
        || (!controller_.result() && !controller_.session().views().empty());
}
void CalibrationWizard::reject()
{
    if (!previewOnly_ && hasCaptureDraft() && !confirmCalibrationLoss(this, "Discard camera capture",
            "Closing discards the unfinished camera capture and review result.")) return;
    QDialog::reject();
}
void CalibrationWizard::done(int result)
{
    if (result == QDialog::Rejected && !previewOnly_) {
        controller_.setUndistortedPreview(false);
        if (guided_) {
            if (hasCaptureDraft() || !controller_.result()) controller_.discardCapture();
        } else if (controller_.session().state() != CalibrationCaptureState::Complete) {
            controller_.cancel();
        }
    }
    QDialog::done(result);
}
} // namespace micro_robot
