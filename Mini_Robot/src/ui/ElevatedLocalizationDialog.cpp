#include "ui/ElevatedLocalizationDialog.hpp"
#include "ui/CalibrationImageView.hpp"
#include "ui/WorkspaceDialog.hpp"
#include <QSplitter>
#include <QStackedWidget>
#include "ui/CalibrationForm.hpp"
#include "ui/ProfileFileDialog.hpp"
#include "ui/RobotMountEditor.hpp"

#include <QCheckBox>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QTabWidget>
#include <QUuid>
#include <QVBoxLayout>

#include <algorithm>

namespace micro_robot {
namespace {
QString reviewText(const ElevatedLocalization& geometry)
{
    const auto& references = geometry.survey.references;
    const auto checks = std::count_if(references.begin(), references.end(), [](const auto& point) { return point.check; });
    QString summary = QStringLiteral("%1 fit points and %2 independent check points passed the configured limits.")
        .arg(references.size() - static_cast<std::size_t>(checks)).arg(checks);
    constexpr double MillimetersPerMeter = 1000;
    for (const auto& mount : geometry.mounts) {
        summary += QStringLiteral("\n\nRobot %1 · tag height %2 mm").arg(mount.robotId.value())
            .arg(mount.tagHeightMeters * MillimetersPerMeter);
        if (mount.cornerGeometry) {
            const auto& g = *mount.cornerGeometry;
            summary += QStringLiteral("\nLength %1 mm · width %2 mm\nTracked point from rear-left (%3, %4) mm")
                .arg(g.lengthMeters * MillimetersPerMeter).arg(g.widthMeters * MillimetersPerMeter)
                .arg(g.centerXMeters.value_or(g.lengthMeters / 2) * MillimetersPerMeter)
                .arg(g.centerYMeters.value_or(g.widthMeters / 2) * MillimetersPerMeter);
        } else {
            summary += QStringLiteral("\nUses the previously saved tag-to-body offsets.");
        }
    }
    return summary;
}

struct RobotCalibrationInputState {
    QStringList baseline, submitted;
    std::string pendingRevision, shownReviewRevision;
    bool dirty{};
};

} // namespace

ElevatedLocalizationDialog::ElevatedLocalizationDialog(WorkspaceCalibrationController& controller, QWidget* parent, bool guided)
    : QDialog(parent)
{
    setWindowTitle(QStringLiteral("Robot calibration"));
    resize(860, 800);
    auto* shell = new QVBoxLayout(this);
    auto* controls = new QWidget(this);
    QStackedWidget* diagrams = nullptr;
    if (usesSingleWindowWorkspace(parent)) {
        auto* split = new QSplitter(Qt::Horizontal, this);
        split->setChildrenCollapsible(false);
        shell->addWidget(split);
        auto* scroll = new QScrollArea(split);
        scroll->setWidgetResizable(true);
        scroll->setWidget(controls);
        auto* views = new QTabWidget(split);
        auto* camera = new QWidget(views);
        auto* cameraLayout = new QVBoxLayout(camera);
        livePreview_ = new CameraImageView(camera);
        livePreview_->setObjectName(QStringLiteral("robotCalibrationLivePreview"));
        livePreview_->setEmptyMessage(QStringLiteral("Waiting for a live camera frame"));
        livePreview_->setImageAppearance(QColor{25, 28, 33}, true);
        cameraLayout->addWidget(livePreview_->createControls(camera));
        cameraLayout->addWidget(livePreview_, 1);
        views->addTab(camera, QStringLiteral("Live camera"));
        diagrams = new QStackedWidget(views);
        views->addTab(diagrams, QStringLiteral("Robot geometry"));
        split->addWidget(scroll);
        split->addWidget(views);
        split->setStretchFactor(1, 1);
        split->setSizes({400, 600});
    } else {
        shell->addWidget(controls);
    }
    auto* outer = new QVBoxLayout(controls);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* intro = new QLabel(QStringLiteral("Measure each robot, then estimate and review its geometry using the camera survey from Tabletop."), this);
    intro->setWordWrap(true);
    outer->addWidget(intro);
    auto* tabs = new QTabWidget(this);
    tabs->setObjectName(QStringLiteral("robotCalibrationTabs"));
    outer->addWidget(tabs, 1);

    auto* robotPage = new QScrollArea(tabs);
    robotPage->setWidgetResizable(true);
    const auto& initial = controller.draftProfile();
    auto* mounts = new RobotMountEditor(initial && initial->localization ? initial->localization->mounts : std::vector<RobotMount>{}, robotPage, diagrams);
    robotPage->setWidget(mounts);
    const int robotTab = tabs->addTab(robotPage, QStringLiteral("Robot geometry"));

    auto* reviewPage = new QScrollArea(tabs);
    reviewPage->setWidgetResizable(true);
    auto* reviewBody = new QWidget(reviewPage);
    reviewPage->setWidget(reviewBody);
    auto* reviewLayout = new QVBoxLayout(reviewBody);
    auto* outdatedReview = new QLabel(QStringLiteral("This is the last validated result. Estimate again to review your edits."), reviewBody);
    outdatedReview->setWordWrap(true);
    outdatedReview->hide();
    reviewLayout->addWidget(outdatedReview);
    auto* review = new QLabel(QStringLiteral("Estimate a calibration to see the review."), reviewBody);
    review->setObjectName(QStringLiteral("robotCalibrationReview"));
    review->setTextFormat(Qt::PlainText);
    review->setWordWrap(true);
    reviewLayout->addWidget(review);
    reviewLayout->addStretch();
    const int reviewTab = tabs->addTab(reviewPage, QStringLiteral("Review"));

    auto* confirmed = new QCheckBox("I measured the robot and tag placement.", this);
    confirmed->setObjectName("robotMeasurementsConfirmed");
    outer->addWidget(confirmed);
    auto* status = new QLabel(this);
    status->setObjectName("robotCalibrationStatus");
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    outer->addWidget(status);
    auto* inputError = new QLabel(this);
    inputError->setObjectName(QStringLiteral("robotCalibrationInputError"));
    inputError->setTextFormat(Qt::PlainText);
    inputError->setWordWrap(true);
    inputError->hide();
    outer->addWidget(inputError);
    const auto showInputError = [inputError](const QString& error) {
        inputError->setText(error);
        inputError->setVisible(!error.isEmpty());
    };

    auto* actions = new QGridLayout;
    outer->addLayout(actions);
    auto button = [this, actions](const char* text, const char* name, int row, int column) {
        auto* action = new QPushButton(QString::fromUtf8(text), this);
        action->setObjectName(QString::fromLatin1(name));
        action->setAutoDefault(false);
        actions->addWidget(action, row, column);
        return action;
    };
    auto* calculate = button("Estimate calibration", "estimateExtrinsics", 0, 0);
    auto* next = button("Accept and next", "robotCalibrationNext", 0, 1);
    auto* save = button("Save to library", "robotCalibrationSave", 1, 0);
    auto* saveFile = button("Save as…", "robotCalibrationSaveFile", 1, 1);
    auto* close = button("Close", "robotCalibrationClose", 2, 0);
    for (auto* action : {save, saveFile, next}) action->setVisible(guided);

    const auto snapshot = [mounts] { return mounts->snapshot(); };
    const auto state = std::make_shared<RobotCalibrationInputState>();
    state->baseline = snapshot();
    hasPendingInput_ = [state] { return state->dirty; };
    const auto canAccept = [&controller, state] {
        const auto& draft = controller.draftProfile();
        return !state->dirty && controller.canActivate() && draft->localization && !draft->localization->mounts.empty();
    };
    const auto updateActions = [&controller, state, tabs, calculate, next, save, saveFile, confirmed,
                                outdatedReview, canAccept] {
        tabs->setEnabled(!controller.busy());
        confirmed->setEnabled(!controller.busy());
        const auto& draft = controller.draftProfile();
        calculate->setEnabled(!controller.busy() && draft && draft->homography && controller.cameraSurvey());
        outdatedReview->setVisible(state->dirty && draft && draft->localization);
        const bool ready = canAccept();
        next->setEnabled(ready);
        save->setEnabled(ready && controller.canSave());
        saveFile->setEnabled(save->isEnabled());
    };
    const auto edited = [snapshot, confirmed, state, updateActions, showInputError] {
        state->dirty = snapshot() != state->baseline;
        confirmed->setChecked(false);
        showInputError({});
        updateActions();
    };
    connect(mounts, &RobotMountEditor::edited, this, edited);

    const auto refresh = [&controller, state, updateActions, status, snapshot, tabs, review, reviewTab] {
        const auto& draft = controller.draftProfile();
        const auto* result = draft && draft->localization ? &*draft->localization : nullptr;
        if (!controller.busy() && !state->pendingRevision.empty()) {
            if (result && result->revision == state->pendingRevision) {
                state->baseline = std::move(state->submitted);
                tabs->setCurrentIndex(reviewTab);
            }
            state->pendingRevision.clear();
            state->dirty = snapshot() != state->baseline;
        }
        const auto revision = result ? result->revision : std::string{};
        if (state->shownReviewRevision != revision) {
            review->setText(result ? reviewText(*result) : QStringLiteral("Estimate a calibration to see the review."));
            state->shownReviewRevision = revision;
        }
        QString message;
        if (!draft || !draft->homography) {
            message = QStringLiteral("Accept tabletop calibration to estimate robot geometry.");
        } else if (!controller.cameraSurvey()) {
            message = QStringLiteral("Apply a camera survey in Tabletop before estimating robot geometry.");
        } else if (controller.busy() || result || !state->submitted.isEmpty()) {
            message = controller.message();
        }
        if (status->text() != message) status->setText(message);
        status->setVisible(!message.isEmpty());
        updateActions();
    };
    connect(&controller, &WorkspaceCalibrationController::changed, this, refresh);
    refresh();

    connect(close, &QPushButton::clicked, this, &ElevatedLocalizationDialog::reject);
    connect(calculate, &QPushButton::clicked, this, [=, &controller, this] {
        if (!confirmed->isChecked()) {
            showInputError(QStringLiteral("Confirm your robot and tag measurements before estimating."));
            return;
        }
        ExtrinsicSolveInput input;
        const auto mountError = mounts->readMounts(input.mounts);
        if (!mountError.isEmpty()) {
            tabs->setCurrentIndex(robotTab);
            showInputError(mountError);
            return;
        }
        const auto survey = controller.cameraSurvey();
        const auto& draft = controller.draftProfile();
        if (!survey || !draft) return;
        input.survey = *survey;
        input.revision = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();

        if ((draft->localization || draft->references)
            && !confirmCalibrationLoss(this, "Replace robot calibration draft?",
                "Estimating new robot geometry can replace the current draft and invalidate fitted surveyed references."))
            return;
        if (controller.cameraSurvey() != survey || controller.busy()) return;
        state->pendingRevision = input.revision;
        state->submitted = snapshot();
        showInputError({});
        controller.calculateLocalization(std::move(input));
    });
    connect(next, &QPushButton::clicked, this, [this, &controller, canAccept] {
        if (!canAccept()) return;
        const auto revision = controller.draftProfile()->localization->revision;
        const auto& active = controller.profile();
        if (active && active->localization && active->localization->revision != revision
            && !confirmCalibrationLoss(this, "Replace active robot calibration?",
                "Accepting this calibration replaces the active robot geometry."))
            return;
        if (!canAccept() || controller.draftProfile()->localization->revision != revision) return;
        controller.activate();
        accept();
    });
    connect(saveFile, &QPushButton::clicked, this, [this, &controller, canAccept] {
        const auto file = chooseProfileFile(this, ProfileFileKind::Workspace, QFileDialog::AcceptSave);
        if (!file.isEmpty() && canAccept()) controller.save(file);
    });
    connect(save, &QPushButton::clicked, this, [&controller, this, canAccept] {
        if (canAccept() && controller.canSave()
            && confirmCalibrationLoss(this, "Save calibration profile?",
                "Saving replaces any stored calibration for this workspace and camera.")
            && canAccept())
            controller.save();
    });
}

void ElevatedLocalizationDialog::showLiveFrame(FramePtr frame)
{
    if (livePreview_) livePreview_->setFrame(std::move(frame));
}

void ElevatedLocalizationDialog::reject()
{
    if (!hasPendingInput_ || !hasPendingInput_()
        || confirmCalibrationLoss(this, "Discard robot calibration edits?", "Closing discards unsubmitted robot mount edits."))
        QDialog::reject();
}
} // namespace micro_robot
