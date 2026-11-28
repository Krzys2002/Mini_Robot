#include "ui/ElevatedLocalizationDialog.hpp"
#include "ui/CalibrationForm.hpp"
#include "ui/ProfileFileDialog.hpp"
#include "ui/RobotMountEditor.hpp"
#include "ui/SurveyPointEditor.hpp"

#include <QCheckBox>
#include <QGroupBox>
#include <QLabel>
#include <QMessageBox>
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

QFormLayout* addFormGroup(QVBoxLayout& layout, const QString& title)
{
    auto* group = new QGroupBox(title);
    auto* form = new QFormLayout(group);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    layout.addWidget(group);
    return form;
}

} // namespace

ElevatedLocalizationDialog::ElevatedLocalizationDialog(WorkspaceCalibrationController& controller, QWidget* parent, bool guided)
    : QDialog(parent)
{
    setWindowTitle(QStringLiteral("Robot calibration"));
    resize(860, 800);
    auto* outer = new QVBoxLayout(this);
    auto* intro = new QLabel(QStringLiteral("Measure each robot, provide the camera survey, then review the result before accepting it."), this);
    intro->setWordWrap(true);
    outer->addWidget(intro);
    auto* tabs = new QTabWidget(this);
    tabs->setObjectName(QStringLiteral("robotCalibrationTabs"));
    outer->addWidget(tabs, 1);

    auto* robotPage = new QScrollArea(tabs);
    robotPage->setWidgetResizable(true);
    const auto& initial = controller.draftProfile();
    auto* mounts = new RobotMountEditor(initial && initial->localization ? initial->localization->mounts : std::vector<RobotMount>{}, robotPage);
    robotPage->setWidget(mounts);
    const int robotTab = tabs->addTab(robotPage, QStringLiteral("Robot geometry"));

    auto* surveyPage = new QScrollArea(tabs);
    surveyPage->setWidgetResizable(true);
    auto* surveyBody = new QWidget(surveyPage);
    auto* surveyLayout = new QVBoxLayout(surveyBody);
    surveyPage->setWidget(surveyBody);
    const int surveyTab = tabs->addTab(surveyPage, QStringLiteral("Camera survey"));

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

    auto* form = addFormGroup(*surveyLayout, QStringLiteral("Reference surface"));
    auto* inputs = new CalibrationForm(this);
    auto* surface = inputs->number(*form, "referenceSurfaceHeight", "Reference surface height above table (m)", 0, MaximumSurveyEntryMeters);
    auto* board = inputs->number(*form, "referenceBoardThickness", "Board thickness (m)", 0, MaximumSurveyEntryMeters);
    auto* backing = inputs->number(*form, "referenceBackingThickness", "Backing thickness (m)", 0, MaximumSurveyEntryMeters);
    auto* method = new QLineEdit(surveyBody);
    method->setObjectName("extrinsicSurveyMethod");
    form->addRow("Survey method or evidence ID", method);
    inputs->watch(method, [method] { return method->text(); }, [method] {
        if (method->text().trimmed().isEmpty()) return QStringLiteral("Enter the survey method.");
        if (method->text().toUtf8().size() > static_cast<qsizetype>(MaximumGeometryNoteBytes))
            return QStringLiteral("The survey method exceeds the supported length.");
        return QString{};
    });

    auto* referenceGroup = new QGroupBox(QStringLiteral("Survey reference points"), surveyBody);
    auto* referenceLayout = new QVBoxLayout(referenceGroup);
    auto* references = new SurveyPointEditor(initial && initial->localization
        ? initial->localization->survey.references : std::vector<ExtrinsicReference>{}, referenceGroup);
    auto* importTabletop = new QPushButton(QStringLiteral("Import tabletop points…"), referenceGroup);
    importTabletop->setObjectName(QStringLiteral("importTabletopSurveyPoints"));
    importTabletop->setAutoDefault(false);
    referenceLayout->addWidget(importTabletop, 0, Qt::AlignLeft);
    auto* importStatus = new QLabel(referenceGroup);
    importStatus->setObjectName(QStringLiteral("tabletopSurveyImportStatus"));
    importStatus->setWordWrap(true);
    importStatus->hide();
    referenceLayout->addWidget(importStatus);
    referenceLayout->addWidget(references);
    surveyLayout->insertWidget(0, referenceGroup);

    const auto tabletopSource = [&controller]() -> std::shared_ptr<const WorkspaceAcquisitionRecord> {
        const auto& draft = controller.draftProfile();
        const auto& acquisition = controller.draftAcquisition();
        if (controller.busy() || !draft || !draft->homography || !acquisition || draft->acquisitionId != acquisition->id)
            return {};
        return acquisition;
    };
    connect(importTabletop, &QPushButton::clicked, this, [this, tabletopSource, references, surface, importStatus] {
        const auto acquisition = tabletopSource();
        if (!acquisition) return;
        const auto report = [importStatus](const QString& message) {
            importStatus->setText(message);
            importStatus->show();
        };
        if (references->hasPendingEdit()) {
            report(QStringLiteral("Finish or clear the current point entry before importing."));
            return;
        }
        const auto points = tabletopSurveyCandidates(*acquisition);
        if (points.empty()) {
            report(QStringLiteral("No retained tabletop detections have an eligible point with a measured surface height."));
            return;
        }
        const auto checks = std::count_if(points.begin(), points.end(), [](const auto& point) { return point.check; });
        auto message = QStringLiteral("Import up to %1 Fit and %2 Check points from saved tabletop detections? "
                                      "Use them only if the camera and workspace have stayed in the same position.")
            .arg(points.size() - static_cast<std::size_t>(checks)).arg(checks);
        if (checks)
            message += QStringLiteral("\n\nConfirm that each imported Check anchor was measured independently of the Fit placements.");
        if (QMessageBox::question(this, QStringLiteral("Import tabletop survey points"), message,
                                 QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
            return;
        if (acquisition != tabletopSource()) {
            report(QStringLiteral("The tabletop dataset changed. Review it and try again."));
            return;
        }
        const auto added = references->appendPoints(points, CalibrationForm::value(surface, 0));
        report(added ? QStringLiteral("Added %1 points. Review their coordinates and add any remaining survey points.").arg(added)
                     : QStringLiteral("No points added. Check for duplicates, an open point entry, or the point limit."));
    });

    auto* limits = addFormGroup(*surveyLayout, QStringLiteral("Validation limits"));
    auto* pixelLimit = inputs->number(*limits, "extrinsicPixelLimit", "Maximum reprojection error (px)",
                                      0, MaximumSurveyPixelLimit, DefaultExtrinsicPixelLimit);
    auto* axisLimit = inputs->number(*limits, "extrinsicAxisLimit", "Maximum held-out error per axis (m)",
                                     0, MaximumSurveyEntryMeters, DefaultExtrinsicAxisLimitMeters);
    surveyLayout->addStretch();

    auto* confirmed = new QCheckBox("I measured the robot and tag placement and surveyed Check points independently.", this);
    confirmed->setObjectName("surveyMeasurementsConfirmed");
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

    auto* actions = new QHBoxLayout;
    outer->addLayout(actions);
    auto button = [this, actions](const char* text, const char* name) {
        auto* action = new QPushButton(QString::fromUtf8(text), this);
        action->setObjectName(QString::fromLatin1(name));
        action->setAutoDefault(false);
        actions->addWidget(action);
        return action;
    };
    auto* calculate = button("Estimate calibration", "estimateExtrinsics");
    auto* save = button("Save to library", "robotCalibrationSave");
    auto* saveFile = button("Save as…", "robotCalibrationSaveFile");
    auto* close = button("Close", "robotCalibrationClose");
    auto* next = button("Accept and next", "robotCalibrationNext");
    for (auto* action : {save, saveFile, next}) action->setVisible(guided);

    if (initial && initial->localization) {
        const auto& survey = initial->localization->survey;
        CalibrationForm::setValue(surface, survey.surfaceHeightMeters);
        CalibrationForm::setValue(board, survey.boardThicknessMeters);
        CalibrationForm::setValue(backing, survey.backingThicknessMeters);
        CalibrationForm::setValue(pixelLimit, survey.maximumReprojectionPixels);
        CalibrationForm::setValue(axisLimit, survey.maximumCheckAxisMeters);
        method->setText(QString::fromStdString(survey.measurementMethod));
    }

    const auto snapshot = [inputs, mounts, references] {
        auto values = inputs->snapshot();
        values.append(mounts->snapshot());
        values.append(references->snapshot());
        return values;
    };
    const auto state = std::make_shared<RobotCalibrationInputState>();
    state->baseline = snapshot();
    hasPendingInput_ = [state] { return state->dirty; };
    const auto canAccept = [&controller, state] {
        const auto& draft = controller.draftProfile();
        return !state->dirty && controller.canActivate() && draft->localization && !draft->localization->mounts.empty();
    };
    const auto updateActions = [&controller, state, tabs, calculate, next, save, saveFile, confirmed,
                                outdatedReview, canAccept, importTabletop, tabletopSource] {
        tabs->setEnabled(!controller.busy());
        confirmed->setEnabled(!controller.busy());
        importTabletop->setEnabled(static_cast<bool>(tabletopSource()));
        const auto& draft = controller.draftProfile();
        calculate->setEnabled(!controller.busy() && draft && draft->homography);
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
    for (auto* field : {surface, board, backing, pixelLimit, axisLimit, method})
        connect(field, &QLineEdit::textChanged, this, edited);
    connect(references, &SurveyPointEditor::edited, this, edited);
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
        if (references->hasPendingEdit()) {
            tabs->setCurrentIndex(surveyTab);
            showInputError(QStringLiteral("Add or update the current survey point, or clear the entry before estimating."));
            return;
        }
        if (!confirmed->isChecked()) {
            showInputError(QStringLiteral("Confirm your robot and independent Check measurements before estimating."));
            return;
        }
        ExtrinsicSolveInput input;
        const auto mountError = mounts->readMounts(input.mounts);
        if (!mountError.isEmpty()) {
            tabs->setCurrentIndex(robotTab);
            showInputError(mountError);
            return;
        }
        const auto error = inputs->validate();
        if (!error.isEmpty()) {
            tabs->setCurrentIndex(surveyTab);
            showInputError(error);
            return;
        }

        input.revision = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
        auto& survey = input.survey;
        survey.surfaceHeightMeters = CalibrationForm::value(surface);
        survey.boardThicknessMeters = CalibrationForm::value(board);
        survey.backingThicknessMeters = CalibrationForm::value(backing);
        survey.maximumReprojectionPixels = CalibrationForm::value(pixelLimit, DefaultExtrinsicPixelLimit);
        survey.maximumCheckAxisMeters = CalibrationForm::value(axisLimit, DefaultExtrinsicAxisLimitMeters);
        survey.measurementMethod = method->text().toStdString();
        survey.references = references->points();
        const auto& draft = controller.draftProfile();
        if (!draft) return;
        if (const auto surveyError = validateExtrinsicSurvey(survey, draft->intrinsics); !surveyError.empty()) {
            tabs->setCurrentIndex(surveyTab);
            showInputError(QString::fromStdString(surveyError));
            return;
        }

        if ((draft->localization || draft->references)
            && !confirmCalibrationLoss(this, "Replace robot calibration draft?",
                "Estimating new robot geometry can replace the current draft and invalidate fitted surveyed references."))
            return;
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

void ElevatedLocalizationDialog::reject()
{
    if (!hasPendingInput_ || !hasPendingInput_()
        || confirmCalibrationLoss(this, "Discard robot calibration edits?", "Closing discards unsubmitted robot survey and mount edits."))
        QDialog::reject();
}
} // namespace micro_robot
