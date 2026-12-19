#include "ui/WorkspaceDialog.hpp"
#include "ui/CameraSurveyEditor.hpp"

#include "app/WorkspaceCalibrationController.hpp"
#include "ui/CalibrationForm.hpp"
#include "ui/SurveyPointEditor.hpp"

#include <QCheckBox>
#include <QGroupBox>
#include <QLabel>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QScopedValueRollback>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <string_view>

namespace micro_robot {
namespace {
QFormLayout* addFormGroup(QVBoxLayout& layout, const QString& title)
{
    auto* group = new QGroupBox(title);
    auto* form = new QFormLayout(group);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    layout.addWidget(group);
    return form;
}
}

CameraSurveyEditor::CameraSurveyEditor(WorkspaceCalibrationController& controller, QWidget* parent)
    : QWidget(parent), controller_(controller)
{
    setObjectName(QStringLiteral("tabletopCameraSurvey"));
    auto* layout = new QVBoxLayout(this);
    status_ = new QLabel(this);
    status_->setWordWrap(true);
    layout->addWidget(status_);
    reload_ = new QPushButton(QStringLiteral("Reload camera survey…"), this);
    reload_->setObjectName(QStringLiteral("reloadCameraSurvey"));
    layout->addWidget(reload_, 0, Qt::AlignLeft);
    connect(reload_, &QPushButton::clicked, this, [this] {
        if (!confirmCalibrationLoss(this, "Discard camera survey edits?",
            "Reloading the survey for the current tabletop calibration discards your unapplied edits.")) return;
        discardEdits();
        refresh();
    });
    result_ = new QLabel(this);
    result_->setObjectName(QStringLiteral("tabletopCameraSurveyResult"));
    result_->setTextFormat(Qt::PlainText);
    result_->setWordWrap(true);
    result_->hide();
    layout->addWidget(result_);
    body_ = new QWidget(this);
    layout->addWidget(body_);
    auto* fields = new QVBoxLayout(body_);
    fields->setContentsMargins(0, 0, 0, 0);

    auto* pointGroup = new QGroupBox(QStringLiteral("Survey reference points"), body_);
    auto* pointLayout = new QVBoxLayout(pointGroup);
    import_ = new QPushButton(QStringLiteral("Import tabletop points…"), pointGroup);
    import_->setObjectName(QStringLiteral("importTabletopSurveyPoints"));
    import_->setAutoDefault(false);
    pointLayout->addWidget(import_, 0, Qt::AlignLeft);
    importStatus_ = new QLabel(pointGroup);
    importStatus_->setObjectName(QStringLiteral("tabletopSurveyImportStatus"));
    importStatus_->setWordWrap(true);
    pointLayout->addWidget(importStatus_);
    points_ = new SurveyPointEditor({}, pointGroup);
    pointLayout->addWidget(points_);
    fields->addWidget(pointGroup);

    form_ = new CalibrationForm(this);
    auto* surfaceForm = addFormGroup(*fields, QStringLiteral("Reference surface"));
    surface_ = form_->number(*surfaceForm, "referenceSurfaceHeight", "Reference surface height above table (m)", 0, MaximumSurveyEntryMeters);
    board_ = form_->number(*surfaceForm, "referenceBoardThickness", "Board thickness (m)", 0, MaximumSurveyEntryMeters);
    backing_ = form_->number(*surfaceForm, "referenceBackingThickness", "Backing thickness (m)", 0, MaximumSurveyEntryMeters);
    method_ = new QLineEdit(body_);
    method_->setObjectName("extrinsicSurveyMethod");
    surfaceForm->addRow("Survey method or evidence ID", method_);
    form_->watch(method_, [this] { return method_->text(); }, [this] {
        if (method_->text().trimmed().isEmpty()) return QStringLiteral("Enter the survey method.");
        if (method_->text().toUtf8().size() > static_cast<qsizetype>(MaximumGeometryNoteBytes))
            return QStringLiteral("The survey method exceeds the supported length.");
        return QString{};
    });

    auto* limits = addFormGroup(*fields, QStringLiteral("Validation limits"));
    pixelLimit_ = form_->number(*limits, "extrinsicPixelLimit", "Maximum reprojection error (px)", 0,
                               MaximumSurveyPixelLimit, DefaultExtrinsicPixelLimit);
    axisLimit_ = form_->number(*limits, "extrinsicAxisLimit", "Maximum Check error per axis (m)", 0,
                              MaximumSurveyEntryMeters, DefaultExtrinsicAxisLimitMeters);
    confirmed_ = new QCheckBox(QStringLiteral("I verified the surface and independent Check points"), body_);
    confirmed_->setToolTip(QStringLiteral("Confirm that you measured the reference surface and surveyed the Check points independently."));
    confirmed_->setObjectName(QStringLiteral("surveyMeasurementsConfirmed"));
    fields->addWidget(confirmed_);
    auto* estimate = new QPushButton(QStringLiteral("Preview camera position"), body_);
    estimate->setObjectName(QStringLiteral("previewCameraPosition"));
    estimate->setAutoDefault(false);
    estimate->setToolTip(QStringLiteral("Estimate the camera's workspace X, Y and Z from the Fit points. Compare with your measured camera position."));
    fields->addWidget(estimate, 0, Qt::AlignLeft);
    positionPreview_ = new QLabel(body_);
    positionPreview_->setObjectName(QStringLiteral("cameraPositionPreview"));
    positionPreview_->setTextFormat(Qt::PlainText);
    positionPreview_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    positionPreview_->setWordWrap(true);
    fields->addWidget(positionPreview_);
    error_ = new QLabel(body_);
    error_->setObjectName(QStringLiteral("cameraSurveyInputError"));
    error_->setTextFormat(Qt::PlainText);
    error_->setWordWrap(true);
    fields->addWidget(error_);
    apply_ = new QPushButton(QStringLiteral("Apply camera survey"), body_);
    apply_->setObjectName(QStringLiteral("applyCameraSurvey"));
    apply_->setAutoDefault(false);
    fields->addWidget(apply_, 0, Qt::AlignLeft);
    layout->addStretch();

    const auto edited = [this] {
        confirmed_->setChecked(false);
        showError({});
        positionPreview_->clear();
        positionPreview_->hide();
        apply_->setEnabled(hasPendingEdits());
    };
    for (auto* field : {surface_, board_, backing_, method_, pixelLimit_, axisLimit_})
        connect(field, &QLineEdit::textChanged, this, edited);
    connect(points_, &SurveyPointEditor::edited, this, edited);
    connect(import_, &QPushButton::clicked, this, &CameraSurveyEditor::importTabletopPoints);
    connect(estimate, &QPushButton::clicked, this, &CameraSurveyEditor::previewCameraPosition);
    connect(apply_, &QPushButton::clicked, this, [this] { applyEdits(); });
    connect(&controller_, &WorkspaceCalibrationController::changed, this, &CameraSurveyEditor::refresh);
    discardEdits();
    refresh();
}

QStringList CameraSurveyEditor::snapshot() const
{
    auto values = form_->snapshot();
    values.append(points_->snapshot());
    return values;
}

bool CameraSurveyEditor::hasPendingEdits() const
{
    return snapshot() != baseline_;
}

void CameraSurveyEditor::showError(const QString& error)
{
    error_->setText(error);
    error_->setVisible(!error.isEmpty());
}

void CameraSurveyEditor::discardEdits()
{
    contextChanged_ = false;
    reload_->hide();
    shownSurvey_ = controller_.cameraSurvey();
    const auto& draft = controller_.draftProfile();
    shownBinding_ = draft && draft->homography ? tabletopProfileBinding(*draft) : std::string{};
    shownReferencesRevision_ = controller_.referencesRevision();
    const auto resetField = [this](QLineEdit* field, double ExtrinsicSurvey::* member) {
        const QSignalBlocker block(field);
        field->setStyleSheet({});
        field->setToolTip({});
        if (shownSurvey_) CalibrationForm::setValue(field, shownSurvey_.get()->*member);
        else field->clear();
    };
    resetField(surface_, &ExtrinsicSurvey::surfaceHeightMeters);
    resetField(board_, &ExtrinsicSurvey::boardThicknessMeters);
    resetField(backing_, &ExtrinsicSurvey::backingThicknessMeters);
    resetField(pixelLimit_, &ExtrinsicSurvey::maximumReprojectionPixels);
    resetField(axisLimit_, &ExtrinsicSurvey::maximumCheckAxisMeters);
    const QSignalBlocker methodBlock(method_), pointsBlock(points_);
    method_->setText(shownSurvey_ ? QString::fromStdString(shownSurvey_->measurementMethod) : QString{});
    method_->setStyleSheet({});
    method_->setToolTip({});
    points_->setPoints(shownSurvey_ ? shownSurvey_->references : std::vector<ExtrinsicReference>{});
    baseline_ = snapshot();
    apply_->setEnabled(false);
    confirmed_->setChecked(false);
    showError({});
    importStatus_->hide();
    positionPreview_->clear();
    positionPreview_->hide();
}

void CameraSurveyEditor::refresh()
{
    const auto& draft = controller_.draftProfile();
    const bool hasTransform = draft && draft->homography;
    const auto referencesRevision = controller_.referencesRevision();
    const bool bindingChanged = hasTransform && shownReferencesRevision_ != referencesRevision
        && tabletopProfileBinding(*draft) != shownBinding_;
    if (shownSurvey_ != controller_.cameraSurvey() || hasTransform != !shownBinding_.empty() || bindingChanged) {
        if (hasPendingEdits() && !applying_) {
            contextChanged_ = true;
        } else {
            discardEdits();
        }
    }
    if (!contextChanged_) shownReferencesRevision_ = referencesRevision;
    reload_->setVisible(contextChanged_);
    reload_->setEnabled(!controller_.busy());
    body_->setEnabled(hasTransform && !controller_.busy() && !contextChanged_);
    const auto& acquisition = controller_.draftAcquisition();
    import_->setEnabled(hasTransform && (draft->boundary || (acquisition && draft->acquisitionId == acquisition->id)));
    const auto* solved = draft && draft->localization ? &*draft->localization : nullptr;
    const std::string_view revision = solved ? std::string_view{solved->revision} : std::string_view{};
    if (shownResultRevision_ != revision) {
        shownResultRevision_ = revision;
        result_->setVisible(solved);
        if (solved) {
            const auto& survey = solved->survey;
            const auto checks = std::count_if(survey.references.begin(), survey.references.end(),
                [](const auto& reference) { return reference.check; });
            auto text = QStringLiteral("Validated camera survey (last estimate): %1 Fit and %2 independent Check points. Limits: %3 px reprojection, %4 m per Check axis.")
                .arg(survey.references.size() - static_cast<std::size_t>(checks)).arg(checks)
                .arg(survey.maximumReprojectionPixels).arg(survey.maximumCheckAxisMeters);
            if (const auto position = cameraWorldPosition(*solved))
                text += QStringLiteral("\nCamera position in workspace (X, Y, Z): (%1, %2, %3) m.")
                    .arg((*position)[0], 0, 'g', 6).arg((*position)[1], 0, 'g', 6).arg((*position)[2], 0, 'g', 6);
            result_->setText(text);
        } else {
            result_->clear();
        }
    }
    const auto status = contextChanged_
        ? QStringLiteral("The tabletop calibration or applied survey changed. Your unapplied edits are shown below. Reload the camera survey before editing or applying points.")
        : !hasTransform ? QStringLiteral("Calculate the tabletop transform to enter the camera survey.")
        : solved ? QStringLiteral("Review the points and validated camera result for this tabletop.")
        : shownSurvey_ ? QStringLiteral("Survey applied. Estimate the calibration in Robot to validate it and save the result.")
        : QStringLiteral("Import measured tabletop points or enter Fit and independent Check points manually, then apply the survey.");
    if (status_->text() != status) status_->setText(status);
}

ExtrinsicSurvey CameraSurveyEditor::readSurvey() const
{
    ExtrinsicSurvey survey;
    survey.surfaceHeightMeters = CalibrationForm::value(surface_);
    survey.boardThicknessMeters = CalibrationForm::value(board_);
    survey.backingThicknessMeters = CalibrationForm::value(backing_);
    survey.maximumReprojectionPixels = CalibrationForm::value(pixelLimit_, DefaultExtrinsicPixelLimit);
    survey.maximumCheckAxisMeters = CalibrationForm::value(axisLimit_, DefaultExtrinsicAxisLimitMeters);
    survey.measurementMethod = method_->text().toStdString();
    survey.references = points_->points();
    return survey;
}

void CameraSurveyEditor::previewCameraPosition()
{
    if (points_->hasPendingEdit()) {
        showError(QStringLiteral("Add or update the current survey point, or clear the entry before estimating."));
        return;
    }
    if (const auto error = form_->validate(); !error.isEmpty()) {
        showError(error);
        return;
    }
    showError({});
    positionPreview_->hide();
    const auto inputs = snapshot();
    controller_.estimateCameraPosition(readSurvey(), [editor = QPointer<CameraSurveyEditor>{this}, inputs](CameraPositionOutcome outcome) {
        if (!editor || editor->snapshot() != inputs) return;
        auto* label = editor->positionPreview_;
        if (outcome.estimate) {
            const auto& [x, y, z] = outcome.estimate->positionMeters;
            label->setText(QStringLiteral("Estimated camera position from Fit points · X %1 m · Y %2 m · Z %3 m above the tabletop\nFit reprojection RMS: %4 px. Compare with your measured camera position. Independent Check points are required to validate the survey.")
                .arg(x, 0, 'g', 6).arg(y, 0, 'g', 6).arg(z, 0, 'g', 6).arg(outcome.estimate->fitRmsPixels, 0, 'g', 4));
        } else {
            label->setText(QStringLiteral("Camera position estimate rejected: %1").arg(QString::fromStdString(outcome.error)));
        }
        label->show();
    });
}

bool CameraSurveyEditor::applyEdits()
{
    if (!hasPendingEdits()) return true;
    if (contextChanged_) return false;
    if (points_->hasPendingEdit()) {
        showError(QStringLiteral("Add or update the current survey point, or clear the entry before applying."));
        return false;
    }
    const auto error = form_->validate();
    if (!error.isEmpty()) {
        showError(error);
        return false;
    }
    if (!confirmed_->isChecked()) {
        showError(QStringLiteral("Confirm the reference surface and independent Check measurements before applying."));
        return false;
    }
    auto survey = readSurvey();
    const auto& draft = controller_.draftProfile();
    if (!draft || controller_.busy()) return false;
    if (const auto invalid = validateExtrinsicSurvey(survey, draft->intrinsics); !invalid.empty()) {
        showError(QString::fromStdString(invalid));
        return false;
    }
    const auto binding = tabletopProfileBinding(*draft);
    const auto previousSurvey = controller_.cameraSurvey();
    if ((previousSurvey || draft->localization || draft->references) &&
        !confirmCalibrationLoss(this, "Replace camera survey?",
            draft->localization || draft->references
                ? QStringLiteral("This replaces the applied camera survey and clears any draft Robot and surveyed reference calibrations.")
                : QStringLiteral("This replaces the previously applied camera survey.")))
        return false;
    if (!draft || tabletopProfileBinding(*draft) != binding || controller_.cameraSurvey() != previousSurvey)
        return false;
    const QScopedValueRollback applying(applying_, true);
    const auto rejected = controller_.stageCameraSurvey(std::move(survey));
    showError(rejected);
    return rejected.isEmpty();
}

void CameraSurveyEditor::importTabletopPoints()
{
    const auto acquisition = controller_.draftAcquisition();
    const auto& draft = controller_.draftProfile();
    if (!draft || !draft->homography || controller_.busy()) return;
    const bool hasBoardData = acquisition && draft->acquisitionId == acquisition->id;
    const auto report = [this](const QString& message) {
        importStatus_->setText(message);
        importStatus_->show();
    };
    if (points_->hasPendingEdit()) {
        report(QStringLiteral("Finish or clear the current point entry before importing."));
        return;
    }
    const double surfaceHeight = CalibrationForm::value(surface_, 0);
    if (!std::isfinite(surfaceHeight) || surfaceHeight < 0 || surfaceHeight > MaximumSurveyEntryMeters) {
        report(QStringLiteral("Enter a valid reference surface height before importing points."));
        return;
    }
    const double sharedHeight = CalibrationForm::value(surface_);
    const auto& method = method_->text();
    const bool hasSharedMeasurement = std::isfinite(sharedHeight) && sharedHeight >= 0
        && sharedHeight <= MaximumSurveyEntryMeters && !method.trimmed().isEmpty()
        && method.toUtf8().size() <= static_cast<qsizetype>(MaximumGeometryNoteBytes);
    const auto fallbackHeight = hasSharedMeasurement ? std::optional{sharedHeight} : std::nullopt;
    const auto recorded = hasBoardData ? tabletopSurveyCandidates(*acquisition, {}, points_->points()) : std::vector<ExtrinsicReference>{};
    const auto board = hasBoardData && hasSharedMeasurement
        ? tabletopSurveyCandidates(*acquisition, fallbackHeight, points_->points()) : recorded;
    auto selected = selectTabletopSurveyImport(*draft, board, points_->points(), surfaceHeight);
    auto survey = points_->points();
    survey.insert(survey.end(), selected.points.begin(), selected.points.end());
    std::size_t heldOutCount = 0;
    bool heldOutUsesSharedHeight = false;
    if (hasBoardData && std::count_if(survey.begin(), survey.end(), [](const auto& point) { return point.check; })
                        < static_cast<std::ptrdiff_t>(TabletopSurveyImportPointsPerRole)) {
        const auto candidates = tabletopSurveyHeldOutCandidates(*acquisition, fallbackHeight, survey);
        const auto heldOut = selectTabletopSurveyImport(*draft, candidates, survey, surfaceHeight);
        heldOutCount = heldOut.points.size();
        if (heldOutCount && hasSharedMeasurement) {
            const auto measured = tabletopSurveyHeldOutCandidates(*acquisition, {}, survey);
            heldOutUsesSharedHeight = std::any_of(heldOut.points.begin(), heldOut.points.end(), [&](const auto& point) {
                return std::none_of(measured.begin(), measured.end(), [&](const auto& other) {
                    return point.image.u == other.image.u && point.image.v == other.image.v;
                });
            });
        }
        selected.points.insert(selected.points.end(), heldOut.points.begin(), heldOut.points.end());
    }
    const auto heightHelp = hasBoardData && !hasSharedMeasurement
        ? QStringLiteral(" To reuse captures with missing heights, enter their measured shared corner height and survey method in Reference surface.")
        : QString{};
    if (selected.points.empty()) {
        report(QStringLiteral("No points added. The survey already has enough points per role, or eligible points are missing or already present.") + heightHelp);
        return;
    }
    const auto checks = static_cast<std::size_t>(std::count_if(selected.points.begin(), selected.points.end(),
        [](const auto& point) { return point.check; }));
    const auto fits = selected.points.size() - checks;
    auto message = QStringLiteral("Import %1 Fit and %2 Check points from the saved tabletop calibration? "
                                  "Use them only if the camera and workspace have stayed in the same position.")
        .arg(fits).arg(checks);
    if (selected.boundaryCount > 0)
        message += QStringLiteral("\n\nConfirm that the imported boundary corners (C1–C4) are on the tabletop surface at Z = 0 m.");
    if (board.size() > recorded.size() || heldOutUsesSharedHeight)
        message += QStringLiteral("\n\nFor any imported board placement with no recorded height, confirm that its measured corner height was %1 m.")
            .arg(workspaceLengthText(sharedHeight));
    if (heldOutCount)
        message += QStringLiteral("\n\n%1 Check points come from board captures held out of the camera Fit (up to three corners per capture). Confirm their tabletop anchors, board orientation and square spacing were measured independently of the Fit.").arg(heldOutCount);
    if (checks > heldOutCount)
        message += QStringLiteral("\n\nConfirm that each imported Check anchor was measured independently of the Fit placements.");
    if (!checks)
        message += QStringLiteral("\n\nNo measured captures could be held out for Checks.")
            + (heightHelp.isEmpty() ? QStringLiteral(" Import separate Check-only placements or enter independent Check points manually.")
                                    : heightHelp + QStringLiteral(" You can also import Check-only placements."));
    const auto binding = tabletopProfileBinding(*draft);
    const auto inputs = snapshot();
    if (workspaceMessage(this, QMessageBox::Question, QStringLiteral("Import tabletop survey points"), message,
                             QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
        return;
    if (contextChanged_ || acquisition != controller_.draftAcquisition() || !draft ||
        tabletopProfileBinding(*draft) != binding || snapshot() != inputs || controller_.busy()) {
        report(QStringLiteral("The tabletop dataset changed. Review it and try again."));
        return;
    }
    const auto added = points_->appendPoints(selected.points, surfaceHeight);
    if (!added) {
        report(QStringLiteral("No points added. Check for duplicates, an open point entry, or the point limit."));
        return;
    }
    const auto totalChecks = static_cast<std::size_t>(std::count_if(points_->points().begin(), points_->points().end(),
        [](const auto& point) { return point.check; }));
    const auto totalFits = points_->points().size() - totalChecks;
    const auto missing = [](std::size_t count) {
        return TabletopSurveyImportPointsPerRole - std::min(count, TabletopSurveyImportPointsPerRole);
    };
    auto summary = QStringLiteral("Added %1 Fit and %2 Check points.").arg(fits).arg(checks);
    if (missing(totalFits) || missing(totalChecks))
        summary += QStringLiteral(" To reach six per role, add %1 Fit and %2 independent Check points.")
            .arg(missing(totalFits)).arg(missing(totalChecks));
    report(summary + heightHelp);
}
} // namespace micro_robot
