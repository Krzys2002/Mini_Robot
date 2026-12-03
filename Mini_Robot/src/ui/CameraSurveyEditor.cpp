#include "ui/CameraSurveyEditor.hpp"

#include "app/WorkspaceCalibrationController.hpp"
#include "ui/CalibrationForm.hpp"
#include "ui/SurveyPointEditor.hpp"

#include <QCheckBox>
#include <QGroupBox>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include <algorithm>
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
        apply_->setEnabled(hasPendingEdits());
    };
    for (auto* field : {surface_, board_, backing_, method_, pixelLimit_, axisLimit_})
        connect(field, &QLineEdit::textChanged, this, edited);
    connect(points_, &SurveyPointEditor::edited, this, edited);
    connect(import_, &QPushButton::clicked, this, &CameraSurveyEditor::importTabletopPoints);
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
}

void CameraSurveyEditor::refresh()
{
    const auto& draft = controller_.draftProfile();
    const bool hasTransform = draft && draft->homography;
    if (shownSurvey_ != controller_.cameraSurvey() || hasTransform != !shownBinding_.empty()) {
        discardEdits();
    } else if (shownReferencesRevision_ != controller_.referencesRevision()) {
        shownReferencesRevision_ = controller_.referencesRevision();
        if (hasTransform && tabletopProfileBinding(*draft) != shownBinding_)
            discardEdits();
    }
    body_->setEnabled(hasTransform && !controller_.busy());
    const auto& acquisition = controller_.draftAcquisition();
    import_->setEnabled(hasTransform && acquisition && draft->acquisitionId == acquisition->id);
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
    const auto status = !hasTransform ? QStringLiteral("Calculate the tabletop transform to enter the camera survey.")
        : solved ? QStringLiteral("Review the points and validated camera result for this tabletop.")
        : shownSurvey_ ? QStringLiteral("Survey applied. Estimate the calibration in Robot to validate it and save the result.")
        : QStringLiteral("Import measured tabletop points or enter Fit and independent Check points manually, then apply the survey.");
    if (status_->text() != status) status_->setText(status);
}

bool CameraSurveyEditor::applyEdits()
{
    if (!hasPendingEdits()) return true;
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
    ExtrinsicSurvey survey;
    survey.surfaceHeightMeters = CalibrationForm::value(surface_);
    survey.boardThicknessMeters = CalibrationForm::value(board_);
    survey.backingThicknessMeters = CalibrationForm::value(backing_);
    survey.maximumReprojectionPixels = CalibrationForm::value(pixelLimit_, DefaultExtrinsicPixelLimit);
    survey.maximumCheckAxisMeters = CalibrationForm::value(axisLimit_, DefaultExtrinsicAxisLimitMeters);
    survey.measurementMethod = method_->text().toStdString();
    survey.references = points_->points();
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
    const auto rejected = controller_.stageCameraSurvey(std::move(survey));
    showError(rejected);
    return rejected.isEmpty();
}

void CameraSurveyEditor::importTabletopPoints()
{
    const auto acquisition = controller_.draftAcquisition();
    const auto& draft = controller_.draftProfile();
    if (!acquisition || !draft || draft->acquisitionId != acquisition->id || controller_.busy()) return;
    const auto report = [this](const QString& message) {
        importStatus_->setText(message);
        importStatus_->show();
    };
    if (points_->hasPendingEdit()) {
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
    if (acquisition != controller_.draftAcquisition() || !draft ||
        draft->acquisitionId != acquisition->id || controller_.busy()) {
        report(QStringLiteral("The tabletop dataset changed. Review it and try again."));
        return;
    }
    const auto added = points_->appendPoints(points, CalibrationForm::value(surface_, 0));
    report(added ? QStringLiteral("Added %1 points. Review their coordinates and add any remaining survey points.").arg(added)
                 : QStringLiteral("No points added. Check for duplicates, an open point entry, or the point limit."));
}
} // namespace micro_robot
