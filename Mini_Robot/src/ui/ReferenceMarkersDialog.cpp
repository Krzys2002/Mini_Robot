#include "ui/ReferenceMarkersDialog.hpp"

#include "ui/CalibrationForm.hpp"
#include "ui/ProfileFileDialog.hpp"
#include "ui/ReferenceRegistryEditor.hpp"

#include <QCheckBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QTabWidget>
#include <QVBoxLayout>

#include <array>
#include <locale>
#include <sstream>

namespace micro_robot {
namespace {
struct ReferenceCalibrationInputState {
    QStringList baseline;
    std::string registryRevision;
    bool dirty{};
    bool loading{};
};

QLabel* addLabel(QVBoxLayout& layout, const QString& text)
{
    auto* label = new QLabel(text);
    label->setWordWrap(true);
    label->setTextFormat(Qt::PlainText);
    label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    layout.addWidget(label);
    return label;
}

QVBoxLayout* addPage(QTabWidget& tabs, const QString& title)
{
    auto* scroll = new QScrollArea(&tabs);
    scroll->setWidgetResizable(true);
    auto* body = new QWidget;
    auto* layout = new QVBoxLayout(body);
    scroll->setWidget(body);
    tabs.addTab(scroll, title);
    return layout;
}

QString reviewText(const ReferenceConfiguration* configuration, bool validated)
{
    if (!configuration)
        return QStringLiteral("Apply a measured registry to start collecting reference evidence.");
    if (!validated || !configuration->acquisition)
        return QStringLiteral("Fit a fresh camera frame to review the calibration.");

    const auto& acquisition = *configuration->acquisition;
    std::size_t fit = 0, check = 0;
    for (std::size_t i = 0; i < configuration->markers.size(); ++i) {
        if (acquisition.observations[i].rejection != ReferenceRejection::Included) continue;
        if (configuration->markers[i].role == ReferenceRole::Fit) ++fit;
        if (configuration->markers[i].role == ReferenceRole::IndependentCheck) ++check;
    }
    return QStringLiteral("Frame %1 · %2 Fit markers and %3 independent Check markers passed validation.\n\n"
        "Limits used for this fit · %4 px reprojection error · %5 m held-out error per axis.\n"
        "Monitors provide placement evidence during operation.")
        .arg(acquisition.frameSequence).arg(fit).arg(check)
        .arg(configuration->policy.maximumResidualPixels).arg(configuration->policy.maximumResidualAxisMeters);
}

QString evidenceText(const ReferenceFrame* frame)
{
    if (!frame) return {};
    static constexpr std::array reasons{"Included", "Missing/occluded", "Duplicate identity", "Invalid corners",
                                        "Unsupported ray/image"};
    std::ostringstream text;
    text.imbue(std::locale::classic());
    for (const auto& row : frame->observations) {
        text << row.id << "  " << reasons[static_cast<std::size_t>(row.rejection)];
        if (row.rejection == ReferenceRejection::Included) {
            text << "  Raw";
            for (const auto point : row.raw) text << ' ' << point.u << ',' << point.v;
            text << "  Undistorted";
            for (const auto point : row.undistorted) text << ' ' << point.u << ',' << point.v;
        }
        text << '\n';
    }
    return QString::fromStdString(text.str());
}

const ReferenceConfiguration* draftRegistry(const WorkspaceCalibrationController& controller)
{
    const auto& draft = controller.draftProfile();
    return draft && draft->references ? &*draft->references : nullptr;
}

} // namespace

ReferenceMarkersDialog::ReferenceMarkersDialog(WorkspaceCalibrationController& controller, QWidget* parent, bool guided)
    : QDialog(parent)
{
    setWindowTitle(QStringLiteral("Reference calibration"));
    resize(860, 760);
    auto* outer = new QVBoxLayout(this);
    addLabel(*outer, QStringLiteral("Enter surveyed reference markers, fit a camera frame, then review the result."));
    auto* tabs = new QTabWidget(this);
    tabs->setObjectName(QStringLiteral("referenceCalibrationTabs"));
    outer->addWidget(tabs, 1);
    auto* registry = new ReferenceRegistryEditor(tabs);
    const int markerTab = tabs->addTab(registry, QStringLiteral("Marker geometry"));

    auto* policyLayout = addPage(*tabs, QStringLiteral("Monitoring policy"));
    auto* policyGroup = new QGroupBox(QStringLiteral("Drift detection and validation limits"));
    policyLayout->addWidget(policyGroup);
    auto* form = new QFormLayout(policyGroup);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    auto* inputs = new CalibrationForm(this);
    const double minMs = static_cast<double>(MinimumReferenceCadence.count());
    const double maxMs = static_cast<double>(std::chrono::duration_cast<std::chrono::milliseconds>(MaximumReferenceCadence).count());
    const ReferencePolicy defaults;
    auto* cadence = inputs->number(*form, "referenceCadence", "Monitoring cadence (ms)",
                                   minMs, maxMs, static_cast<double>(defaults.cadence.count()), true);
    auto* age = inputs->number(*form, "referenceMaximumAge", "Maximum evidence age (ms)",
                               minMs, maxMs, static_cast<double>(defaults.maximumEvidenceAge.count()), true);
    auto* duration = inputs->number(*form, "referenceDriftDuration", "Minimum drift persistence (ms)",
                                    minMs, maxMs, static_cast<double>(defaults.minimumDriftDuration.count()), true);
    auto* samples = inputs->number(*form, "referenceDriftSamples", "Consecutive drift samples",
                                   MinimumReferenceDriftSamples, MaximumReferenceMarkers, defaults.consecutiveDriftSamples, true);
    auto* pixels = inputs->number(*form, "referencePixelLimit", "Maximum residual (px)",
                                  0, MaximumSurveyPixelLimit, defaults.maximumResidualPixels);
    auto* metres = inputs->number(*form, "referenceAxisLimit", "Maximum residual on each axis (m)",
                                  0, MaximumSurveyEntryMeters, defaults.maximumResidualAxisMeters);
    auto* notes = new QLineEdit(policyGroup);
    notes->setObjectName("referenceSharedErrors");
    form->addRow(QStringLiteral("Survey uncertainty and shared-error limitations"), notes);
    inputs->watch(notes, [notes] { return notes->text(); }, [notes] {
        if (notes->text().trimmed().isEmpty()) return QStringLiteral("Enter any shared survey limitations.");
        return notes->text().toUtf8().size() <= static_cast<qsizetype>(MaximumGeometryNoteBytes) ? QString{}
            : QStringLiteral("Survey notes exceed the supported length.");
    });
    policyLayout->addStretch();
    const int policyTab = tabs->count() - 1;

    auto* reviewLayout = addPage(*tabs, QStringLiteral("Review"));
    const int reviewTab = tabs->count() - 1;
    auto* outdatedReview = addLabel(*reviewLayout, QStringLiteral("Apply your edits and fit again to review the updated registry."));
    auto* review = addLabel(*reviewLayout, {});
    review->setObjectName(QStringLiteral("referenceCalibrationReview"));
    auto* evidenceLabel = addLabel(*reviewLayout, {});
    auto* evidence = new QPlainTextEdit;
    evidence->setObjectName(QStringLiteral("referenceEvidenceRows"));
    evidence->setReadOnly(true);
    evidence->setMinimumHeight(140);
    reviewLayout->addWidget(evidence, 1);

    auto* confirmed = new QCheckBox(QStringLiteral("I measured these markers and surveyed the Check markers independently."), this);
    confirmed->setObjectName(QStringLiteral("referenceSurveyConfirmed"));
    outer->addWidget(confirmed);
    auto* status = addLabel(*outer, {});
    status->setObjectName(QStringLiteral("referenceStatus"));
    auto* inputError = addLabel(*outer, {});
    inputError->setObjectName(QStringLiteral("referenceCalibrationInputError"));
    const auto showInputError = [inputError](const QString& error) {
        inputError->setText(error);
        inputError->setVisible(!error.isEmpty());
    };
    showInputError({});

    auto* actions = new QGridLayout;
    outer->addLayout(actions);
    const auto button = [this, actions](const QString& text, const QString& name, int row, int column) {
        auto* action = new QPushButton(text, this);
        action->setObjectName(name);
        action->setAutoDefault(false);
        actions->addWidget(action, row, column);
        return action;
    };
    auto* apply = button("Apply registry draft", "applyReferenceRegistry", 0, 0);
    auto* fit = button("Fit latest references", "fitReferenceRegistry", 0, 1);
    auto* close = button("Close", "closeReferences", 0, 3);
    auto* save = button("Save to library", "referenceCalibrationSave", 1, 0);
    auto* saveFile = button("Save as…", "referenceCalibrationSaveFile", 1, 1);
    auto* finish = button("Accept and finish", "otherCalibrationFinish", 1, 3);
    actions->setColumnStretch(2, 1);
    for (auto* action : {save, saveFile, finish}) action->setVisible(guided);

    const auto snapshot = [inputs, registry] {
        auto values = inputs->snapshot();
        values.append(registry->snapshot());
        return values;
    };
    const auto state = std::make_shared<ReferenceCalibrationInputState>();
    hasPendingInput_ = [state] { return state->dirty; };
    const auto readCurrentRegistry = [=](const ReferenceConfiguration* configuration) {
        state->loading = true;
        registry->setMarkers(configuration ? configuration->markers : std::vector<SurveyedReferenceMarker>{});
        const auto& policy = configuration ? configuration->policy : defaults;
        auto set = [configuration](QLineEdit* field, double value) {
            if (configuration) CalibrationForm::setValue(field, value);
            else field->clear();
        };
        set(cadence, static_cast<double>(policy.cadence.count()));
        set(age, static_cast<double>(policy.maximumEvidenceAge.count()));
        set(duration, static_cast<double>(policy.minimumDriftDuration.count()));
        set(samples, static_cast<double>(policy.consecutiveDriftSamples));
        set(pixels, policy.maximumResidualPixels);
        set(metres, policy.maximumResidualAxisMeters);
        notes->setText(configuration ? QString::fromStdString(configuration->sharedErrorNotes) : QString{});
        for (auto* field : {cadence, age, duration, samples, pixels, metres, notes}) {
            field->setStyleSheet({});
            field->setToolTip({});
        }
        state->registryRevision = configuration ? configuration->revision : std::string{};
        state->baseline = snapshot();
        state->dirty = false;
        state->loading = false;
        confirmed->setChecked(false);
        showInputError({});
    };
    readCurrentRegistry(draftRegistry(controller));
    const auto canAccept = [&controller, state] {
        const auto* configuration = draftRegistry(controller);
        return !state->dirty && configuration && configuration->revision == state->registryRevision && controller.canActivate();
    };
    const auto canFit = [&controller, state] {
        const auto* registryDraft = draftRegistry(controller);
        return !controller.busy() && !state->dirty && registryDraft && registryDraft->revision == state->registryRevision
            && controller.draftProfile()->localization && bool(controller.latestReferenceFrame());
    };
    const auto updateActions = [=, &controller] {
        const auto& draft = controller.draftProfile();
        const bool editable = !controller.busy();
        tabs->setEnabled(editable);
        confirmed->setEnabled(editable);
        apply->setEnabled(editable && draft && draft->localization);
        fit->setEnabled(canFit());
        outdatedReview->setVisible(state->dirty);
        const bool ready = canAccept();
        finish->setEnabled(ready);
        save->setEnabled(ready && controller.canSave());
        saveFile->setEnabled(save->isEnabled());
    };
    const auto edited = [=] {
        if (state->loading) return;
        state->dirty = snapshot() != state->baseline;
        confirmed->setChecked(false);
        showInputError({});
        updateActions();
    };
    for (auto* field : {cadence, age, duration, samples, pixels, metres, notes})
        connect(field, &QLineEdit::textChanged, this, edited);
    connect(registry, &ReferenceRegistryEditor::edited, this, edited);

    const auto refresh = [=, &controller] {
        const auto* configuration = draftRegistry(controller);
        const auto revision = configuration ? configuration->revision : std::string{};
        if (!state->dirty && revision != state->registryRevision) readCurrentRegistry(configuration);
        const bool validated = configuration && controller.canActivate();
        const QString summary = reviewText(configuration, validated);
        if (review->text() != summary) review->setText(summary);
        const auto frame = controller.latestReferenceFrame();
        const auto* displayed = frame ? frame.get() : configuration && configuration->acquisition ? &*configuration->acquisition : nullptr;
        evidenceLabel->setText(frame ? QStringLiteral("Latest detected corners · Frame %1").arg(frame->frameSequence)
            : displayed ? QStringLiteral("Saved acquisition corners · Frame %1").arg(displayed->frameSequence)
                        : QStringLiteral("No matching reference frame has been acquired."));
        const auto rows = evidenceText(displayed);
        if (evidence->toPlainText() != rows) evidence->setPlainText(rows);
        status->setText(controller.draftProfile() && controller.draftProfile()->localization ? controller.message()
            : QStringLiteral("Accept robot calibration to use surveyed references."));
        updateActions();
    };
    connect(&controller, &WorkspaceCalibrationController::changed, this, refresh);
    refresh();

    connect(apply, &QPushButton::clicked, this, [=, &controller, this] {
        if (registry->markers().empty()) {
            tabs->setCurrentIndex(markerTab);
            showInputError(QStringLiteral("Add surveyed markers to the registry."));
            return;
        }
        const auto error = inputs->validate();
        if (!error.isEmpty()) {
            tabs->setCurrentIndex(policyTab);
            showInputError(error);
            return;
        }
        if (!confirmed->isChecked()) {
            showInputError(QStringLiteral("Confirm measured survey data before applying a registry."));
            return;
        }
        const auto milliseconds = [](const QLineEdit* field, std::chrono::milliseconds fallback) {
            return std::chrono::milliseconds{static_cast<std::chrono::milliseconds::rep>(
                CalibrationForm::value(field, static_cast<double>(fallback.count())))};
        };
        ReferenceConfiguration configuration;
        configuration.sharedErrorNotes = notes->text().toStdString();
        configuration.markers = registry->markers();
        configuration.policy = {milliseconds(cadence, defaults.cadence), milliseconds(age, defaults.maximumEvidenceAge),
            milliseconds(duration, defaults.minimumDriftDuration),
            static_cast<std::size_t>(CalibrationForm::value(samples, static_cast<double>(defaults.consecutiveDriftSamples))),
            CalibrationForm::value(pixels, defaults.maximumResidualPixels), CalibrationForm::value(metres, defaults.maximumResidualAxisMeters)};
        const auto& draft = controller.draftProfile();
        if (!draft || !draft->localization) return;
        const auto geometryRevision = draft->localization->revision;
        const auto revision = draft->references ? draft->references->revision : std::string{};
        if (!revision.empty() && !confirmCalibrationLoss(this, "Replace reference registry draft?",
                "Applying this registry replaces the prior draft registry and its fitted evidence."))
            return;
        if (!draft || !draft->localization || draft->localization->revision != geometryRevision || controller.busy()
            || (draft->references ? draft->references->revision : std::string{}) != revision)
            return;
        showInputError({});
        controller.configureReferences(std::move(configuration));
        if (const auto* current = draftRegistry(controller); current && current->revision != revision) {
            state->registryRevision = current->revision;
            state->baseline = snapshot();
            state->dirty = false;
            tabs->setCurrentIndex(reviewTab);
            refresh();
        }
    });
    connect(fit, &QPushButton::clicked, this, [=, &controller, this] {
        if (!canFit()) return;
        const auto* configuration = draftRegistry(controller);
        const auto revision = configuration->revision;
        if (configuration->acquisition && !confirmCalibrationLoss(this, "Fit surveyed references again?",
                "Fitting a new frame can replace the current reference fit and its acquisition snapshot."))
            return;
        if (!canFit() || draftRegistry(controller)->revision != revision) return;
        showInputError({});
        tabs->setCurrentIndex(reviewTab);
        controller.calculateReferences();
    });
    connect(finish, &QPushButton::clicked, this, [this, &controller, canAccept] {
        if (!canAccept()) return;
        const auto revision = controller.draftProfile()->localization->revision;
        const auto& active = controller.profile();
        if (active && active->localization && active->localization->revision != revision
            && !confirmCalibrationLoss(this, "Replace active reference calibration?",
                "Accepting the new reference fit replaces the active camera geometry and surveyed references."))
            return;
        if (!canAccept() || controller.draftProfile()->localization->revision != revision) return;
        controller.activate();
        accept();
    });
    connect(saveFile, &QPushButton::clicked, this, [this, &controller, canAccept] {
        if (!canAccept() || !controller.canSave()) return;
        const auto revision = controller.draftProfile()->localization->revision;
        const auto file = chooseProfileFile(this, ProfileFileKind::Workspace, QFileDialog::AcceptSave);
        if (!file.isEmpty() && canAccept() && controller.canSave()
            && controller.draftProfile()->localization->revision == revision)
            controller.save(file);
    });
    connect(save, &QPushButton::clicked, this, [this, &controller, canAccept] {
        if (!canAccept() || !controller.canSave()) return;
        const auto revision = controller.draftProfile()->localization->revision;
        if (confirmCalibrationLoss(this, "Save calibration profile?",
                "Saving replaces any stored calibration for this workspace and camera.")
            && canAccept() && controller.canSave() && controller.draftProfile()->localization->revision == revision)
            controller.save();
    });
    connect(close, &QPushButton::clicked, this, &ReferenceMarkersDialog::reject);
}

void ReferenceMarkersDialog::reject()
{
    if (!hasPendingInput_ || !hasPendingInput_()
        || confirmCalibrationLoss(this, "Discard reference calibration edits?", "Closing discards unsubmitted registry and policy edits."))
        QDialog::reject();
}
} // namespace micro_robot
