#include "ui/WorkspaceDialog.hpp"
#include "ui/ReferenceRegistryEditor.hpp"

#include "ui/CalibrationForm.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <iomanip>
#include <locale>
#include <sstream>

namespace micro_robot {
namespace {

const std::array<QString, 3> RoleNames{QStringLiteral("Fit"), QStringLiteral("Check"), QStringLiteral("Monitor")};
const std::array<QString, 4> CornerNames{QStringLiteral("TL"), QStringLiteral("TR"), QStringLiteral("BR"), QStringLiteral("BL")};

std::optional<std::vector<SurveyedReferenceMarker>> readRegistry(const QString& text)
{
    std::vector<SurveyedReferenceMarker> markers;
    std::istringstream rows{text.toStdString()};
    for (std::string line; std::getline(rows, line);) {
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        SurveyedReferenceMarker marker;
        std::string role;
        int flag;
        std::istringstream row{line};
        row.imbue(std::locale::classic());
        auto quoted = [&](std::string& value) { row >> std::ws; return row.peek() == '"' && bool(row >> std::quoted(value)); };
        bool valid = bool(row >> role >> marker.id >> marker.surfaceHeightMeters >> marker.blackEdgeMeters
                             >> marker.standardUncertaintyMeters >> flag)
            && (role == "Fit" || role == "Check" || role == "Monitor") && (flag == 0 || flag == 1)
            && quoted(marker.installationRevision) && quoted(marker.surveyRevision) && quoted(marker.method);
        for (auto& point : marker.corners) valid = valid && bool(row >> point.x.value >> point.y.value);
        if (!valid || !(row >> std::ws).eof() || markers.size() >= MaximumReferenceMarkers) return std::nullopt;
        marker.role = role == "Fit" ? ReferenceRole::Fit
            : role == "Check" ? ReferenceRole::IndependentCheck : ReferenceRole::DriftMonitor;
        marker.independentlySurveyed = flag == 1;
        markers.push_back(std::move(marker));
    }
    return markers;
}

class RegistryEntryDialog final : public QDialog {
public:
    using QDialog::QDialog;

    void reject() override
    {
        if (!hasEdits || !hasEdits()
            || confirmCalibrationLoss(this, "Discard marker entry?", "Closing discards the unsubmitted values."))
            QDialog::reject();
    }

    std::function<bool()> hasEdits;
};

QLabel* addLabel(QVBoxLayout& layout, const QString& text)
{
    auto* label = new QLabel(text);
    label->setTextFormat(Qt::PlainText);
    label->setWordWrap(true);
    layout.addWidget(label);
    return label;
}

QDialogButtonBox* addEntryActions(RegistryEntryDialog& dialog, QVBoxLayout& layout, const QString& verb, const QString& name)
{
    auto* actions = new QDialogButtonBox(QDialogButtonBox::Cancel, &dialog);
    auto* submit = actions->addButton(verb, QDialogButtonBox::AcceptRole);
    submit->setObjectName(name);
    layout.addWidget(actions);
    QObject::connect(actions, &QDialogButtonBox::rejected, &dialog, &RegistryEntryDialog::reject);
    return actions;
}
} // namespace

ReferenceRegistryEditor::ReferenceRegistryEditor(QWidget* parent) : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    addLabel(*layout, QStringLiteral("Enter measured tag36h11 markers with IDs outside the robot ID allocation. "
        "Fit markers estimate camera pose, independent Checks verify it, and Monitors detect later placement changes. "
        "Distribute each role around the workspace."));

    count_ = addLabel(*layout, {});
    count_->setObjectName(QStringLiteral("referenceRegistryCounts"));
    list_ = new QTableWidget(0, 4, this);
    list_->setObjectName(QStringLiteral("referenceRegistryList"));
    list_->setHorizontalHeaderLabels({"Role", "Tag ID", "Height (m)", "Black edge (m)"});
    list_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    list_->setSelectionBehavior(QAbstractItemView::SelectRows);
    list_->setSelectionMode(QAbstractItemView::SingleSelection);
    list_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    list_->setMinimumHeight(130);
    layout->addWidget(list_, 1);

    auto* actions = new QGridLayout;
    layout->addLayout(actions);
    const auto button = [this, actions](const QString& title, const QString& name, int row, int column) {
        auto* result = new QPushButton(title, this);
        result->setObjectName(name);
        result->setAutoDefault(false);
        actions->addWidget(result, row, column);
        return result;
    };
    add_ = button("Add marker…", "addReferenceMarker", 0, 0);
    edit_ = button("Edit selected…", "editReferenceMarker", 0, 1);
    remove_ = button("Remove selected", "removeReferenceMarker", 1, 0);
    auto* import = button("Import survey rows…", "importReferenceMarkers", 1, 1);
    connect(add_, &QPushButton::clicked, this, [this] { editMarker(-1); });
    connect(edit_, &QPushButton::clicked, this, [this] { editMarker(list_->currentRow()); });
    connect(remove_, &QPushButton::clicked, this, [this] {
        const int row = list_->currentRow();
        if (row < 0) return;
        const auto originalRegistry = snapshot();
        if (!confirmCalibrationLoss(this, "Remove reference marker?",
                QStringLiteral("Remove tag %1 from the registry editor?").arg(markers_[static_cast<std::size_t>(row)].id)))
            return;
        if (snapshot() != originalRegistry) return;
        markers_.erase(markers_.begin() + row);
        refreshList();
        emit edited();
    });
    connect(import, &QPushButton::clicked, this, &ReferenceRegistryEditor::importRows);
    connect(list_, &QTableWidget::itemSelectionChanged, this, &ReferenceRegistryEditor::refreshActions);
    connect(list_, &QTableWidget::cellDoubleClicked, this, [this](int row, int) { editMarker(row); });
    refreshList();
}

void ReferenceRegistryEditor::setMarkers(std::vector<SurveyedReferenceMarker> markers)
{
    markers_ = std::move(markers);
    refreshList();
}

QString ReferenceRegistryEditor::snapshot() const
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (const auto& marker : markers_) {
        out << static_cast<int>(marker.role) << ' ' << marker.id << ' ' << marker.surfaceHeightMeters << ' '
            << marker.blackEdgeMeters << ' ' << marker.standardUncertaintyMeters << ' ' << marker.independentlySurveyed
            << ' ' << std::quoted(marker.installationRevision) << ' ' << std::quoted(marker.surveyRevision)
            << ' ' << std::quoted(marker.method);
        for (const auto& point : marker.corners) out << ' ' << point.x.value << ' ' << point.y.value;
        out << '\n';
    }
    return QString::fromStdString(out.str());
}

void ReferenceRegistryEditor::refreshList()
{
    list_->clearSelection();
    list_->setRowCount(0);
    std::array<int, RoleNames.size()> counts{};
    for (const auto& marker : markers_) {
        const auto role = static_cast<std::size_t>(marker.role);
        ++counts[role];
        const int row = list_->rowCount();
        list_->insertRow(row);
        const QStringList values{RoleNames[role], QString::number(marker.id), workspaceLengthText(marker.surfaceHeightMeters),
                                 workspaceLengthText(marker.blackEdgeMeters)};
        for (int column = 0; column < values.size(); ++column)
            list_->setItem(row, column, new QTableWidgetItem(values[column]));
    }
    count_->setText(QStringLiteral("Fit %1 · Check %2 · Monitor %3 · %4 of %5 markers")
        .arg(counts[0]).arg(counts[1]).arg(counts[2]).arg(markers_.size()).arg(MaximumReferenceMarkers));
    refreshActions();
}

void ReferenceRegistryEditor::refreshActions()
{
    const bool selected = !list_->selectedItems().empty();
    add_->setEnabled(markers_.size() < MaximumReferenceMarkers);
    edit_->setEnabled(selected);
    remove_->setEnabled(selected);
}

void ReferenceRegistryEditor::editMarker(int row)
{
    const bool updating = row >= 0;
    if (!updating && markers_.size() >= MaximumReferenceMarkers) return;
    const QString originalRegistry = snapshot();
    RegistryEntryDialog dialog(this);
    dialog.setObjectName(QStringLiteral("referenceMarkerEditor"));
    dialog.setWindowTitle(updating ? QStringLiteral("Edit reference marker") : QStringLiteral("Add reference marker"));
    dialog.resize(530, 640);
    auto* layout = new QVBoxLayout(&dialog);
    auto* scroll = new QScrollArea(&dialog);
    scroll->setWidgetResizable(true);
    auto* content = new QWidget;
    auto* contentLayout = new QVBoxLayout(content);
    scroll->setWidget(content);
    layout->addWidget(scroll, 1);

    auto* form = new QFormLayout;
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    contentLayout->addLayout(form);
    CalibrationForm inputs(content);
    auto* role = new QComboBox(content);
    role->setObjectName(QStringLiteral("referenceMarkerRole"));
    role->setPlaceholderText(QStringLiteral("Choose Fit, Check or Monitor"));
    for (const auto& item : RoleNames) role->addItem(item);
    role->setCurrentIndex(-1);
    form->addRow(QStringLiteral("Marker role"), role);
    auto* id = inputs.number(*form, "referenceMarkerId", "Tag36h11 ID", 0, aprilTag36h11MarkerCount - 1, {}, true);
    const auto measured = [&inputs, form, content](const QString& label, const QString& name, bool allowZero) {
        auto* edit = new QLineEdit(content);
        edit->setObjectName(name);
        form->addRow(label, edit);
        inputs.watch(edit, [edit] { return edit->text(); }, [edit, label, allowZero] {
            const auto value = CalibrationForm::value(edit);
            return std::isfinite(value) && (allowZero ? value >= 0 : value > 0) ? QString{}
                : QStringLiteral("Enter a measured %1.").arg(label.toLower());
        });
        return edit;
    };
    auto* height = measured("Surface height above tabletop (m)", "referenceMarkerHeight", true);
    auto* edge = measured("Black edge length (m)", "referenceMarkerEdge", false);
    auto* uncertainty = measured("Standard uncertainty (m)", "referenceMarkerUncertainty", false);

    const auto note = [&inputs, form, content](const QString& label, const QString& name) {
        auto* edit = new QLineEdit(content);
        edit->setObjectName(name);
        form->addRow(label, edit);
        inputs.watch(edit, [edit] { return edit->text(); }, [edit, label] {
            const auto value = edit->text().toUtf8();
            if (value.isEmpty()) return QStringLiteral("Enter %1.").arg(label.toLower());
            return value.size() <= static_cast<qsizetype>(MaximumGeometryNoteBytes) ? QString{}
                : QStringLiteral("%1 exceeds the supported length.").arg(label);
        });
        return edit;
    };
    auto* installation = note("Installation revision", "referenceMarkerInstallation");
    auto* survey = note("Survey revision", "referenceMarkerSurvey");
    auto* method = note("Survey method or evidence ID", "referenceMarkerMethod");
    auto* independent = new QCheckBox(QStringLiteral("I surveyed this marker independently (required for Check)."), content);
    independent->setObjectName(QStringLiteral("referenceMarkerIndependent"));
    contentLayout->addWidget(independent);
    addLabel(*contentLayout, QStringLiteral("Enter measured world corners in decoded tag order (TL, TR, BR, BL). "
        "Use the printed tag orientation and the workspace axes."));

    auto* corners = new QGridLayout;
    contentLayout->addLayout(corners);
    corners->addWidget(new QLabel("Corner", content), 0, 0);
    corners->addWidget(new QLabel("X (m)", content), 0, 1);
    corners->addWidget(new QLabel("Y (m)", content), 0, 2);
    std::array<std::array<QLineEdit*, 2>, CornerNames.size()> coordinates{};
    for (std::size_t i = 0; i < coordinates.size(); ++i) {
        const int gridRow = static_cast<int>(i) + 1;
        corners->addWidget(new QLabel(CornerNames[i], content), gridRow, 0);
        for (std::size_t axis = 0; axis < coordinates[i].size(); ++axis) {
            const QString axisName = axis == 0 ? QStringLiteral("X") : QStringLiteral("Y");
            auto* field = new QLineEdit(content);
            field->setObjectName(QStringLiteral("referenceMarker") + CornerNames[i] + axisName);
            field->setAccessibleName(QStringLiteral("%1 %2 (m)").arg(CornerNames[i], axisName));
            coordinates[i][axis] = field;
            corners->addWidget(field, gridRow, static_cast<int>(axis) + 1);
            inputs.watch(field, [field] { return field->text(); }, [field] {
                return std::isfinite(CalibrationForm::value(field)) ? QString{}
                    : QStringLiteral("Enter a measured %1 value.").arg(field->accessibleName());
            });
        }
    }
    contentLayout->addStretch();
    auto* error = addLabel(*layout, {});
    error->setObjectName(QStringLiteral("referenceMarkerInputError"));
    error->hide();
    auto* actions = addEntryActions(dialog, *layout, updating ? "Update marker" : "Add marker", "commitReferenceMarker");

    if (updating) {
        const auto& marker = markers_[static_cast<std::size_t>(row)];
        role->setCurrentIndex(static_cast<int>(marker.role));
        id->setText(QString::number(marker.id));
        CalibrationForm::setValue(height, marker.surfaceHeightMeters);
        CalibrationForm::setValue(edge, marker.blackEdgeMeters);
        CalibrationForm::setValue(uncertainty, marker.standardUncertaintyMeters);
        installation->setText(QString::fromStdString(marker.installationRevision));
        survey->setText(QString::fromStdString(marker.surveyRevision));
        method->setText(QString::fromStdString(marker.method));
        independent->setChecked(marker.independentlySurveyed);
        for (std::size_t i = 0; i < coordinates.size(); ++i) {
            CalibrationForm::setValue(coordinates[i][0], marker.corners[i].x.value);
            CalibrationForm::setValue(coordinates[i][1], marker.corners[i].y.value);
        }
    }

    const auto baseline = inputs.snapshot();
    const auto originalRole = role->currentIndex();
    const bool wasIndependent = independent->isChecked();
    dialog.hasEdits = [&] {
        return inputs.snapshot() != baseline || role->currentIndex() != originalRole || independent->isChecked() != wasIndependent;
    };
    SurveyedReferenceMarker entry;
    connect(actions, &QDialogButtonBox::accepted, &dialog, [&] {
        QString message;
        if (role->currentIndex() < 0) {
            message = QStringLiteral("Choose a marker role.");
        } else if (role->currentIndex() == static_cast<int>(ReferenceRole::IndependentCheck) && !independent->isChecked()) {
            message = QStringLiteral("Confirm that the Check marker was surveyed independently.");
        } else {
            message = inputs.validate();
        }
        if (message.isEmpty() && snapshot() != originalRegistry)
            message = QStringLiteral("The loaded registry changed. Close this entry and open the current marker.");
        if (message.isEmpty()) {
            entry.id = id->text().trimmed().toInt();
            for (std::size_t i = 0; i < markers_.size(); ++i) {
                if (static_cast<int>(i) != row && markers_[i].id == entry.id) {
                    message = QStringLiteral("Tag %1 is already in the registry.").arg(entry.id);
                    break;
                }
            }
        }
        if (!message.isEmpty()) {
            error->setText(message);
            error->show();
            return;
        }
        entry.role = static_cast<ReferenceRole>(role->currentIndex());
        entry.surfaceHeightMeters = CalibrationForm::value(height);
        entry.blackEdgeMeters = CalibrationForm::value(edge);
        entry.standardUncertaintyMeters = CalibrationForm::value(uncertainty);
        entry.installationRevision = installation->text().toStdString();
        entry.surveyRevision = survey->text().toStdString();
        entry.method = method->text().toStdString();
        entry.independentlySurveyed = independent->isChecked();
        for (std::size_t i = 0; i < coordinates.size(); ++i) {
            entry.corners[i] = {Meters{CalibrationForm::value(coordinates[i][0])},
                                Meters{CalibrationForm::value(coordinates[i][1])}};
        }
        dialog.accept();
    });
    role->setFocus();
    if (runWorkspaceDialog(dialog) != QDialog::Accepted) return;
    const int selected = updating ? row : static_cast<int>(markers_.size());
    if (updating) markers_[static_cast<std::size_t>(row)] = std::move(entry);
    else markers_.push_back(std::move(entry));
    refreshList();
    list_->selectRow(selected);
    emit edited();
}

void ReferenceRegistryEditor::importRows()
{
    const QString originalRegistry = snapshot();
    RegistryEntryDialog dialog(this);
    dialog.setWindowTitle(QStringLiteral("Import surveyed reference rows"));
    dialog.resize(630, 350);
    auto* layout = new QVBoxLayout(&dialog);
    addLabel(*layout, QStringLiteral("Paste one marker per line using decimal points. Enter role (Fit, Check or Monitor), ID, "
        "height, black edge, uncertainty, independence (0 or 1), quoted installation revision, quoted survey revision, "
        "quoted method, and the four world X/Y pairs in TL, TR, BR, BL order. Use metres."));
    auto* rows = new QPlainTextEdit(&dialog);
    rows->setObjectName(QStringLiteral("referenceRegistryRows"));
    layout->addWidget(rows, 1);
    dialog.hasEdits = [rows] { return !rows->toPlainText().isEmpty(); };
    auto* error = addLabel(*layout, {});
    error->setObjectName(QStringLiteral("referenceImportError"));
    error->hide();
    auto* actions = addEntryActions(dialog, *layout, "Import rows", "commitReferenceImport");
    std::vector<SurveyedReferenceMarker> imported;
    connect(actions, &QDialogButtonBox::accepted, &dialog, [&] {
        auto parsed = readRegistry(rows->toPlainText());
        if (!parsed || parsed->empty()) {
            error->setText(QStringLiteral("Enter 1 to %1 valid rows with all survey fields and four ordered corner pairs.")
                .arg(MaximumReferenceMarkers));
            error->show();
            return;
        }
        if (!markers_.empty() && !confirmCalibrationLoss(&dialog, "Replace marker entries?",
                QStringLiteral("Importing replaces the %1 markers currently in the registry editor.").arg(markers_.size())))
            return;
        if (snapshot() != originalRegistry) {
            error->setText(QStringLiteral("The loaded registry changed. Open Import again to replace the current entries."));
            error->show();
            return;
        }
        imported = std::move(*parsed);
        dialog.accept();
    });
    if (runWorkspaceDialog(dialog) != QDialog::Accepted) return;
    setMarkers(std::move(imported));
    emit edited();
}

} // namespace micro_robot
