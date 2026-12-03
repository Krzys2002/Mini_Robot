#include "ui/SurveyPointEditor.hpp"

#include "ui/CalibrationForm.hpp"

#include <QComboBox>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QSignalBlocker>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

namespace micro_robot {
namespace {
QStringList pointColumns(const ExtrinsicReference& point)
{
    return {point.check ? QStringLiteral("Check") : QStringLiteral("Fit"),
            workspaceLengthText(point.image.u), workspaceLengthText(point.image.v),
            workspaceLengthText(point.world.x.value), workspaceLengthText(point.world.y.value),
            point.heightMeters ? workspaceLengthText(*point.heightMeters) : QString{}};
}
}

SurveyPointEditor::SurveyPointEditor(std::vector<ExtrinsicReference> points, QWidget* parent)
    : QWidget(parent), points_(std::move(points))
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* help = new QLabel(QStringLiteral(
        "Fit points estimate the camera pose. Independent Check points verify it. "
        "Use native undistorted pixels for U/V and measured tabletop coordinates for X/Y."), this);
    help->setWordWrap(true);
    layout->addWidget(help);

    auto* entry = new QGridLayout;
    layout->addLayout(entry);
    role_ = new QComboBox(this);
    role_->setObjectName(QStringLiteral("surveyPointRole"));
    role_->addItems({QStringLiteral("Fit"), QStringLiteral("Check")});
    role_->setPlaceholderText(QStringLiteral("Choose Fit or Check"));
    auto* type = new QLabel(QStringLiteral("Point type"), this);
    type->setBuddy(role_);
    entry->addWidget(type, 0, 0);
    entry->addWidget(role_, 0, 1, 1, 3);

    form_ = new CalibrationForm(this);
    auto field = [this, entry](int row, int column, const char* name, const QString& title,
                              bool nonnegative, bool optional = false) {
        auto* input = new QLineEdit(this);
        input->setObjectName(QString::fromLatin1(name));
        auto* label = new QLabel(title, this);
        label->setBuddy(input);
        entry->addWidget(label, row, column);
        entry->addWidget(input, row, column + 1);
        form_->watch(input, [input] { return input->text(); }, [=] {
            if (optional && input->text().trimmed().isEmpty()) return QString{};
            const double value = CalibrationForm::value(input);
            if (std::isfinite(value) && (!nonnegative || value >= 0)) return QString{};
            return QStringLiteral("Enter a valid %1 value.").arg(title);
        });
        return input;
    };
    u_ = field(1, 0, "surveyPointU", QStringLiteral("U (px)"), true);
    v_ = field(1, 2, "surveyPointV", QStringLiteral("V (px)"), true);
    x_ = field(2, 0, "surveyPointX", QStringLiteral("X (m)"), false);
    y_ = field(2, 2, "surveyPointY", QStringLiteral("Y (m)"), false);
    z_ = field(3, 0, "surveyPointZ", QStringLiteral("Z (m), optional"), true, true);
    entry->setColumnStretch(1, 1);
    entry->setColumnStretch(3, 1);
    auto* heightHelp = new QLabel(QStringLiteral("Leave Z blank to use the reference surface height."), this);
    heightHelp->setWordWrap(true);
    layout->addWidget(heightHelp);

    auto* addActions = new QHBoxLayout;
    auto button = [this](QHBoxLayout& row, const char* name, const QString& text) {
        auto* action = new QPushButton(text, this);
        action->setObjectName(QString::fromLatin1(name));
        action->setAutoDefault(false);
        row.addWidget(action);
        return action;
    };
    commit_ = button(*addActions, "surveyPointAdd", QStringLiteral("Add point"));
    clear_ = button(*addActions, "surveyPointClear", QStringLiteral("Clear entry"));
    addActions->addStretch();
    layout->addLayout(addActions);
    error_ = new QLabel(this);
    error_->setObjectName(QStringLiteral("surveyPointError"));
    error_->setWordWrap(true);
    error_->hide();
    layout->addWidget(error_);

    counts_ = new QLabel(this);
    counts_->setObjectName(QStringLiteral("surveyPointCounts"));
    layout->addWidget(counts_);
    list_ = new QTableWidget(0, 6, this);
    list_->setObjectName(QStringLiteral("surveyPointList"));
    list_->setHorizontalHeaderLabels({"Type", "U (px)", "V (px)", "X (m)", "Y (m)", "Z (m)"});
    list_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    list_->setSelectionBehavior(QAbstractItemView::SelectRows);
    list_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    list_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    list_->setMinimumHeight(145);
    layout->addWidget(list_);
    auto* listActions = new QHBoxLayout;
    edit_ = button(*listActions, "surveyPointEdit", QStringLiteral("Edit selected"));
    remove_ = button(*listActions, "surveyPointRemove", QStringLiteral("Remove selected"));
    listActions->addStretch();
    layout->addLayout(listActions);

    role_->setCurrentIndex(-1);
    entryBaseline_ = entrySnapshot();
    refreshList();
    auto entryChanged = [this] {
        error_->hide();
        refreshActions();
        emit edited();
    };
    connect(role_, &QComboBox::currentIndexChanged, this, entryChanged);
    for (auto* input : {u_, v_, x_, y_, z_}) connect(input, &QLineEdit::textChanged, this, entryChanged);
    connect(list_, &QTableWidget::itemSelectionChanged, this, &SurveyPointEditor::refreshActions);
    connect(commit_, &QPushButton::clicked, this, &SurveyPointEditor::commitPoint);
    connect(clear_, &QPushButton::clicked, this, [this] {
        if (hasPendingEdit() && !confirmCalibrationLoss(this, "Clear point entry?", "Clear the unsubmitted point values?")) return;
        resetEntry();
    });
    connect(edit_, &QPushButton::clicked, this, [this] {
        const auto selected = list_->selectionModel()->selectedRows();
        if (selected.size() != 1) return;
        editingRow_ = selected.front().row();
        const auto columns = pointColumns(points_[static_cast<std::size_t>(editingRow_)]);
        {
            const QSignalBlocker role(role_), u(u_), v(v_), x(x_), y(y_), z(z_);
            role_->setCurrentText(columns[0]);
            u_->setText(columns[1]);
            v_->setText(columns[2]);
            x_->setText(columns[3]);
            y_->setText(columns[4]);
            z_->setText(columns[5]);
        }
        entryBaseline_ = entrySnapshot();
        refreshActions();
        u_->setFocus();
    });
    connect(remove_, &QPushButton::clicked, this, [this] {
        const auto selected = list_->selectionModel()->selectedRows();
        if (selected.isEmpty()) return;
        std::vector<int> rows;
        rows.reserve(selected.size());
        for (const auto& index : selected) rows.push_back(index.row());
        std::ranges::sort(rows, std::greater{});
        const auto before = snapshot();
        const auto text = rows.size() == 1 ? tr("This removes 1 survey point.")
            : tr("This removes %1 survey points.").arg(rows.size());
        if (!confirmCalibrationLoss(this, tr("Remove survey points?"), text) || snapshot() != before) return;
        for (const int row : rows) points_.erase(points_.begin() + row);
        refreshList();
        emit edited();
    });
}

QStringList SurveyPointEditor::entrySnapshot() const
{
    auto fields = form_->snapshot();
    fields.prepend(QString::number(role_->currentIndex()));
    return fields;
}

bool SurveyPointEditor::hasPendingEdit() const { return entrySnapshot() != entryBaseline_; }

std::size_t SurveyPointEditor::appendPoints(const std::vector<ExtrinsicReference>& points, double surfaceHeightMeters)
{
    if (editingRow_ >= 0 || hasPendingEdit()) return 0;
    auto combined = points_;
    for (const auto& point : points) {
        const bool duplicate = std::any_of(combined.begin(), combined.end(), [&](const auto& existing) {
            return (point.image.u == existing.image.u && point.image.v == existing.image.v)
                || (point.world.x.value == existing.world.x.value && point.world.y.value == existing.world.y.value
                    && point.heightMeters.value_or(surfaceHeightMeters) == existing.heightMeters.value_or(surfaceHeightMeters));
        });
        if (!duplicate) combined.push_back(point);
    }
    const auto added = combined.size() - points_.size();
    if (!added || combined.size() > MaximumExtrinsicReferences) return 0;
    points_ = std::move(combined);
    refreshList();
    emit edited();
    return added;
}

QStringList SurveyPointEditor::snapshot() const
{
    QStringList values;
    for (const auto& point : points_) values.append(pointColumns(point));
    if (hasPendingEdit()) values.append(entrySnapshot());
    return values;
}

void SurveyPointEditor::setPoints(std::vector<ExtrinsicReference> points)
{
    points_ = std::move(points);
    refreshList();
    resetEntry(false);
}

void SurveyPointEditor::resetEntry(bool focusEntry)
{
    {
        const QSignalBlocker role(role_), u(u_), v(v_), x(x_), y(y_), z(z_);
        role_->setCurrentIndex(-1);
        for (auto* input : {u_, v_, x_, y_, z_}) {
            input->clear();
            input->setStyleSheet({});
            input->setToolTip({});
        }
    }
    editingRow_ = -1;
    entryBaseline_ = entrySnapshot();
    error_->hide();
    refreshActions();
    if (focusEntry) role_->setFocus();
    emit edited();
}

void SurveyPointEditor::refreshActions()
{
    const bool started = role_->currentIndex() >= 0;
    for (auto* input : {u_, v_, x_, y_, z_}) input->setEnabled(started);
    const bool editing = editingRow_ >= 0;
    const bool pending = hasPendingEdit();
    commit_->setText(editing ? QStringLiteral("Update point") : QStringLiteral("Add point"));
    commit_->setEnabled(started && (editing || points_.size() < MaximumExtrinsicReferences));
    role_->setEnabled(editing || points_.size() < MaximumExtrinsicReferences);
    clear_->setEnabled(editing || pending);
    const auto selected = list_->selectionModel()->selectedRows().size();
    const bool canChangeSelection = !editing && !pending;
    edit_->setEnabled(canChangeSelection && selected == 1);
    remove_->setEnabled(canChangeSelection && selected != 0);
}

void SurveyPointEditor::refreshList()
{
    list_->setRowCount(0);
    for (const auto& point : points_) {
        const int row = list_->rowCount();
        list_->insertRow(row);
        const auto values = pointColumns(point);
        for (int column = 0; column < values.size(); ++column)
            list_->setItem(row, column, new QTableWidgetItem(values[column]));
    }
    const auto checks = std::count_if(points_.begin(), points_.end(), [](const auto& point) { return point.check; });
    auto counts = QStringLiteral("Fit %1 · Check %2 · At least %3 of each")
        .arg(points_.size() - static_cast<std::size_t>(checks)).arg(checks).arg(MinimumExtrinsicReferencesPerRole);
    if (points_.size() == MaximumExtrinsicReferences) counts += QStringLiteral(" · Point limit reached");
    counts_->setText(counts);
    refreshActions();
}

void SurveyPointEditor::commitPoint()
{
    if (role_->currentIndex() < 0 || (editingRow_ < 0 && points_.size() >= MaximumExtrinsicReferences)) return;
    const auto error = form_->validate();
    if (!error.isEmpty()) {
        error_->setText(error);
        error_->show();
        return;
    }
    ExtrinsicReference point{{CalibrationForm::value(u_), CalibrationForm::value(v_)},
        {Meters{CalibrationForm::value(x_)}, Meters{CalibrationForm::value(y_)}}, role_->currentIndex() == 1};
    if (!z_->text().trimmed().isEmpty()) point.heightMeters = CalibrationForm::value(z_);
    const int updatedRow = editingRow_ >= 0 ? editingRow_ : static_cast<int>(points_.size());
    if (editingRow_ >= 0) points_[static_cast<std::size_t>(editingRow_)] = point;
    else points_.push_back(point);
    refreshList();
    resetEntry();
    list_->selectRow(updatedRow);
    list_->scrollToItem(list_->item(updatedRow, 0));
}

} // namespace micro_robot
