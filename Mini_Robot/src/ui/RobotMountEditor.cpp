#include "ui/RobotMountEditor.hpp"

#include "ui/CalibrationForm.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPainter>
#include <QPointer>
#include <QGridLayout>
#include <QPushButton>
#include <QResizeEvent>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace micro_robot {
namespace {

constexpr double MillimetersPerMeter = 1000;
constexpr double DegreesPerRadian = 180 / std::numbers::pi;
constexpr double MaximumMillimeters = MaximumSurveyEntryMeters * MillimetersPerMeter;

class RobotMeasurementDiagram final : public QWidget {
public:
    explicit RobotMeasurementDiagram(QWidget* parent) : QWidget(parent)
    {
        setMinimumHeight(170);
        setMaximumHeight(170);
        setAccessibleName(QStringLiteral("Rear-left origin, X forward, Y to the right, Z up"));
    }

    void showGeometry(std::optional<RobotCornerGeometry> geometry)
    {
        geometry_ = std::move(geometry);
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter paint(this);
        paint.setRenderHint(QPainter::Antialiasing);
        paint.fillRect(rect(), palette().base());
        const QSizeF measured = geometry_ ? QSizeF(geometry_->lengthMeters, geometry_->widthMeters) : QSizeF(1.6, 1);
        const double maxWidth = std::max(1, width() - 152);
        const auto footprintSize = measured.scaled(QSizeF(maxWidth, std::max(1, height() - 84)), Qt::KeepAspectRatio);
        const QRectF footprint(QPointF((width() - footprintSize.width()) / 2,
                                      (height() - footprintSize.height()) / 2 - 4), footprintSize);
        paint.setPen(QPen(palette().mid().color(), 2));
        paint.setBrush(palette().alternateBase());
        paint.drawRoundedRect(footprint, 4, 4);

        const auto origin = footprint.topLeft();
        paint.setPen(QPen(palette().text().color(), 2));
        paint.drawLine(origin, footprint.topRight() + QPointF(17, 0));
        paint.drawLine(origin, footprint.bottomLeft() + QPointF(0, 18));
        paint.drawLine(footprint.topRight() + QPointF(17, 0), footprint.topRight() + QPointF(11, -4));
        paint.drawLine(footprint.topRight() + QPointF(17, 0), footprint.topRight() + QPointF(11, 4));
        paint.drawLine(footprint.bottomLeft() + QPointF(0, 18), footprint.bottomLeft() + QPointF(-4, 12));
        paint.drawLine(footprint.bottomLeft() + QPointF(0, 18), footprint.bottomLeft() + QPointF(4, 12));
        paint.setBrush(palette().text());
        paint.drawEllipse(origin, 4, 4);
        paint.drawText(origin + QPointF(-4, -9), QStringLiteral("Rear-left origin"));
        paint.drawText(footprint.topRight() + QPointF(22, 4), QStringLiteral("+X Front"));
        paint.drawText(footprint.bottomLeft() + QPointF(9, 18), QStringLiteral("+Y Right"));

        const auto position = [&footprint](std::optional<double> x, std::optional<double> y, double length, double width) {
            return footprint.topLeft() + QPointF(x.value_or(length / 2) / length * footprint.width(),
                                                  y.value_or(width / 2) / width * footprint.height());
        };
        const auto geometry = geometry_.value_or(RobotCornerGeometry{1.6, 1, {}, {}, {}, {}, 0});
        const auto tag = position(geometry.tagXMeters, geometry.tagYMeters, geometry.lengthMeters, geometry.widthMeters);
        const auto center = position(geometry.centerXMeters, geometry.centerYMeters, geometry.lengthMeters, geometry.widthMeters);
        paint.save();
        paint.translate(tag);
        paint.rotate(-geometry.tagHeadingRadians * DegreesPerRadian);
        paint.setBrush(palette().base());
        paint.drawRect(QRectF(-8, -8, 16, 16));
        paint.drawLine(QPointF(2, 0), QPointF(7, 0));
        paint.restore();
        paint.setPen(QPen(palette().highlight().color(), 2));
        paint.setBrush(palette().highlight());
        paint.drawEllipse(center, 4, 4);
        paint.setPen(palette().text().color());
        paint.drawText(QRectF(0, height() - 23, width(), 20), Qt::AlignCenter,
                       QStringLiteral("□ AprilTag   ·   ● Tracked point"));
    }

private:
    std::optional<RobotCornerGeometry> geometry_;
};

enum Field {
    Id, Length, Width, TagHeight, CenterX, CenterY, TagX, TagY, TagAngle, Revision, Method, FieldCount
};

class RobotMountFields final : public QWidget {
public:
    RobotMountFields(const RobotMount* mount, QWidget* parent, QStackedWidget* diagramStack) : QWidget(parent)
    {
        auto* root = new QVBoxLayout(this);
        root->setContentsMargins(0, 0, 0, 0);
        diagram_ = new RobotMeasurementDiagram(this);
        form_ = new CalibrationForm(this);
        // Keep the axis guide next to the required measurements when there is room.
        dimensionsLayout_ = new QBoxLayout(QBoxLayout::TopToBottom);
        if (diagramStack) {
            diagram_->setMaximumHeight(QWIDGETSIZE_MAX);
            diagramStack->addWidget(diagram_);
        } else {
            dimensionsLayout_->addWidget(diagram_, 2);
        }
        auto* dimensions = makeGroup(dimensionsLayout_, "Dimensions");
        if (!diagramStack) dimensionsLayout_->setStretch(1, 3);
        root->addLayout(dimensionsLayout_);
        addField(*dimensions, Id, "robotMountId", "Robot ID");
        addField(*dimensions, Length, "robotMountLength", "X · length, rear to front (mm)");
        addField(*dimensions, Width, "robotMountWidth", "Y · width, left to right (mm)");
        addField(*dimensions, TagHeight, "robotMountTagHeight", "Z · AprilTag height above the table (mm)");

        auto* placement = makeGroup(root, "Tracked point and tag placement");
        addField(*placement, CenterX, "robotMountCenterX", "Tracked X (mm)");
        addField(*placement, CenterY, "robotMountCenterY", "Tracked Y (mm)");
        addField(*placement, TagX, "robotMountTagX", "Tag centre X (mm)");
        addField(*placement, TagY, "robotMountTagY", "Tag centre Y (mm)");
        addField(*placement, TagAngle, "robotMountTagAngle", "Tag angle from forward (° CCW)");
        auto* defaults = new QLabel(QStringLiteral(
            "Blank X/Y fields use the midpoint along that axis. Leave a tag coordinate blank only when it is centred along that axis. "
            "Leave the tag angle blank when its front points along +X."), this);
        defaults->setWordWrap(true);
        placement->addRow(defaults);

        auto* evidence = makeGroup(root, "Measurement record");
        addField(*evidence, Revision, "robotMountRevision", "Mount revision");
        addField(*evidence, Method, "robotMountMethod", "Measurement method");

        legacyToggle_ = new QCheckBox(QStringLiteral("Keep the saved tag-to-body offsets"), this);
        legacyToggle_->hide();
        root->insertWidget(0, legacyToggle_);
        if (mount) fill(*mount);
        connect(legacyToggle_, &QCheckBox::toggled, this, [this] { updateGeometry(); });
        updateGeometry();
    }

    ~RobotMountFields() override { delete diagram_.data(); }

    void onEdited(RobotMountEditor* editor)
    {
        for (auto* field : fields_)
            connect(field, &QLineEdit::textChanged, editor, &RobotMountEditor::edited);
        connect(legacyToggle_, &QCheckBox::toggled, editor, &RobotMountEditor::edited);
    }

    QLineEdit* identityField() const { return fields_[Id]; }

    QStringList snapshot() const
    {
        auto values = form_->snapshot();
        values.push_back(legacyToggle_->isChecked() ? QStringLiteral("legacy") : QStringLiteral("corner"));
        return values;
    }

    QString read(RobotMount& mount)
    {
        const auto error = form_->validate();
        if (!error.isEmpty()) return error;
        mount.robotId = RobotId{fields_[Id]->text().toUInt()};
        mount.tagHeightMeters = measured(TagHeight, MillimetersPerMeter);
        mount.revision = fields_[Revision]->text().toStdString();
        mount.measurementMethod = fields_[Method]->text().toStdString();
        const auto measurements = geometry();
        const bool sameMeasurements = loadedMount_ && loadedMount_->cornerGeometry
            && *loadedMount_->cornerGeometry == measurements;
        if (legacyToggle_->isChecked() || sameMeasurements) {
            mount.bodyForwardMeters = loadedMount_->bodyForwardMeters;
            mount.bodyLeftMeters = loadedMount_->bodyLeftMeters;
            mount.bodyHeadingOffsetRadians = loadedMount_->bodyHeadingOffsetRadians;
            mount.cornerGeometry = loadedMount_->cornerGeometry;
        } else if (!applyRobotCornerGeometry(mount, measurements)) {
            return QStringLiteral("Review length, width and the tracked point and tag positions.");
        }
        return {};
    }

protected:
    void resizeEvent(QResizeEvent* event) override
    {
        const auto direction = event->size().width() >= 560 ? QBoxLayout::LeftToRight : QBoxLayout::TopToBottom;
        if (dimensionsLayout_->direction() != direction) dimensionsLayout_->setDirection(direction);
        QWidget::resizeEvent(event);
    }

private:
    QFormLayout* makeGroup(QBoxLayout* root, const QString& title)
    {
        auto* group = new QGroupBox(title, this);
        auto* form = new QFormLayout(group);
        form->setRowWrapPolicy(QFormLayout::WrapLongRows);
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        root->addWidget(group);
        return form;
    }

    void addField(QFormLayout& layout, Field field, const char* name, const char* label)
    {
        auto* edit = new QLineEdit(this);
        edit->setObjectName(QString::fromLatin1(name));
        edit->setAccessibleName(QString::fromUtf8(label));
        fields_[field] = edit;
        layout.addRow(QString::fromUtf8(label), edit);
        form_->watch(edit, [edit] { return edit->text(); }, [this, field] { return fieldError(field); });
        connect(edit, &QLineEdit::editingFinished, this, [this] { updateGeometry(); });
    }

    double number(Field field) const { return CalibrationForm::value(fields_[field]); }

    void setMeasured(Field field, double value, double scale)
    {
        CalibrationForm::setValue(fields_[field], value * scale);
        originalValues_[field] = {fields_[field]->text(), value};
    }

    double measured(Field field, double scale) const
    {
        const auto& original = originalValues_[field];
        return original.first == fields_[field]->text() && !original.first.isEmpty() ? original.second : number(field) / scale;
    }

    QString fieldError(Field field) const
    {
        const auto text = fields_[field]->text().trimmed();
        if (field == Id) {
            bool ok = false;
            text.toUInt(&ok);
            return ok ? QString{} : QStringLiteral("Enter the application's numeric Robot ID.");
        }
        if (field == Revision || field == Method) {
            if (text.isEmpty() || text.toUtf8().size() > static_cast<qsizetype>(MaximumGeometryNoteBytes))
                return field == Revision ? QStringLiteral("Enter a mount revision.") : QStringLiteral("Enter the measurement method.");
            return {};
        }
        if (field != TagHeight && legacyToggle_->isChecked()) return {};
        if (text.isEmpty() && field >= CenterX) return {};
        const double value = number(field);
        if (field == TagAngle) {
            constexpr double HalfTurnDegrees = 180;
            return std::isfinite(value) && value >= -HalfTurnDegrees && value <= HalfTurnDegrees ? QString{}
                : QStringLiteral("Enter a tag angle between −180° and 180°.");
        }
        if (!std::isfinite(value) || value < 0 || value > MaximumMillimeters
            || ((field == Length || field == Width) && value == 0))
            return QStringLiteral("Enter a valid measured length in millimetres for %1.").arg(fields_[field]->accessibleName());
        if (field >= CenterX) {
            const auto axis = field == CenterX || field == TagX ? Length : Width;
            if (value > number(axis))
                return QStringLiteral("The point must lie within the robot’s measured dimensions.");
        }
        return {};
    }

    RobotCornerGeometry geometry() const
    {
        const auto axis = [this](Field field) -> std::optional<double> {
            if (fields_[field]->text().trimmed().isEmpty()) return {};
            return measured(field, MillimetersPerMeter);
        };
        const double angle = fields_[TagAngle]->text().trimmed().isEmpty() ? 0 : measured(TagAngle, DegreesPerRadian);
        return {measured(Length, MillimetersPerMeter), measured(Width, MillimetersPerMeter),
                axis(CenterX), axis(CenterY), axis(TagX), axis(TagY), angle};
    }

    void fill(const RobotMount& mount)
    {
        loadedMount_ = mount;
        fields_[Id]->setText(QString::number(mount.robotId.value()));
        setMeasured(TagHeight, mount.tagHeightMeters, MillimetersPerMeter);
        fields_[Revision]->setText(QString::fromStdString(mount.revision));
        fields_[Method]->setText(QString::fromStdString(mount.measurementMethod));
        if (!mount.cornerGeometry) {
            legacyToggle_->setToolTip(QStringLiteral("Saved offsets · %1 mm forward, %2 mm left, %3° heading correction")
                .arg(mount.bodyForwardMeters * MillimetersPerMeter).arg(mount.bodyLeftMeters * MillimetersPerMeter)
                .arg(mount.bodyHeadingOffsetRadians * DegreesPerRadian));
            legacyToggle_->show();
            legacyToggle_->setChecked(true);
            return;
        }
        const auto& g = *mount.cornerGeometry;
        setMeasured(Length, g.lengthMeters, MillimetersPerMeter);
        setMeasured(Width, g.widthMeters, MillimetersPerMeter);
        for (const auto& [field, axis] : {std::pair{CenterX, g.centerXMeters}, std::pair{CenterY, g.centerYMeters},
                                           std::pair{TagX, g.tagXMeters}, std::pair{TagY, g.tagYMeters}}) {
            if (axis) setMeasured(field, *axis, MillimetersPerMeter);
        }
        if (g.tagHeadingRadians != 0) setMeasured(TagAngle, g.tagHeadingRadians, DegreesPerRadian);
    }

    void updateGeometry()
    {
        const bool legacy = legacyToggle_->isChecked();
        for (const auto field : {Length, Width, CenterX, CenterY, TagX, TagY, TagAngle})
            fields_[field]->setEnabled(!legacy);
        const auto measurements = geometry();
        RobotMount preview;
        if (!legacy && applyRobotCornerGeometry(preview, measurements)) diagram_->showGeometry(measurements);
        else diagram_->showGeometry({});
    }

    CalibrationForm* form_{};
    QCheckBox* legacyToggle_{};
    QPointer<RobotMeasurementDiagram> diagram_;
    QBoxLayout* dimensionsLayout_{};
    std::array<QLineEdit*, FieldCount> fields_{};
    std::array<std::pair<QString, double>, FieldCount> originalValues_{};
    std::optional<RobotMount> loadedMount_;
};

} // namespace

RobotMountEditor::RobotMountEditor(const std::vector<RobotMount>& mounts, QWidget* parent,
                                   QStackedWidget* diagramStack)
    : QWidget(parent), diagramStack_(diagramStack)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    auto* row = new QGridLayout;
    robots_ = new QComboBox(this);
    robots_->setObjectName(QStringLiteral("robotMountSelector"));
    robots_->setAccessibleName(QStringLiteral("Robot to edit"));
    row->addWidget(robots_, 0, 0, 1, 2);
    add_ = new QPushButton(QStringLiteral("Add robot"), this);
    add_->setObjectName(QStringLiteral("robotMountAdd"));
    remove_ = new QPushButton(QStringLiteral("Remove robot"), this);
    remove_->setObjectName(QStringLiteral("robotMountRemove"));
    for (auto* button : {add_, remove_}) {
        button->setAutoDefault(false);
        row->addWidget(button, 1, button == add_ ? 0 : 1);
    }
    root->addLayout(row);
    pages_ = new QStackedWidget(this);
    root->addWidget(pages_);
    connect(robots_, &QComboBox::currentIndexChanged, pages_, &QStackedWidget::setCurrentIndex);
    if (diagramStack_) connect(robots_, &QComboBox::currentIndexChanged, diagramStack_, &QStackedWidget::setCurrentIndex);
    connect(add_, &QPushButton::clicked, this, [this] {
        if (pages_->count() >= static_cast<int>(MaximumRobotMounts)) return;
        addRobot();
        emit edited();
    });
    connect(remove_, &QPushButton::clicked, this, [this] {
        if (pages_->count() <= 1 || !confirmCalibrationLoss(this, "Remove robot measurements?",
                "Remove this robot and its measurements from the draft?")) return;
        const int index = robots_->currentIndex();
        auto* page = pages_->widget(index);
        pages_->removeWidget(page);
        delete page;
        robots_->removeItem(index);
        if (diagramStack_) diagramStack_->setCurrentIndex(robots_->currentIndex());
        updateActions();
        emit edited();
    });

    for (const auto& mount : mounts) addRobot(&mount);
    if (mounts.empty()) addRobot();
    robots_->setCurrentIndex(0);
}

void RobotMountEditor::addRobot(const RobotMount* mount)
{
    auto* fields = new RobotMountFields(mount, pages_, diagramStack_);
    const auto label = [fields] {
        const auto id = fields->identityField()->text();
        return id.isEmpty() ? QStringLiteral("New robot") : QStringLiteral("Robot %1").arg(id);
    };
    const int index = pages_->addWidget(fields);
    robots_->addItem(label());
    connect(fields->identityField(), &QLineEdit::editingFinished, this,
            [this, fields, label] { robots_->setItemText(pages_->indexOf(fields), label()); });
    fields->onEdited(this);
    robots_->setCurrentIndex(index);
    updateActions();
}

void RobotMountEditor::updateActions()
{
    add_->setEnabled(pages_->count() < static_cast<int>(MaximumRobotMounts));
    remove_->setEnabled(pages_->count() > 1);
}

QStringList RobotMountEditor::snapshot() const
{
    QStringList values;
    for (int index = 0; index < pages_->count(); ++index)
        values.append(static_cast<RobotMountFields*>(pages_->widget(index))->snapshot());
    return values;
}

QString RobotMountEditor::readMounts(std::vector<RobotMount>& mounts)
{
    std::vector<RobotMount> parsed;
    parsed.reserve(static_cast<std::size_t>(pages_->count()));
    for (int index = 0; index < pages_->count(); ++index) {
        RobotMount mount;
        const auto error = static_cast<RobotMountFields*>(pages_->widget(index))->read(mount);
        if (!error.isEmpty()) {
            robots_->setCurrentIndex(index);
            return QStringLiteral("%1 · %2").arg(robots_->itemText(index), error);
        }
        parsed.push_back(std::move(mount));
    }
    const auto error = validateRobotMounts(parsed);
    if (!error.empty()) return QString::fromStdString(error);
    mounts = std::move(parsed);
    return {};
}

} // namespace micro_robot
